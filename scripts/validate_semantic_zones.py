"""Prove the accuracy of the semantic zone map (configs/semantic_zones.json).

  python scripts/validate_semantic_zones.py            # static checks + MuJoCo trips
  python scripts/validate_semantic_zones.py --no-sim   # static checks only (~5 s)

Static checks compare the zone map with the architectural floorplan (see
navigation/semantic_zone_check.py). The MuJoCo part drives the G1 to every
semantic location and measures where it really stops, how it faces, which zone
locate() reports there and, at meeting rooms, where it stands to greet.

Writes <out>/semantic_validation.json and figures val_*.png.
"""
import argparse
import copy
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT)); os.chdir(ROOT)

import numpy as np  # noqa: E402

from navigation.local_planner import pose, wrap  # noqa: E402
from navigation.semantic_zone_check import run_static_checks  # noqa: E402

ENTRY = (16.9, 7.2, 90.0)
# (location_id, placement, start pose x, y, heading_deg)
TRIPS = [
    ("Phong_Hop_1", None, *ENTRY), ("Phong_Hop_2", None, *ENTRY), ("Phong_Hop_3", None, *ENTRY),
    ("Phong_Hop_4", None, *ENTRY), ("Phong_Hop_5", None, *ENTRY),
    ("Phong_Debug", None, *ENTRY), ("Phong_Debug", "inside", *ENTRY),
    ("Khu_Lam_Viec", None, *ENTRY), ("Khu_Lam_Viec", "inside", *ENTRY),
    ("Khu_Vuc_Cafe", None, *ENTRY),
    ("Phong_Phu", None, *ENTRY), ("Phong_Phu", "inside", *ENTRY),
    ("Phong_Hop_3", "inside", *ENTRY),
    ("Sanh_Chinh", None, 14.52, 20.0, -90.0),
    ("Thang_May", None, 14.52, 26.18, -90.0),
    ("Hanh_Lang", "corridor", 7.9, 21.74, 0.0),
]
POS_TOL = 0.16                    # navigation.json local.position_tolerance_m
HEAD_TOL = math.degrees(0.18)     # navigation.json local.heading_tolerance_rad
TRIP_TIMEOUT_S = 300.0


def _f(v):
    if isinstance(v, (np.floating, np.integer)): return v.item()
    if isinstance(v, np.bool_): return bool(v)
    if isinstance(v, tuple): return [_f(x) for x in v]
    if isinstance(v, list): return [_f(x) for x in v]
    if isinstance(v, dict): return {k: _f(x) for k, x in v.items()}
    return v


def _grade_greeting(g, loc, gt_doors, radius):
    """ok = the agreed behaviour: outside the room, beside the door, not blocking another
    room's door. clear_of_opening (stricter, reported separately): the body is fully
    beside this room's own door opening."""
    x, y = g["pose"][:2]
    g["blocks_other_door"] = [z for z, ds in gt_doors.items() if z != loc for d in ds
                              if math.dist((x, y), d["center"]) < d["width_m"] / 2 + radius]
    g["clear_of_opening"] = g["body_gap_to_opening_m"] >= 0
    g["ok"] = bool(g["outside_room"]) and not g["blocks_other_door"]
    return g


class Sim:
    def __init__(self):
        from controllers.mujoco_runtime import MujocoRuntime
        self.rt = MujocoRuntime(agent_bridge=False)
        if not self.rt.timeline.is_playing(): self.rt.timeline.play()
        self.nav = self.rt.patrol
        self.steps(40)

    def steps(self, n):
        for _ in range(n): self.rt.step_once()

    def teleport(self, x, y, hdg):
        spawn = self.rt.factory_cfg["robot_spawn"]; saved = copy.deepcopy(spawn)
        spawn["position_from_marker_m"] = [x, y, 0]; spawn["heading_deg"] = hdg
        self.rt.reset_robot(); self.rt.factory_cfg["robot_spawn"] = saved
        self.steps(40)

    def trip(self, loc, placement, x, y, hdg, gt_doors, body_r):
        rt, nav = self.rt, self.nav
        zm = nav.zone_map; fs = nav.free_space
        self.teleport(x, y, hdg)
        start = pose(rt.last_state)
        goal = zm.resolve_goal(loc, placement, start[:2])
        nav.navigate_to_location(loc, placement)
        t = 0.0; traj = []; arrived = None; greet = None; min_clear = 9.0; end_state = None
        greet_room = goal["greet_on_arrival"] and goal["placement"] == "outside_door"
        while t < TRIP_TIMEOUT_S:
            rt.step_once(); t += rt.control_dt
            p = pose(rt.last_state)
            if len(traj) == 0 or math.dist(traj[-1][:2], p[:2]) > 0.05: traj.append(p)
            min_clear = min(min_clear, fs.clearance(p[:2]))
            st = nav.scheduler.state
            if arrived is None and st == "ARRIVED":
                arrived = {"pose": p, "t": t}
                if not greet_room: self.steps(25); break
            if st in ("FAULT",) or rt.fault:
                end_state = "FAULT"; break
            g = rt.greeting
            if arrived is not None and greet_room:
                if g.phase == "BOW_AND_INVITE" and greet is None and g.elapsed > 1.0:
                    greet = {"pose": pose(rt.last_state), "side": g.side, "spot": list(g.spot) if g.spot else None}
                if greet is not None and not g.active: break
                if t - arrived["t"] > 30: break
        row = {"location_id": loc, "requested": placement or "default", "placement": goal["placement"],
               "start": [round(v, 3) for v in start[:2]], "target": list(goal["position"]),
               "target_heading_deg": None if goal["arrival_heading_rad"] is None else round(math.degrees(goal["arrival_heading_rad"]), 1),
               "arrived": arrived is not None, "end_state": end_state or nav.scheduler.state,
               "time_s": round(arrived["t"], 1) if arrived else None,
               "path_len_m": round(sum(math.dist(a[:2], b[:2]) for a, b in zip(traj, traj[1:])), 2),
               "min_wall_clearance_m": round(min_clear, 3),
               "traj": [[round(p[0], 3), round(p[1], 3)] for p in traj[::3]] + [[round(traj[-1][0], 3), round(traj[-1][1], 3)]]}
        if arrived:
            ax, ay, ayaw = arrived["pose"]
            loc_found = zm.locate((ax, ay))
            row.update(arrival=[round(ax, 3), round(ay, 3), round(math.degrees(ayaw), 1)],
                       pos_err_m=round(math.dist((ax, ay), goal["position"]), 3),
                       heading_err_deg=None if goal["arrival_heading_rad"] is None else round(abs(math.degrees(wrap(ayaw - goal["arrival_heading_rad"]))), 1),
                       located_as=loc_found["display_name"], located=loc_found)
            if goal["placement"] == "inside":
                zone_ok = loc_found["relation"] == "inside" and loc_found["zone_id"] == loc
            elif goal["placement"] == "outside_door" and loc in gt_doors:
                zone_ok = loc_found["relation"] == "outside_door" and loc_found.get("near_room") == loc
            else:
                zone_ok = loc_found["zone_id"] in (zm.corridor_id, None) or loc_found["relation"] != "inside"
            row["zone_ok"] = zone_ok
            ok = zone_ok and row["pos_err_m"] <= POS_TOL and (row["heading_err_deg"] is None or row["heading_err_deg"] <= HEAD_TOL)
            row["arrival_ok"] = ok
            if greet_room:
                row["greeting"] = None
                if greet:
                    gx, gy, gyaw = greet["pose"]
                    door = min(gt_doors[loc], key=lambda d: math.dist(d["center"], (gx, gy)))
                    nx, ny = door["outward"]; cx, cy = door["center"]
                    lateral = abs((gx - cx) * -ny + (gy - cy) * nx)
                    standoff = (gx - cx) * nx + (gy - cy) * ny
                    gl = zm.locate((gx, gy))
                    row["greeting"] = {"pose": [round(gx, 3), round(gy, 3), round(math.degrees(gyaw), 1)], "side": greet["side"],
                                       "located_as": gl["display_name"], "outside_room": gl["relation"] != "inside",
                                       "standoff_m": round(standoff, 3), "center_to_door_edge_m": round(lateral - door["width_m"] / 2, 3),
                                       "body_gap_to_opening_m": round(lateral - door["width_m"] / 2 - body_r, 3),
                                       "spot_err_m": round(math.dist((gx, gy), greet["spot"]), 3) if greet["spot"] else None}
                    _grade_greeting(row["greeting"], loc, gt_doors, zm.radius)
                    ok = ok and row["greeting"]["ok"]
                else:
                    ok = False
            row["ok"] = ok
        else:
            row["ok"] = False
        return row

    def close(self): self.rt.close()


# ------------------------------------------------------------------- figures
ZONE_COLORS = {"Hanh_Lang": "#b9dfb0", "Phong_Hop_1": "#9ecae1", "Phong_Hop_2": "#9ecae1", "Phong_Hop_3": "#9ecae1",
               "Phong_Hop_4": "#9ecae1", "Phong_Hop_5": "#6baed6", "Phong_Debug": "#fdd0a2", "Khu_Lam_Viec": "#dadaeb",
               "Khu_Vuc_Cafe": "#fdae6b", "Phong_Phu": "#e5d8bd"}


def draw_map(ax, zm, static, trips, xlim=None, ylim=None, labels=True):
    import matplotlib.patches as mp
    for zid, z in zm.zones.items():
        for r in z.get("rects", ()):
            ax.add_patch(mp.Rectangle((r[0], r[1]), r[2] - r[0], r[3] - r[1], facecolor=ZONE_COLORS.get(zid, "#eee"),
                                      edgecolor="#4a4a4a", lw=0.6, ls="--", alpha=0.55, zorder=1))
        if labels and z.get("rects"):
            r = max(z["rects"], key=lambda r: (r[2] - r[0]) * (r[3] - r[1]))
            ax.text((r[0] + r[2]) / 2, (r[1] + r[3]) / 2, z["display_name"], ha="center", va="center", fontsize=7, zorder=6,
                    bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.7))
    for x0, y0, x1, y1, name in static["struct"]:
        ax.add_patch(mp.Rectangle((x0, y0), x1 - x0, y1 - y0, color="#7fb8c9" if name in ("glass", "rail", "mullion") else "#222",
                                  lw=0, zorder=3))
    for zid, gts in static["gt_doors"].items():
        for g in gts:
            (ax0, ay0), (bx0, by0) = g["ends"]
            ax.plot([ax0, bx0], [ay0, by0], color="#1a9641", lw=3.2, solid_capstyle="butt", zorder=4)
    for zid, ds in zm.doorways.items():
        for d in ds:
            ax.plot(*d["center"], marker="x", color="#d7191c", ms=6, mew=1.6, zorder=5)
    for t in static["targets"]:
        mk = "^" if t["placement"] == "outside_door" else ("o" if t["placement"] == "inside" else "s")
        ax.plot(*t["position"], marker=mk, mfc="none", mec="#2c7bb6", ms=8, mew=1.4, zorder=6)
    for tr in trips or ():
        xy = np.array(tr["traj"])
        ax.plot(xy[:, 0], xy[:, 1], color="#555", lw=0.6, alpha=0.6, zorder=5)
        if tr.get("arrival"):
            x, y, h = tr["arrival"]
            ax.plot(x, y, "o", color="#fdae61" if tr["ok"] else "#d7191c", ms=4, zorder=7)
            ax.arrow(x, y, 0.45 * math.cos(math.radians(h)), 0.45 * math.sin(math.radians(h)), width=0.03, color="#e66101", zorder=7)
        g = tr.get("greeting")
        if g:
            x, y, h = g["pose"]
            ax.add_patch(mp.Circle((x, y), 0.28, fill=False, ec="#7b3294", lw=1.3, zorder=8))
            ax.arrow(x, y, 0.4 * math.cos(math.radians(h)), 0.4 * math.sin(math.radians(h)), width=0.025, color="#7b3294", zorder=8)
    ax.set_aspect("equal")
    if xlim: ax.set_xlim(*xlim)
    if ylim: ax.set_ylim(*ylim)
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")


def legend(ax):
    from matplotlib.lines import Line2D
    h = [Line2D([], [], color="#222", lw=4, label="Tường (sơ đồ gốc)"), Line2D([], [], color="#7fb8c9", lw=4, label="Vách kính"),
         Line2D([], [], color="#1a9641", lw=3, label="Cửa thật (sơ đồ gốc)"),
         Line2D([], [], marker="x", color="#d7191c", lw=0, label="Tâm cửa robot tự dò"),
         Line2D([], [], marker="^", mfc="none", mec="#2c7bb6", lw=0, label="Đích 'ngoài cửa'"),
         Line2D([], [], marker="o", mfc="none", mec="#2c7bb6", lw=0, label="Đích 'trong phòng'"),
         Line2D([], [], marker="o", color="#fdae61", lw=0, label="Điểm robot dừng (MuJoCo)"),
         Line2D([], [], marker="o", mfc="none", mec="#7b3294", lw=0, ms=9, label="Thân robot lúc cúi chào")]
    ax.legend(handles=h, loc="lower left", fontsize=7, framealpha=0.9)


def figures(out, zm, static, trips):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(13, 12))
    draw_map(ax, zm, static, trips, xlim=(-11.8, 21.2), ylim=(-0.6, 31.0))
    legend(ax); ax.set_title("Bản đồ semantic vs sơ đồ mặt bằng gốc + điểm dừng thật của robot")
    fig.tight_layout(); fig.savefig(out / "val_01_overview.png", dpi=130); plt.close(fig)

    fig, ax = plt.subplots(figsize=(14, 4.6))
    draw_map(ax, zm, static, trips, xlim=(-1.0, 20.8), ylim=(24.3, 28.6), labels=False)
    for i, x in enumerate((16.52, 11.36, 6.2, 1.04)):
        ax.text(x, 28.35, f"Phòng họp {i + 1}", ha="center", fontsize=9)
    ax.set_title("Dãy phòng họp phía Bắc: cửa thật (xanh), đích ngoài cửa (▲), robot dừng (cam), robot đứng chào (tím)")
    fig.tight_layout(); fig.savefig(out / "val_02_meeting_doors.png", dpi=140); plt.close(fig)

    if trips:
        ok_trips = [t for t in trips if t.get("arrival")]
        short = {"outside_door": "ngoài cửa", "inside": "trong", "corridor": "hành lang"}
        names = [t["location_id"].replace("Phong_Hop_", "P.").replace("Khu_Vuc_", "").replace("Khu_", "").replace("Phong_", "")
                 + "\n" + short.get(t["placement"], t["placement"]) for t in ok_trips]
        err = [100 * t["pos_err_m"] for t in ok_trips]
        fig, ax = plt.subplots(figsize=(13, 4.2))
        ax.bar(range(len(err)), err, color=["#4dac26" if t.get("arrival_ok", t["ok"]) else "#d7191c" for t in ok_trips])
        ax.axhline(100 * POS_TOL, color="#555", ls="--", lw=1); ax.text(len(err) - 0.5, 100 * POS_TOL + 0.4, f"ngưỡng {POS_TOL * 100:.0f} cm", ha="right", fontsize=8)
        for i, e in enumerate(err): ax.text(i, e + 0.3, f"{e:.1f}", ha="center", fontsize=8)
        ax.set_xticks(range(len(err))); ax.set_xticklabels(names, fontsize=8, rotation=0)
        ax.set_ylabel("Sai số vị trí khi đến (cm)"); ax.set_title("Sai số điểm dừng thực tế so với đích semantic (MuJoCo, robot G1)")
        fig.tight_layout(); fig.savefig(out / "val_03_arrival_error.png", dpi=130); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-sim", action="store_true")
    ap.add_argument("--out", default=str(ROOT / "overview/semantic_validation"))
    ap.add_argument("--only", nargs="*", help="location ids to drive to")
    ap.add_argument("--replot", action="store_true", help="reuse the trips saved in <out>/semantic_validation.json (no driving)")
    args = ap.parse_args()
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    sim = Sim()
    zm, fs = sim.nav.zone_map, sim.nav.free_space
    locs = json.loads((ROOT / "configs/semantic_locations.json").read_text(encoding="utf-8-sig"))
    static = run_static_checks(zm, fs, locs)
    body_r = float(sim.nav.grid.map.config["footprint"]["body_radius_m"])
    trips = []
    if args.replot:
        trips = json.loads((out / "semantic_validation.json").read_text(encoding="utf-8"))["trips"]
        for t in trips:
            if "arrival_ok" not in t and t.get("arrival"):
                t["arrival_ok"] = t["zone_ok"] and t["pos_err_m"] <= POS_TOL and (t["heading_err_deg"] is None or t["heading_err_deg"] <= HEAD_TOL)
            if t.get("greeting"):
                _grade_greeting(t["greeting"], t["location_id"], static["gt_doors"], zm.radius)
            if t.get("arrival"):
                t["ok"] = bool(t["arrival_ok"]) and ("greeting" not in t or bool(t["greeting"] and t["greeting"]["ok"]))
    elif not args.no_sim:
        for spec in TRIPS:
            if args.only and spec[0] not in args.only: continue
            row = sim.trip(*spec, static["gt_doors"], body_r)
            trips.append(row)
            print(f"[trip] {spec[0]:13s} {row['placement']:12s} ok={row['ok']} err={row.get('pos_err_m')} "
                  f"head={row.get('heading_err_deg')} at={row.get('located_as')} t={row.get('time_s')} "
                  f"greet={(row.get('greeting') or {}).get('body_gap_to_opening_m')}", flush=True)
    summary = {k: {"passed": sum(bool(r["ok"]) for r in static[k]), "total": len(static[k])}
               for k in ("doors", "edges", "connectivity", "boundaries", "targets")}
    summary["phantom_doors"] = len(static["phantom_doors"])
    summary["layout_overlaps"] = len(static["layout"]["overlaps"])
    if trips:
        summary["trips"] = {"passed": sum(bool(r["ok"]) for r in trips), "total": len(trips)}
        greets = [r["greeting"] for r in trips if r.get("greeting")]
        summary["greeting_clear_of_opening"] = {"count": sum(bool(g["clear_of_opening"]) for g in greets), "of": len(greets)}
    report = {"generated_s": round(time.time() - t0, 1), "summary": summary,
              "tolerances": {"position_m": POS_TOL, "heading_deg": round(HEAD_TOL, 1), "door_center_m": 0.05,
                             "boundary_m": 0.02, "wall_alignment_m": 0.07},
              **{k: v for k, v in static.items() if k != "struct"}, "trips": trips}
    (out / "semantic_validation.json").write_text(json.dumps(_f(report), ensure_ascii=False, indent=1), encoding="utf-8")
    figures(out, zm, static, trips)
    print(json.dumps(_f(summary), ensure_ascii=False))
    sim.close()
    bad = any(v["passed"] != v["total"] for v in summary.values() if isinstance(v, dict) and "passed" in v) or summary["phantom_doors"] or summary["layout_overlaps"]
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
