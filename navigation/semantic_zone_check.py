"""Accuracy checks for configs/semantic_zones.json + SemanticZoneMap.

Ground truth is the architectural floorplan itself (the wall / glass / door
segments of scripts/build_v10.py, ported 1:1 in controllers/mujoco_scene.py).
It is independent of the two things being checked:
  * the hand-written zone rectangles in semantic_zones.json, and
  * the doorways SemanticZoneMap auto-detects from the scanned FreeSpace.

Checks (all distances in metres):
  doors      every real opening between a room and the corridor is detected,
             no phantom doors, and the detected centre matches the plan.
  edges      every zone-rectangle edge lies on a wall centre line (or is a
             deliberate open boundary onto another named zone).
  connected  inside each zone the floor is one piece (no rectangle reaching
             through a wall into a neighbouring room).
  layout     zones never overlap; how much walkable floor is labelled.
  boundary   locate() switches room <-> corridor exactly at the door line.
  targets    every goal resolve_goal() produces is collision-free, in the
             right zone, centred on and facing the door, does not block
             another room's door, and is reachable from the elevator.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy import ndimage

from navigation.semantic_zones import _in_rect, _shared_edges

STRUCT_NAMES = {"wall", "mullion", "glass", "rail", "upper_wc_door", "lower_wc_door", "lift_door"}
ELEVATOR_XY = (16.9, 7.2)
MIN_OPENING_M = 0.30


# ------------------------------------------------------------------ ground truth
def floorplan_structure():
    """Axis-aligned XY rectangles of every wall / glass partition / fixed door in the floorplan."""
    from controllers.mujoco_scene import _OfficeV10Builder
    rects = []

    class _Recorder(_OfficeV10Builder):
        def box(self, name, loc, dim, rgba, rot=(0.0, 0.0, 0.0), contype=0):
            if name in STRUCT_NAMES and not any(abs(a) > 1e-6 for a in rot):
                rects.append((loc[0] - dim[0] / 2, loc[1] - dim[1] / 2, loc[0] + dim[0] / 2, loc[1] + dim[1] / 2, name))
            super().box(name, loc, dim, rgba, rot, contype)

    _Recorder(ET.Element("worldbody")).build()
    return rects


def _blocked_fn(struct):
    arr = np.array([r[:4] for r in struct])

    def blocked(xs, ys):
        xs = np.asarray(xs)[:, None]; ys = np.asarray(ys)[:, None]
        hit = (xs >= arr[:, 0] - 1e-6) & (xs <= arr[:, 2] + 1e-6) & (ys >= arr[:, 1] - 1e-6) & (ys <= arr[:, 3] + 1e-6)
        return hit.any(axis=1)
    return blocked


def ground_truth_doors(zone_map, struct, step=0.01):
    """Real openings (gaps in the plan's walls) on each room/corridor shared edge."""
    blocked = _blocked_fn(struct)
    corr = zone_map.corridor.get("rects", ())
    out = {}
    for zid, zone in zone_map.zones.items():
        if zone.get("kind") != "room":
            continue
        runs = []
        for (x0, y0), (x1, y1), normal in _shared_edges(zone.get("rects", ()), corr):
            n = max(2, int(round(math.hypot(x1 - x0, y1 - y0) / step)) + 1)
            t = np.linspace(0.0, 1.0, n)
            xs, ys = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
            free = ~blocked(xs, ys)
            i = 0
            while i < n:
                if not free[i]:
                    i += 1; continue
                j = i
                while j + 1 < n and free[j + 1]:
                    j += 1
                runs.append([(xs[i], ys[i]), (xs[j], ys[j]), normal])
                i = j + 1
        # merge collinear runs that continue across corridor-rectangle splits
        runs.sort(key=lambda r: (r[2], r[0][0], r[0][1]))
        merged = []
        for r in runs:
            if merged and merged[-1][2] == r[2] and math.dist(merged[-1][1], r[0]) <= 2.5 * step:
                merged[-1][1] = r[1]
            else:
                merged.append(list(r))
        doors = []
        for a, b, normal in merged:
            width = math.dist(a, b) + step
            if width >= MIN_OPENING_M:
                doors.append({"center": ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), "outward": normal,
                              "width_m": width, "ends": (a, b)})
        out[zid] = doors
    return out


# ----------------------------------------------------------------------- checks
WIDE_OPENING_M = 2.0   # wider than this = an open side (e.g. the cafe), not a door


def _within_opening(p, g, margin=0.0):
    """Is point p on the door line of opening g, between its two ends (shrunk by margin)?"""
    (ax, ay), (bx, by) = g["ends"]
    ux, uy = g["outward"][1], -g["outward"][0]   # along the door line
    s = (p[0] - ax) * ux + (p[1] - ay) * uy
    lo, hi = sorted((0.0, (bx - ax) * ux + (by - ay) * uy))
    return lo - 0.02 + margin <= s <= hi + 0.02 - margin


def check_doors(zone_map, gt_doors, center_tol=0.05):
    """Match auto-detected doorways to the plan's real openings.

    A door (<= 2 m) must be found once, centred within center_tol. A wide open
    side may be split by furniture into several passable pieces: each piece must
    lie inside the real opening. A detection outside every real opening is a
    phantom door."""
    rows, phantom = [], []
    r = zone_map.radius
    for zid, gts in gt_doors.items():
        det = list(zone_map.doorways.get(zid, []))
        used = set()
        for g in gts:
            fits = g["width_m"] - 2 * r  # room left for the robot centre
            row = {"zone_id": zid, "gt_center": [round(float(v), 3) for v in g["center"]], "gt_width_m": round(g["width_m"], 3),
                   "outward": list(g["outward"]), "robot_fits": fits > 0.08, "wide": g["width_m"] > WIDE_OPENING_M}
            mine = [k for k, d in enumerate(det) if k not in used and tuple(d["outward"]) == tuple(g["outward"])
                    and _within_opening(d["center"], g)]
            if row["wide"]:
                used.update(mine)
                row.update(detected=bool(mine), pieces=[{"center": list(det[k]["center"]), "width_m": det[k]["width_m"]} for k in mine],
                           ok=bool(mine))
            elif mine:
                err, k = min((math.dist(det[k]["center"], g["center"]), k) for k in mine)
                used.add(k); d = det[k]
                row.update(detected=True, det_center=list(d["center"]), det_width_m=d["width_m"],
                           center_err_m=round(err, 3), margin_vs_fit_m=round(d["width_m"] - fits, 3),
                           ok=err <= center_tol and len(mine) == 1)
            else:
                row.update(detected=False, ok=not row["robot_fits"])  # too narrow for the robot: correctly ignored
            rows.append(row)
        phantom += [{"zone_id": zid, **det[k]} for k in range(len(det)) if k not in used]
    return rows, phantom


def _zone_of(p, zone_map):
    for zid, z in zone_map.zones.items():
        if any(_in_rect(p, r, 0.0) for r in z.get("rects", ())):
            return zid
    return None


def check_edges(zone_map, struct, step=0.02, search=0.5, wall_half=0.07):
    """Every zone-rectangle edge must either run along a wall (offset <= half a
    wall thickness) or open onto another named zone. An edge stretch with no
    wall and no named zone behind it 'leaks' into unmapped floor."""
    blocked = _blocked_fn(struct)
    rows = []
    offsets = np.round(np.arange(-search, search + 1e-9, 0.01), 3)
    near = np.round(np.arange(-wall_half, wall_half + 1e-9, 0.01), 3)
    for zid, zone in zone_map.zones.items():
        for ri, (x0, y0, x1, y1) in enumerate(zone.get("rects", ())):
            for side, (a, b, nrm) in {
                "south": ((x0, y0), (x1, y0), (0, -1)), "north": ((x0, y1), (x1, y1), (0, 1)),
                "west": ((x0, y0), (x0, y1), (-1, 0)), "east": ((x1, y0), (x1, y1), (1, 0)),
            }.items():
                length = math.dist(a, b)
                n = max(3, int(length / step))
                t = np.linspace(0.1 / length, 1 - 0.1 / length, n) if length > 0.3 else np.linspace(0, 1, n)
                xs, ys = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
                frac = np.array([blocked(xs + d * nrm[0], ys + d * nrm[1]).mean() for d in offsets])
                wall = np.zeros(n, dtype=bool)
                for d in near:
                    wall |= blocked(xs + d * nrm[0], ys + d * nrm[1])
                behind = [_zone_of((x + 0.05 * nrm[0], y + 0.05 * nrm[1]), zone_map) for x, y in zip(xs, ys)]
                opens_to = sorted({z for z, w in zip(behind, wall) if not w and z})
                # stretches with no wall and no named zone behind them
                unmapped, run = [], []
                for x, y, z, w in list(zip(xs, ys, behind, wall)) + [(0, 0, "end", True)]:
                    if not w and z is None:
                        run.append((round(float(x), 2), round(float(y), 2)))
                    elif run:
                        unmapped.append({"from": run[0], "to": run[-1], "length_m": round(len(run) * length / n, 2)}); run = []
                doors_out = [u for u in unmapped if MIN_OPENING_M <= u["length_m"] <= WIDE_OPENING_M]
                leaks = [u for u in unmapped if u["length_m"] > WIDE_OPENING_M]
                best = float(frac.max())
                row = {"zone_id": zid, "rect": ri, "side": side, "length_m": round(length, 2),
                       "wall_fraction": round(float(wall.mean()), 3), "opens_to": opens_to,
                       "doors_to_unmapped": doors_out, "leaks": leaks}
                if best < 0.15:
                    row.update(kind="open", offset_m=None, ok=not leaks)
                else:
                    plateau = offsets[frac >= best - 0.02]
                    off = float(plateau.mean())
                    row.update(kind="wall", offset_m=round(off, 3), ok=abs(off) <= wall_half and not leaks)
                rows.append(row)
    return rows


def check_connectivity(zone_map, struct, res=0.04, min_area=0.25):
    """Floor inside one zone must be one piece once the plan's walls are drawn in:
    a second piece means the rectangle reaches through a wall into another room."""
    blocked = _blocked_fn(struct)
    rows = []
    for zid, zone in zone_map.zones.items():
        rects = zone.get("rects", ())
        if not rects:
            continue
        bx0 = min(r[0] for r in rects); by0 = min(r[1] for r in rects)
        bx1 = max(r[2] for r in rects); by1 = max(r[3] for r in rects)
        gx = np.arange(bx0 + res / 2, bx1, res); gy = np.arange(by0 + res / 2, by1, res)
        X, Y = np.meshgrid(gx, gy)
        xs, ys = X.ravel(), Y.ravel()
        inzone = np.zeros(xs.shape, dtype=bool)
        for r in rects:
            inzone |= (xs >= r[0]) & (xs <= r[2]) & (ys >= r[1]) & (ys <= r[3])
        free = inzone & ~blocked(xs, ys)
        lab, n = ndimage.label(free.reshape(X.shape))
        pieces = []
        for k in range(1, n + 1):
            m = lab == k
            area = float(m.sum() * res * res)
            if area >= min_area:
                pieces.append({"area_m2": round(area, 2), "centroid": [round(float(X[m].mean()), 2), round(float(Y[m].mean()), 2)],
                               "bbox": [round(float(X[m].min() - res / 2), 2), round(float(Y[m].min() - res / 2), 2),
                                        round(float(X[m].max() + res / 2), 2), round(float(Y[m].max() + res / 2), 2)]})
        pieces.sort(key=lambda p: -p["area_m2"])
        rows.append({"zone_id": zid, "pieces": pieces, "ok": len(pieces) == 1})
    return rows


def check_layout(zone_map, free_space):
    zones = list(zone_map.zones.items())
    overlaps = []
    for i, (za, a) in enumerate(zones):
        for zb, b in zones[i + 1:]:
            for ra in a.get("rects", ()):
                for rb in b.get("rects", ()):
                    w = min(ra[2], rb[2]) - max(ra[0], rb[0]); h = min(ra[3], rb[3]) - max(ra[1], rb[1])
                    if w > 1e-6 and h > 1e-6:
                        overlaps.append({"a": za, "b": zb, "area_m2": round(w * h, 3)})
    all_rects = [r for _, z in zones for r in z.get("rects", ())]
    bx0 = min(r[0] for r in all_rects); by0 = min(r[1] for r in all_rects)
    bx1 = max(r[2] for r in all_rects); by1 = max(r[3] for r in all_rects)
    fs = free_space; res = fs.resolution
    ys, xs = np.mgrid[0:fs.height, 0:fs.width]
    cx = fs.origin[0] + (xs + 0.5) * res; cy = fs.origin[1] + (ys + 0.5) * res
    inside_bbox = (cx >= bx0) & (cx <= bx1) & (cy >= by0) & (cy <= by1)
    walkable = inside_bbox & (fs.distance - math.sqrt(2) * res >= zone_map.radius)
    labelled = np.zeros_like(walkable)
    for r in all_rects:
        labelled |= (cx >= r[0]) & (cx <= r[2]) & (cy >= r[1]) & (cy <= r[3])
    gaps = walkable & ~labelled
    lab, n = ndimage.label(gaps)
    holes = []
    for k in range(1, n + 1):
        m = lab == k
        area = m.sum() * res * res
        if area >= 0.25:
            holes.append({"centroid": [round(float(cx[m].mean()), 2), round(float(cy[m].mean()), 2)], "area_m2": round(float(area), 2)})
    return {"overlaps": overlaps, "walkable_m2": round(float(walkable.sum() * res * res), 1),
            "labelled_walkable_m2": round(float((walkable & labelled).sum() * res * res), 1),
            "coverage": round(float((walkable & labelled).sum() / max(1, walkable.sum())), 4),
            "unlabelled_areas": sorted(holes, key=lambda h: -h["area_m2"])}


def check_boundaries(zone_map, gt_doors, step=0.005, span=1.0):
    """Walk through every real door and find where locate() flips from room to corridor."""
    rows = []
    for zid, gts in gt_doors.items():
        for g in gts:
            cx, cy = g["center"]; nx, ny = g["outward"]
            flip = None
            prev = None
            for d in np.arange(-span, span + 1e-9, step):
                loc = zone_map.locate((cx + d * nx, cy + d * ny))
                inside = loc["relation"] == "inside" and loc["zone_id"] == zid
                if prev is True and not inside:
                    flip = round(float(d), 3)
                prev = inside
            mid_in = zone_map.locate((cx - 0.5 * nx, cy - 0.5 * ny))
            mid_out = zone_map.locate((cx + 0.5 * nx, cy + 0.5 * ny))
            ok_sides = mid_in.get("zone_id") == zid and mid_out.get("relation") == "outside_door" and mid_out.get("near_room") == zid
            rows.append({"zone_id": zid, "door": [round(cx, 2), round(cy, 2)], "flip_offset_m": flip,
                         "inside_label": mid_in["display_name"], "outside_label": mid_out["display_name"],
                         "ok": flip is not None and abs(flip) <= 0.02 and ok_sides})
    return rows


def reachable_fn(zone_map, free_space):
    fs = free_space
    safe = fs.distance - math.sqrt(2) * fs.resolution >= zone_map.radius
    lab, _ = ndimage.label(safe)
    start = lab[fs.cell(ELEVATOR_XY)]

    def reachable(p):
        r, c = fs.cell(p)
        return bool(0 <= r < fs.height and 0 <= c < fs.width and start and lab[r, c] == start)
    return reachable


def _nearest_gt(gts, p):
    return min(gts, key=lambda g: math.dist(g["center"], p)) if gts else None


def check_targets(zone_map, free_space, gt_doors, locations, start_xy=ELEVATOR_XY):
    """Validate every goal SemanticZoneMap resolves for the configured locations."""
    reachable = reachable_fn(zone_map, free_space)
    rows = []
    for loc in locations:
        lid = loc["location_id"]
        zone = zone_map.zones.get(lid)
        if zone is None:
            continue
        if zone.get("kind") == "room":
            modes = [None, "outside_door", "inside"]
        elif zone.get("kind") == "corridor":
            modes = ["corridor"]
        else:
            modes = [None]
        seen = set()
        for mode in modes:
            res = zone_map.resolve_goal(lid, mode, start_xy)
            key = (res["placement"], tuple(res["position"]))
            if key in seen:
                continue
            seen.add(key)
            p = tuple(res["position"]); found = zone_map.locate(p)
            clr = free_space.clearance(p)
            row = {"location_id": lid, "requested": mode or "default", "placement": res["placement"],
                   "position": [round(v, 3) for v in p], "clearance_m": round(clr, 3),
                   "collision_free": clr >= zone_map.radius, "reachable": reachable(p),
                   "located_as": found["display_name"], "greet": res["greet_on_arrival"]}
            checks = [row["collision_free"], row["reachable"]]
            if zone.get("kind") == "room" and res["placement"] == "outside_door":
                g = _nearest_gt(gt_doors.get(lid, []), p)
                nx, ny = g["outward"]; cx, cy = g["center"]
                along = (p[0] - cx) * nx + (p[1] - cy) * ny
                lateral = abs((p[0] - cx) * -ny + (p[1] - cy) * nx)
                if g["width_m"] > WIDE_OPENING_M:
                    # open side: the robot only has to face it from a point within the opening
                    lateral = 0.0 if _within_opening(p, g, zone_map.radius) else lateral
                want = math.atan2(-ny, -nx)
                herr = abs(math.degrees((res["arrival_heading_rad"] - want + math.pi) % (2 * math.pi) - math.pi))
                blocks = [z for z, gs in gt_doors.items() if z != lid for o in gs
                          if math.dist(p, o["center"]) < o["width_m"] / 2 + zone_map.radius]
                row.update(standoff_m=round(along, 3), lateral_err_m=round(lateral, 3), heading_err_deg=round(herr, 2),
                           blocks_other_door=blocks, zone_ok=found["relation"] == "outside_door" and found.get("near_room") == lid)
                checks += [row["zone_ok"], lateral <= 0.05, herr <= 1.0, not blocks, along > zone_map.radius]
            elif zone.get("kind") == "room":
                row["zone_ok"] = found["relation"] == "inside" and found["zone_id"] == lid
                checks.append(row["zone_ok"])
            elif zone.get("kind") == "corridor":
                row["zone_ok"] = found["zone_id"] == zone_map.corridor_id
                checks.append(row["zone_ok"])
            else:
                row["zone_ok"] = True
            row["ok"] = all(checks)
            rows.append(row)
    return rows


def run_static_checks(zone_map, free_space, locations, struct=None):
    struct = struct if struct is not None else floorplan_structure()
    gt = ground_truth_doors(zone_map, struct)
    doors, phantom = check_doors(zone_map, gt)
    return {
        "radius_m": zone_map.radius,
        "struct": struct,
        "gt_doors": gt,
        "doors": doors,
        "phantom_doors": phantom,
        "edges": check_edges(zone_map, struct),
        "connectivity": check_connectivity(zone_map, struct),
        "layout": check_layout(zone_map, free_space),
        "boundaries": check_boundaries(zone_map, gt),
        "targets": check_targets(zone_map, free_space, gt, locations),
    }
