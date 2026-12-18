"""Giving directions ("chỉ đường"): the robot stays where it is and tells a person how to walk to a
location. Unlike a trip ("dẫn đường") nothing moves along the route.

The route is the shortest walk on the scanned free floor (the same planner a free trip starts from, but
without the robot's keep-right lanes and rounded corners: a person just walks the shortest way) over the
static map (people are left out: they move), then described as a few legs:
  * the polyline is simplified (small jogs disappear),
  * each leg gets a turn word (đi thẳng / chếch / rẽ trái / rẽ phải / quay lại) and a rounded distance,
  * landmarks from the SemanticZoneMap: rooms entered / left, doors passed on the left / right,
  * on arrival: on which side the target is (the arrival heading of the location).
Distances and turns are relative to the walker, so they hold whichever way the person faces. The first
leg is given as the direction the robot points at (point_heading_rad, world frame).
Pure functions: safe to run on the planning worker thread.
"""
import math
from itertools import pairwise

from navigation.free_space import planner_for
from navigation.free_trip import path_length
from navigation.global_planner import NoValidPath

SIMPLIFY_M = 0.45        # Douglas-Peucker tolerance: lane shifts / corner arcs are smaller than this
MIN_LEG_M = 1.0          # shorter interior legs are merged into one corner
TURN_MIN_DEG = 25.0      # smaller heading changes count as "straight on"
SOFT_TURN_DEG = 50.0     # a bend below this next to a leg shorter than SOFT_LEG_M is merged away
SOFT_LEG_M = 3.0
SAMPLE_M = 0.25          # spacing of the samples used for zones and doors
DOOR_PASS_M = 2.2        # a doorway this close to the path is a landmark ("cửa ... bên trái")
MAX_DOORS_PER_LEG = 3
WALK_SPEED_M_S = 1.0     # a person's leisurely indoor pace, for the time estimate
ALREADY_THERE_M = 1.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def heading(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


# ---------------------------------------------------------------------------------- geometry
def _rdp(points, eps):
    """Ramer-Douglas-Peucker simplification (iterative, keeps the end points)."""
    if len(points) < 3:
        return list(points)
    keep = [False] * len(points)
    keep[0] = keep[-1] = True
    stack = [(0, len(points) - 1)]
    while stack:
        i, j = stack.pop()
        a, b = points[i], points[j]
        L = math.dist(a, b)
        best, idx = -1.0, None
        for k in range(i + 1, j):
            p = points[k]
            if L < 1e-9:
                d = math.dist(p, a)
            else:
                d = abs((b[0] - a[0]) * (a[1] - p[1]) - (a[0] - p[0]) * (b[1] - a[1])) / L
            if d > best:
                best, idx = d, k
        if idx is not None and best > eps:
            keep[idx] = True
            stack += [(i, idx), (idx, j)]
    return [p for p, k in zip(points, keep) if k]


def simplify_path(path, eps=SIMPLIFY_M, min_leg=MIN_LEG_M, min_turn_deg=TURN_MIN_DEG):
    """A walkable polyline -> the few straight legs a person would describe."""
    pts = [tuple(map(float, p[:2])) for p in path]
    clean = [pts[0]]
    for p in pts[1:]:
        if math.dist(p, clean[-1]) > 1e-3:
            clean.append(p)
    pts = _rdp(clean, eps)
    min_turn = math.radians(min_turn_deg)
    changed = True
    while changed and len(pts) > 2:
        changed = False
        # A tiny first / last leg (escape step, final alignment) is not worth a sentence.
        if math.dist(pts[0], pts[1]) < 0.6 * min_leg:
            del pts[1]; changed = True; continue
        if math.dist(pts[-2], pts[-1]) < 0.6 * min_leg:
            del pts[-2]; changed = True; continue
        # A short interior leg (two quick corners) becomes a single corner at its middle.
        for i in range(1, len(pts) - 2):
            if math.dist(pts[i], pts[i + 1]) < min_leg:
                a, b = pts[i], pts[i + 1]
                pts[i:i + 2] = [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)]
                changed = True
                break
        if changed:
            continue
        # Nearly straight joints are not turns; a slight bend next to a short leg (weaving between
        # desks) is not worth its own sentence either.
        for i in range(1, len(pts) - 1):
            bend = abs(wrap(heading(pts[i], pts[i + 1]) - heading(pts[i - 1], pts[i])))
            short = min(math.dist(pts[i - 1], pts[i]), math.dist(pts[i], pts[i + 1])) < SOFT_LEG_M
            if bend < min_turn or (bend < math.radians(SOFT_TURN_DEG) and short):
                del pts[i]; changed = True
                break
    return pts


def _densify(path, step=SAMPLE_M):
    """(point, arc length) samples every `step` metres along the path."""
    out = [(tuple(path[0][:2]), 0.0)]
    s = 0.0
    for a, b in pairwise(path):
        L = math.dist(a, b)
        n = max(1, math.ceil(L / step))
        for k in range(1, n + 1):
            t = k / n
            out.append(((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])), s + t * L))
        s += L
    return out


def _arc_positions(vertices, samples):
    """Arc length (along the original path) of each simplified vertex, monotone."""
    pos, j = [], 0
    for v in vertices:
        best = j
        for k in range(j, len(samples)):
            if math.dist(samples[k][0], v) < math.dist(samples[best][0], v):
                best = k
        pos.append(samples[best][1])
        j = best
    pos[0], pos[-1] = 0.0, samples[-1][1]
    return pos


# --------------------------------------------------------------------------------- wording
def turn_phrase(delta):
    deg = math.degrees(delta)
    side = "trái" if deg > 0 else "phải"
    if abs(deg) < TURN_MIN_DEG:
        return "đi thẳng"
    if abs(deg) < 60:
        return f"chếch sang {side}"
    if abs(deg) < 150:
        return f"rẽ {side}"
    return "quay ngược lại"


def side_phrase(delta):
    """Where something lies for a walker, delta = its bearing minus the walking heading."""
    deg = math.degrees(wrap(delta))
    if abs(deg) <= 45:
        return "ngay phía trước"
    if abs(deg) >= 135:
        return "phía sau lưng"
    return "bên tay trái" if deg > 0 else "bên tay phải"


def robot_side_phrase(delta):
    """Bearing relative to the robot's own facing (before it turns to point)."""
    deg = math.degrees(wrap(delta))
    if abs(deg) <= 30:
        return "phía trước robot"
    if abs(deg) >= 150:
        return "phía sau lưng robot"
    return "bên trái robot" if deg > 0 else "bên phải robot"


def distance_phrase(m):
    if m < 1.5:
        return "vài bước"
    if m < 20:
        return f"khoảng {round(m)} m"
    return f"khoảng {5 * round(m / 5)} m"


def _join(names):
    return names[0] if len(names) == 1 else ", ".join(names[:-1]) + " rồi " + names[-1]


# ------------------------------------------------------------------------------- landmarks
def _zone_track(samples, zone_map):
    """Zone id per sample (rooms and the corridor; None outside every zone keeps the previous one)."""
    track, last = [], None
    for p, _ in samples:
        zid = zone_map.locate(p).get("zone_id") if zone_map is not None else None
        last = zid if zid is not None else last
        track.append(last)
    return track


def _zone_name(zone_map, zid):
    z = zone_map.zones.get(zid) if zone_map is not None else None
    return z["display_name"] if z else str(zid)


def _doors_passed(samples, track, legs, zone_map, skip):
    """Doors of rooms the walker does not enter, passed close by: per leg, ordered along the way."""
    out = [[] for _ in legs]
    if zone_map is None:
        return out
    total = samples[-1][1]
    for zid, doors in zone_map.doorways.items():
        if zid in skip:
            continue
        for d in doors:
            best = min(range(len(samples)), key=lambda k: math.dist(samples[k][0], d["center"]))
            p, s = samples[best]
            if math.dist(p, d["center"]) > DOOR_PASS_M or s < 1.0 or s > total - 1.0:
                continue
            k = next((i for i, (s0, s1, _) in enumerate(legs) if s0 <= s <= s1), None)
            if k is None:
                continue
            h = legs[k][2]
            v = (d["center"][0] - p[0], d["center"][1] - p[1])
            side = "trái" if math.cos(h) * v[1] - math.sin(h) * v[0] > 0 else "phải"
            out[k].append((s, f"cửa {_zone_name(zone_map, zid)}", side))
    for k, row in enumerate(out):
        row.sort()
        seen, unique = set(), []
        for item in row:                     # a room with two doors on the same side is named once
            if (item[1], item[2]) not in seen:
                seen.add((item[1], item[2])); unique.append(item)
        out[k] = unique[:MAX_DOORS_PER_LEG]
    return out


# -------------------------------------------------------------------------------- describe
def describe_route(path, zone_map=None, robot_yaw=None, goal_yaw=None, target=None, pointing=True):
    """Directions for `path` (robot position -> goal).

    target: dict(location_id, display_name, zone_kind ('room'|'point'|'corridor'), placement).
    pointing: the robot points the first leg out with its arm; otherwise it is told relative to the robot.
    Returns a JSON-friendly dict: steps (Vietnamese sentences + data), arrival, summary,
    total_m, walk_s, point_heading_rad (world heading the robot should point at)."""
    target = dict(target or {})
    name = target.get("display_name") or target.get("location_id") or "đích"
    total = path_length(path)
    start_zone = zone_map.locate(tuple(path[0][:2])) if zone_map is not None else {}
    here = start_zone.get("display_name")
    base = dict(location_id=target.get("location_id"), display_name=name, from_zone=here,
                total_m=round(total, 1), walk_s=int(round(total / WALK_SPEED_M_S)))
    inside = (target.get("zone_kind") == "room" and start_zone.get("relation") == "inside"
              and start_zone.get("zone_id") == target.get("location_id"))
    if total < ALREADY_THERE_M or inside:
        point = None
        text = f"Bạn đang ở ngay {name} rồi."
        if inside:
            text = f"Chúng ta đang ở trong {name} rồi."
        elif goal_yaw is not None and target.get("zone_kind") == "point":
            text, point = f"{name} ở ngay đây, phía tay tôi chỉ.", goal_yaw
        return dict(base, steps=[], arrival=dict(text=text, side=None), summary=text, point_heading_rad=point,
                    first_direction=None)

    verts = simplify_path(path)
    samples = _densify([tuple(p[:2]) for p in path])
    arcs = _arc_positions(verts, samples)
    legs = [(arcs[i], arcs[i + 1], heading(verts[i], verts[i + 1])) for i in range(len(verts) - 1)]
    track = _zone_track(samples, zone_map)

    # Zone changes along the way -> the leg they happen on.
    events = [[] for _ in legs]
    visited = {z for z in track if z is not None}
    corridor = getattr(zone_map, "corridor_id", None)
    for k in range(1, len(samples)):
        a, b = track[k - 1], track[k]
        if a == b or b is None:
            continue
        s = samples[k][1]
        i = next((i for i, (s0, s1, _) in enumerate(legs) if s0 <= s <= s1), len(legs) - 1)
        if b == corridor:
            events[i].append(f"ra khỏi {_zone_name(zone_map, a)}, ra hành lang" if a else "ra hành lang")
        else:
            events[i].append(f"vào {_zone_name(zone_map, b)}")
    dest_zone = target.get("location_id")
    doors = _doors_passed(samples, track, legs, zone_map, visited | {dest_zone})

    steps = []
    for i, (s0, s1, h) in enumerate(legs):
        length = s1 - s0
        if i == 0:
            if pointing or robot_yaw is None:
                action = "đi theo hướng tay tôi chỉ"
            else:
                action = f"từ chỗ tôi đứng, đi về {robot_side_phrase(wrap(h - robot_yaw)).replace('robot', 'tôi')}"
        else:
            action = turn_phrase(wrap(h - legs[i - 1][2]))
        along = None
        if track:
            mid = next((track[k] for k in range(len(samples)) if samples[k][1] >= (s0 + s1) / 2), track[-1])
            along = _zone_name(zone_map, mid) if mid else None
        text = f"{action[0].upper()}{action[1:]}, đi {distance_phrase(length)}"
        if along == _zone_name(zone_map, corridor) and not events[i]:
            text += " dọc hành lang"
        if doors[i]:
            by_side = {}
            for _, door, side in doors[i]:
                by_side.setdefault(side, []).append(door)
            text += "; đi qua " + ", ".join(f"{_join(v)} bên tay {side}" for side, v in by_side.items())
        if events[i]:
            text += "; " + ", ".join(events[i])
        steps.append(dict(action=action, distance_m=round(length, 1), along=along,
                          doors=[dict(name=d, side=sd) for _, d, sd in doors[i]], events=list(events[i]),
                          text=text + "."))

    last_h = legs[-1][2]
    kind, placement = target.get("zone_kind"), target.get("placement")
    if goal_yaw is None:
        arrival = f"Tới nơi là {name}."
        side = None
    else:
        side = side_phrase(wrap(goal_yaw - last_h))
        if kind == "room" and placement == "outside_door":
            arrival = f"Cửa {name} ở {side}."
        elif kind == "room":
            arrival = f"Lúc đó bạn đã ở trong {name}."
        elif side == "phía sau lưng":
            # A place (lobby) rather than an object: its arrival heading says nothing useful.
            arrival, side = f"Tới đó là {name}.", None
        else:
            arrival = f"{name} ở {side}."
    first = robot_side_phrase(wrap(legs[0][2] - robot_yaw)) if robot_yaw is not None else None
    summary = " ".join(f"{k + 1}. {st['text']}" for k, st in enumerate(steps)) + " " + arrival
    summary += f" Tổng quãng đường {distance_phrase(total)}"
    seconds = total / WALK_SPEED_M_S
    summary += ("." if total < 15 else ", đi bộ chưa tới 1 phút." if seconds < 50
                else f", đi bộ chừng {max(1, round(seconds / 60))} phút.")
    return dict(base, steps=steps, arrival=dict(text=arrival, side=side), summary=summary,
                point_heading_rad=legs[0][2], first_direction=first)


def walking_path(grid, position, goal):
    """Shortest walk on the scanned free floor (no keep-right lanes, no corner arcs)."""
    lane = grid.map
    if getattr(lane, "free_space", None) is None:
        raise NoValidPath("Chỉ đường cần bản đồ quét (free space)")
    planner = planner_for(lane)
    try:
        return [tuple(p[:2]) for p in planner.path(planner.flood(tuple(position[:2])), tuple(goal))]
    except NoValidPath:
        raise NoValidPath("Không tìm được đường đi tới đó trên bản đồ") from None


def plan_directions(grid, zone_map, position, robot_yaw, goal, goal_yaw, target, pointing=True):
    """Plan the walk from `position` to `goal` on `grid` (the static map) and describe it.
    Runs on the planning worker: touches no simulation state."""
    path = walking_path(grid, position, goal)
    out = describe_route(path, zone_map, robot_yaw, goal_yaw, target, pointing)
    out["route"] = [[round(p[0], 2), round(p[1], 2)] for p in simplify_path(path)]
    return out
