"""Semantic Zone Map: auto-detect doorways from FreeSpace and resolve 'outside_door' vs 'inside' goals."""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ZONES_PATH = ROOT / "configs/semantic_zones.json"


def _in_rect(xy, rect, eps=1e-4):
    x, y = xy
    x0, y0, x1, y1 = rect
    return (x0 - eps) <= x <= (x1 + eps) and (y0 - eps) <= y <= (y1 + eps)


def _in_zone(xy, zone, eps=1e-4):
    return any(_in_rect(xy, r, eps) for r in zone.get("rects", ()))


def _shared_edges(room_rects, corr_rects):
    """Find axis-aligned shared boundary segments between a room and the corridor, with outward normal into corridor."""
    segments = []
    tol = 0.08
    for rx0, ry0, rx1, ry1 in room_rects:
        for cx0, cy0, cx1, cy1 in corr_rects:
            # Vertical shared edges: room east -> corridor west (+1, 0) or room west -> corridor east (-1, 0)
            if abs(rx1 - cx0) <= tol:
                lo, hi = max(ry0, cy0), min(ry1, cy1)
                if hi - lo > 0.4:
                    segments.append(((rx1, lo), (rx1, hi), (1.0, 0.0)))
            if abs(rx0 - cx1) <= tol:
                lo, hi = max(ry0, cy0), min(ry1, cy1)
                if hi - lo > 0.4:
                    segments.append(((rx0, lo), (rx0, hi), (-1.0, 0.0)))
            # Horizontal shared edges: room north -> corridor south (0, +1) or room south -> corridor north (0, -1)
            if abs(ry1 - cy0) <= tol:
                lo, hi = max(rx0, cx0), min(rx1, cx1)
                if hi - lo > 0.4:
                    segments.append(((lo, ry1), (hi, ry1), (0.0, 1.0)))
            if abs(ry0 - cy1) <= tol:
                lo, hi = max(rx0, cx0), min(rx1, cx1)
                if hi - lo > 0.4:
                    segments.append(((lo, ry0), (hi, ry0), (0.0, -1.0)))
    return segments


class SemanticZoneMap:
    """Auto-discovers room doorways from FreeSpace and computes outside_door / inside / corridor targets."""
    def __init__(self, free_space, radius: float = 0.32, config_path: Path = DEFAULT_ZONES_PATH):
        self.free_space = free_space
        self.radius = float(radius)
        self.data = json.loads(Path(config_path).read_text(encoding="utf-8-sig"))
        self.corridor_id = self.data.get("corridor_id", "Hanh_Lang")
        self.outside_offset = float(self.data.get("outside_door_offset_m", 0.85))
        self.inside_depth = float(self.data.get("inside_target_depth_m", 1.8))
        self.zones = {z["zone_id"]: z for z in self.data["zones"]}
        self.corridor = self.zones[self.corridor_id]
        self.doorways = {}
        if self.free_space is not None:
            self._detect_all_doorways()

    def _detect_all_doorways(self):
        """Scan shared room/corridor edges against FreeSpace to find every real open doorway."""
        corr_rects = self.corridor.get("rects", ())
        step = max(0.04, float(self.free_space.resolution))
        for zid, zone in self.zones.items():
            if zone.get("kind") != "room":
                continue
            found = []
            for (x0, y0), (x1, y1), normal in _shared_edges(zone.get("rects", ()), corr_rects):
                length = math.hypot(x1 - x0, y1 - y0)
                n_samples = max(2, int(round(length / step)) + 1)
                cluster = []
                for i in range(n_samples):
                    t = i / (n_samples - 1)
                    pt = (x0 + t * (x1 - x0), y0 + t * (y1 - y0))
                    if self.free_space.clear(pt, self.radius):
                        cluster.append(pt)
                    else:
                        if len(cluster) >= 2:
                            found.append(self._summarize_door(cluster, normal))
                        cluster = []
                if len(cluster) >= 2:
                    found.append(self._summarize_door(cluster, normal))
            self.doorways[zid] = found

    @staticmethod
    def _summarize_door(cluster, normal):
        cx = sum(p[0] for p in cluster) / len(cluster)
        cy = sum(p[1] for p in cluster) / len(cluster)
        width = math.hypot(cluster[-1][0] - cluster[0][0], cluster[-1][1] - cluster[0][1])
        return {"center": (round(cx, 3), round(cy, 3)), "outward": normal, "width_m": round(width, 2)}

    def locate(self, xy):
        """Return the semantic zone containing xy (prioritizes rooms over corridor)."""
        for zid, z in self.zones.items():
            if z.get("kind") == "room" and _in_zone(xy, z):
                return {"zone_id": zid, "display_name": z["display_name"], "relation": "inside"}
        if _in_zone(xy, self.corridor):
            # Check if standing right outside a room's doorway
            best = None
            for zid, doors in self.doorways.items():
                for d in doors:
                    dist = math.dist(xy, d["center"])
                    if dist <= 1.6 and (best is None or dist < best[0]):
                        best = (dist, zid)
            if best is not None:
                z = self.zones[best[1]]
                return {
                    "zone_id": self.corridor_id,
                    "display_name": f"Hành lang (trước cửa {z['display_name']})",
                    "near_room": best[1],
                    "relation": "outside_door",
                }
            return {"zone_id": self.corridor_id, "display_name": self.corridor["display_name"], "relation": "corridor"}
        return {"zone_id": None, "display_name": "Khu vực khác", "relation": "unknown"}

    def _pick_door(self, zone_id, robot_xy):
        doors = self.doorways.get(zone_id) or []
        if not doors:
            return None
        if robot_xy is None:
            return doors[0]
        return min(doors, key=lambda d: math.dist(robot_xy, d["center"]))

    def resolve_goal(self, zone_id: str, placement: str | None = None, robot_xy=None):
        """Compute exact (x, y), arrival_heading_rad, and label for a zone + placement ('outside_door' | 'inside' | 'corridor')."""
        if zone_id == self.corridor_id or placement == "corridor":
            return self._resolve_corridor_exit(robot_xy)
        zone = self.zones.get(zone_id)
        if zone is None:
            raise ValueError(f"Unknown semantic zone: {zone_id}")

        kind = zone.get("kind")
        if kind == "point":
            pt = tuple(float(v) for v in zone["point"])
            return {
                "zone_id": zone_id,
                "display_name": zone["display_name"],
                "placement": "outside_door",
                "position": pt,
                "arrival_heading_rad": zone.get("arrival_heading_rad"),
                "greet_on_arrival": bool(zone.get("greet_on_arrival", False)),
            }

        mode = placement or zone.get("default_placement", "outside_door")
        door = self._pick_door(zone_id, robot_xy)
        if mode == "outside_door" and door is None and zone.get("greet_on_arrival"):
            # Meeting rooms are only entered on request: never fall back to an inside spot.
            raise ValueError(f"Không tìm thấy cửa {zone['display_name']} trên bản đồ quét")
        if mode == "outside_door" and door is not None:
            cx, cy = door["center"]
            nx, ny = door["outward"]
            # Step outward into the corridor; shrink slightly if a tight corridor sits opposite
            best_pt = None
            for dist in (self.outside_offset, 0.72, 0.60, 0.48):
                cand = (round(cx + dist * nx, 3), round(cy + dist * ny, 3))
                if self.free_space is None or self.free_space.clear(cand, self.radius):
                    best_pt = cand
                    break
            if best_pt is None:
                best_pt = (round(cx + 0.55 * nx, 3), round(cy + 0.55 * ny, 3))
            # Face inward toward the doorway (-normal)
            heading = math.atan2(-ny, -nx)
            return {
                "zone_id": zone_id,
                "display_name": f"cửa {zone['display_name']}" if not zone.get("greet_on_arrival") else zone["display_name"],
                "placement": "outside_door",
                "position": best_pt,
                "arrival_heading_rad": heading,
                "greet_on_arrival": bool(zone.get("greet_on_arrival", False)),
            }

        # mode == "inside" (or room with no direct corridor doorway): pick a spacious safe spot inside the room
        best = self._pick_inside_spot(zone, door)
        if best is None:
            raise ValueError(f"Không tìm thấy vị trí trống an toàn bên trong {zone['display_name']}")
        heading = math.atan2(-door["outward"][1], -door["outward"][0]) if door else None
        return {
            "zone_id": zone_id,
            "display_name": zone["display_name"],
            "placement": "inside",
            "position": best,
            "arrival_heading_rad": heading,
            "greet_on_arrival": False,  # Never bow/step-aside when entering inside a room
        }

    def _pick_inside_spot(self, zone, door):
        """Find a safe, spacious free point inside `zone`, preferring ~1.5-2.5m inward from the doorway."""
        if self.free_space is None:
            x0, y0, x1, y1 = zone["rects"][0]
            return ((x0 + x1) / 2.0, (y0 + y1) / 2.0)

        # Anchor point ~inside_depth meters inside from the doorway (or rect center)
        if door is not None:
            cx, cy = door["center"]
            nx, ny = door["outward"]
            anchor = (cx - self.inside_depth * nx, cy - self.inside_depth * ny)
        else:
            x0, y0, x1, y1 = zone["rects"][0]
            anchor = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)

        best_score = -1e9
        best_pt = None
        step = 0.20
        for x0, y0, x1, y1 in zone.get("rects", ()):
            x = x0 + self.radius + 0.12
            while x <= x1 - self.radius - 0.12:
                y = y0 + self.radius + 0.12
                while y <= y1 - self.radius - 0.12:
                    pt = (round(x, 3), round(y, 3))
                    cl = self.free_space.clearance(pt)
                    if cl > self.radius + 0.08:
                        # Prefer spacious spots close to anchor (not jammed into far corners)
                        score = min(cl, 1.2) * 1.5 - 0.35 * math.dist(pt, anchor)
                        if score > best_score:
                            best_score = score
                            best_pt = pt
                    y += step
                x += step
        return best_pt

    def _resolve_corridor_exit(self, robot_xy):
        """Pick the nearest safe spot inside the green corridor zone."""
        if robot_xy is None:
            return {
                "zone_id": self.corridor_id,
                "display_name": self.corridor["display_name"],
                "placement": "corridor",
                "position": (14.52, 8.83),
                "arrival_heading_rad": None,
                "greet_on_arrival": False,
            }
        # If robot is inside a room that has a detected doorway, exit right outside that room's door
        loc = self.locate(robot_xy)
        if loc["relation"] == "inside" and loc["zone_id"] in self.doorways and self.doorways[loc["zone_id"]]:
            res = self.resolve_goal(loc["zone_id"], "outside_door", robot_xy)
            res["display_name"] = "Hành lang"
            res["greet_on_arrival"] = False
            return res
        # Otherwise find nearest clear point inside corridor rects
        best_d = 1e9
        best_pt = (14.52, 8.83)
        for x0, y0, x1, y1 in self.corridor.get("rects", ()):
            cx = max(x0 + 0.6, min(x1 - 0.6, robot_xy[0]))
            cy = max(y0 + 0.6, min(y1 - 0.6, robot_xy[1]))
            pt = (round(cx, 3), round(cy, 3))
            if self.free_space is None or self.free_space.clear(pt, self.radius):
                d = math.dist(robot_xy, pt)
                if d < best_d:
                    best_d = d
                    best_pt = pt
        return {
            "zone_id": self.corridor_id,
            "display_name": "Hành lang",
            "placement": "corridor",
            "position": best_pt,
            "arrival_heading_rad": None,
            "greet_on_arrival": False,
        }
