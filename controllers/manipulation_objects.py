"""Objects the robot can pick up (configs/manipulation.json), built into the office scene.

Each object is a free body resting on a desk top, added when the scene is loaded and only while
manipulation is enabled (controllers/mujoco_scene.load_scene_model). Who touches whom (MuJoCo:
two geoms touch when the contype of one and the conaffinity of the other share a bit):

  geoms                         contype  conaffinity  touches
  robot links (*_collision)        0         1        floor only (unitree_rl_mjlab CollisionCfg)
  furniture                        0         0        nothing (navigation keeps the robot away)
  floor                            1         1        robot links, objects
  hand contact boxes               0         2        objects, desk tops (controllers/inspire_hand.py)
  executive desk tops              2         0        objects, hand contact boxes
  objects                          2         3        desk tops, hand boxes, floor, each other

So an object never pushes the robot's legs or body, and the robot still walks through the same
(visual-only) furniture as before. Geom names start with the kind's prefix ("bottle_") so the head
camera can label them (configs/perception.json camera.object_labels); they are never navigation
obstacles.
"""
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from controllers.inspire_hand import GRASP_BIT, GRASP_SOLIMP, GRASP_SOLREF

ROOT = Path(__file__).resolve().parents[1]
MANIPULATION_CFG = ROOT / "configs/manipulation.json"
# Destinations that are no semantic location (controllers/fetch_task.py, the agent's fetch_object / deliver_object):
RETURN_HOME = "Cho_Cu"        # fetch_object: back to the object's own place
DELIVER_HERE = "Tai_Day"      # deliver_object: back to where the robot stood when it took the order ("mang lại đây")
VIRTUAL_DESTINATIONS = {"fetch_object": RETURN_HOME, "deliver_object": DELIVER_HERE}
OBJECT_CONTYPE, OBJECT_CONAFFINITY = GRASP_BIT, GRASP_BIT | 1
SURFACE_CONTYPE = GRASP_BIT
PREFIX = {"bottle": "bottle_"}
# Bottle profile, as fractions of (height, radius): main body, shoulder, neck, cap.
BOTTLE_PARTS = (("body", 0.0, 0.73, 1.0), ("shoulder", 0.73, 0.85, 0.72),
                ("neck", 0.85, 0.92, 0.43), ("cap", 0.92, 1.0, 0.48))
BOTTLE_FILL = 0.85          # water column, fraction of the height (mass distribution)
BOTTLE_RGBA = {"body": "0.66 0.84 0.95 0.8", "shoulder": "0.66 0.84 0.95 0.8",
               "neck": "0.66 0.84 0.95 0.8", "cap": "0.10 0.35 0.75 1"}
# Putting an object on a desk from the control panel: its centre this far in from the desk edge on the aisle
# side (where the robot stands; deeper and the robot's body would have to reach into the desk to pick it) ...
PLACE_EDGE_M = (0.05, 0.20)
PLACE_END_M = 0.10           # ... and at least this far from the desk's two ends


def load_config(path=MANIPULATION_CFG):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def save_enabled(flag, path=MANIPULATION_CFG):
    """Turn manipulation on / off in configs/manipulation.json (control panel switch), keeping the file's layout
    and line endings (only that one word changes)."""
    path = Path(path)
    text = path.read_bytes().decode("utf-8")
    new, n = re.subn(r'("enabled"\s*:\s*)(true|false)', lambda m: m.group(1) + ("true" if flag else "false"), text, count=1)
    if n != 1:
        cfg = json.loads(text)
        cfg["enabled"] = bool(flag)
        new = json.dumps(cfg, ensure_ascii=False, indent=2) + "\n"
    path.write_bytes(new.encode("utf-8"))


def desk_areas(model, data, cfg=None):
    """Desks an object can be put on, one per place spot (configs/manipulation.json place_spots):
    {location_id: {"desk": (x0, x1, y0, y1), "x": (lo, hi), "y": (lo, hi), "z": top, "spot": (x, y)}}.
    desk = the desk top (a box geom of SURFACE_CONTYPE, the one under the spot); x / y = where an object may
    stand on it: PLACE_EDGE_M in from the edge nearest the spot (the aisle side), PLACE_END_M clear of the
    ends; spot = the place spot itself."""
    cfg = load_config() if cfg is None else cfg
    tops = []
    for g in range(model.ngeom):
        if model.geom_bodyid[g] != 0 or int(model.geom_contype[g]) != SURFACE_CONTYPE:
            continue
        ext = np.abs(data.geom_xmat[g].reshape(3, 3)) @ model.geom_size[g]
        c = data.geom_xpos[g]
        tops.append((c[0] - ext[0], c[0] + ext[0], c[1] - ext[1], c[1] + ext[1], c[2] + ext[2]))
    areas = {}
    for loc, spot in cfg.get("place_spots", {}).items():
        x, y = spot["position_m"]
        top = next((t for t in tops if t[0] <= x <= t[1] and t[2] <= y <= t[3]), None)
        if top is None:
            continue
        x0, x1, y0, y1, z = top
        lo, hi = PLACE_EDGE_M
        edge = min((x1 - x, "+x"), (x - x0, "-x"), (y1 - y, "+y"), (y - y0, "-y"))[1]
        if edge in ("+x", "-x"):
            ax = (x1 - hi, x1 - lo) if edge == "+x" else (x0 + lo, x0 + hi)
            ay = (y0 + PLACE_END_M, y1 - PLACE_END_M)
        else:
            ay = (y1 - hi, y1 - lo) if edge == "+y" else (y0 + lo, y0 + hi)
            ax = (x0 + PLACE_END_M, x1 - PLACE_END_M)
        areas[loc] = {"desk": (x0, x1, y0, y1), "x": ax, "y": ay, "z": float(z), "spot": (float(x), float(y))}
    return areas


def enabled_objects(cfg=None):
    """Objects to load into the scene: all configured ones when manipulation is enabled, else none
    (the scene is then exactly as before manipulation existed)."""
    cfg = load_config() if cfg is None else cfg
    return list(cfg["objects"]) if cfg.get("enabled") else []


def body_name(obj):
    """MuJoCo body name of a configured object (also the prefix of its geoms)."""
    return f"{PREFIX[obj['kind']]}{obj['id']}"


def display_name(obj):
    """Name of a configured object for the operator, e.g. "Chai nước"."""
    return obj.get("display_name", obj["id"])


def add_objects(worldbody, objects):
    """Append the configured objects to an MJCF <worldbody> (after the robot: its qpos stay first)."""
    for obj in objects:
        if obj["kind"] not in PREFIX:
            raise ValueError(f"Unknown object kind {obj['kind']!r} (known: {', '.join(PREFIX)})")
        _add_bottle(worldbody, obj)


def _add_bottle(worldbody, obj):
    name = body_name(obj)
    x, y = obj["position_m"]
    r, h, m = float(obj["radius_m"]), float(obj["height_m"]), float(obj["mass_kg"])
    body = ET.SubElement(worldbody, "body", name=name, pos=f"{x:.4f} {y:.4f} {float(obj['surface_z_m']):.4f}")
    ET.SubElement(body, "freejoint", name=f"{name}_free")
    fill = BOTTLE_FILL * h
    ixx = m * (3.0 * r * r + fill * fill) / 12.0
    izz = 0.5 * m * r * r
    ET.SubElement(body, "inertial", pos=f"0 0 {fill / 2.0:.4f}", mass=f"{m:g}",
                  diaginertia=f"{ixx:.6g} {ixx:.6g} {izz:.6g}")
    friction = f"{float(obj.get('friction', 1.0)):g} 0.02 0.001"
    for part, z0, z1, rf in BOTTLE_PARTS:
        ET.SubElement(body, "geom", name=f"{name}_{part}", type="cylinder",
                      pos=f"0 0 {(z0 + z1) / 2.0 * h:.4f}", size=f"{rf * r:.4f} {(z1 - z0) / 2.0 * h:.4f}",
                      rgba=BOTTLE_RGBA[part], contype=str(OBJECT_CONTYPE), conaffinity=str(OBJECT_CONAFFINITY),
                      condim="4", friction=friction, solref=GRASP_SOLREF, solimp=GRASP_SOLIMP, group="1")
    # Printed label around the middle: display only.
    ET.SubElement(body, "geom", name=f"{name}_label", type="cylinder", pos=f"0 0 {0.42 * h:.4f}",
                  size=f"{1.03 * r:.4f} {0.12 * h:.4f}", rgba="0.12 0.42 0.80 1",
                  contype="0", conaffinity="0", group="1")
