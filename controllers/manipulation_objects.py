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
import xml.etree.ElementTree as ET
from pathlib import Path

from controllers.inspire_hand import GRASP_BIT, GRASP_SOLIMP, GRASP_SOLREF

ROOT = Path(__file__).resolve().parents[1]
MANIPULATION_CFG = ROOT / "configs/manipulation.json"
OBJECT_CONTYPE, OBJECT_CONAFFINITY = GRASP_BIT, GRASP_BIT | 1
SURFACE_CONTYPE = GRASP_BIT
PREFIX = {"bottle": "bottle_"}
# Bottle profile, as fractions of (height, radius): main body, shoulder, neck, cap.
BOTTLE_PARTS = (("body", 0.0, 0.73, 1.0), ("shoulder", 0.73, 0.85, 0.72),
                ("neck", 0.85, 0.92, 0.43), ("cap", 0.92, 1.0, 0.48))
BOTTLE_FILL = 0.85          # water column, fraction of the height (mass distribution)
BOTTLE_RGBA = {"body": "0.66 0.84 0.95 0.8", "shoulder": "0.66 0.84 0.95 0.8",
               "neck": "0.66 0.84 0.95 0.8", "cap": "0.10 0.35 0.75 1"}


def load_config(path=MANIPULATION_CFG):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def enabled_objects(cfg=None):
    """Objects to load into the scene: all configured ones when manipulation is enabled, else none
    (the scene is then exactly as before manipulation existed)."""
    cfg = load_config() if cfg is None else cfg
    return list(cfg["objects"]) if cfg.get("enabled") else []


def body_name(obj):
    """MuJoCo body name of a configured object (also the prefix of its geoms)."""
    return f"{PREFIX[obj['kind']]}{obj['id']}"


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
