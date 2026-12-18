"""Inspire RH56DFTP dexterous hands (G1 Edu Ultimate C-U6) for the MuJoCo G1 model.

Source: Unitree's official g1_29dof_rev_1_0_with_inspire_hand_FTP.urdf (unitree_ros, pinned in
UPSTREAM_COMMIT), stored in assets/robot/upstream/. Each hand has 6 actuated joints (thumb
rotation + thumb bend, index, middle, ring, little) and 6 coupled joints (URDF <mimic>, here
MuJoCo joint equalities): 29 body + 2 x 6 = 41 DoF, as on the real robot. The 17 tactile pads per
hand are kept as fixed links (mass + visual); they carry no sensor in the simulation.

The locomotion policies (RL, SONIC) only read and command the 29 body joints by name; the
fingers are held in HAND_DEFAULT_POSE by their own position actuators.
"""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
# Which hands the MuJoCo G1 wears: "inspire" (real robot, default) or "rubber" (the original
# 29-DoF model's rubber hands). Changed from the control panel (restarts the simulation).
HANDS_CFG = ROOT / "configs/robot_hands.json"
HAND_OPTIONS = {"inspire": "Tay Inspire RH56DFTP", "rubber": "Tay cao su (cũ)"}
DEFAULT_HANDS = "inspire"


def load_hands_setting(path=HANDS_CFG):
    try:
        kind = json.loads(Path(path).read_text(encoding="utf-8")).get("hands", DEFAULT_HANDS)
    except (OSError, ValueError):
        return DEFAULT_HANDS
    return kind if kind in HAND_OPTIONS else DEFAULT_HANDS


def save_hands_setting(kind, path=HANDS_CFG):
    if kind not in HAND_OPTIONS:
        raise ValueError(f"Loại tay không hợp lệ: {kind!r} (chọn {', '.join(HAND_OPTIONS)})")
    Path(path).write_text(json.dumps({"hands": kind}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
INSPIRE_URDF = ROOT / "assets/robot/upstream/g1_29dof_rev_1_0_with_inspire_hand_FTP.urdf"
UPSTREAM_COMMIT = "725b59b6de39a26c425632120c89f23c49a36f1e"
MESH_URL = (f"https://raw.githubusercontent.com/unitreerobotics/unitree_ros/{UPSTREAM_COMMIT}"
            "/robots/g1_description/meshes/")
SIDES = ("left", "right")

ACTUATED = ("thumb_1", "thumb_2", "index_1", "middle_1", "ring_1", "little_1")
# Relaxed, slightly curled hand (rad; 0 = fully open, upper limits 1.16 / 0.59 / 1.44).
HAND_DEFAULT_POSE = {"thumb_1": 0.30, "thumb_2": 0.15, "index_1": 0.25, "middle_1": 0.25,
                     "ring_1": 0.25, "little_1": 0.25}
# Finger drives: small, light links (~10-40 g). Fingertip force of the real hand is ~10 N.
HAND_KP, HAND_KV, HAND_FORCE = 1.0, 0.05, 1.0
HAND_ARMATURE, HAND_DAMPING = 0.001, 0.01
# Collision stand-in for the whole hand (robot geoms only collide with the world): a capsule
# through the palm centre line (measured from the meshes, wrist-yaw frame) to the fingertips of
# the relaxed hand.
HAND_COLLISION = {"left": {"size": "0.04", "fromto": "0.07 -0.008 0.01 0.23 -0.02 0.005"},
                  "right": {"size": "0.04", "fromto": "0.07 0.008 0.01 0.23 0.02 0.005"}}

# Grasp contact (picking up the water bottle, configs/manipulation.json). The capsule above only
# touches the floor; for grasping, the palm and every finger segment also get boxes fitted to
# their meshes. They use their own collision bit, GRASP_BIT, shared only with objects meant to be
# handled (the bottle, the desk tops it stands on): never the robot itself, the floor or the
# furniture the robot walks past, so walking is unchanged.
GRASP_BIT = 2
HAND_MESH_DIR = ROOT / "assets/robot/mujoco_g1/assets"
CONTACT_LINKS = ("base_link", "thumb_2", "thumb_3", "thumb_4", "index_1", "index_2", "middle_1",
                 "middle_2", "ring_1", "ring_2", "little_1", "little_2")
# The palm (base_link) is fitted as slabs along the hand (its z axis, m): 0-0.03 is the wrist flange.
PALM_SLABS_M = (0.03, 0.07, 0.10, 0.155)
CONTACT_FRICTION = "1.0 0.02 0.001"
# Grasp contacts (these boxes and the objects) are stiffer than MuJoCo's default (solref 0.02 1, solimp
# 0.9 0.95): with soft contacts a held bottle creeps down through the closed fingers, ~0.4 cm/s while
# walking, and dropped after ~10 s (MuJoCo trials); with these ~0.1 cm/s. The time constant is at its
# minimum, 2 x the 5 ms timestep. Only contacts on collision bit GRASP_BIT use them: walking is unchanged.
GRASP_SOLREF = "0.01 1"
GRASP_SOLIMP = "0.95 0.99 0.001 0.5 2"


def actuated_joints(side):
    return [f"{side}_{n}_joint" for n in ACTUATED]


def all_actuated_joints():
    return [j for s in SIDES for j in actuated_joints(s)]


def default_targets():
    return {f"{s}_{n}_joint": v for s in SIDES for n, v in HAND_DEFAULT_POSE.items()}


def _rpy_to_quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def _fmt(values):
    return " ".join(f"{float(v):.9g}" for v in values)


def _floats(text, default="0 0 0"):
    return [float(v) for v in (text or default).split()]


def contact_boxes(link_name, mesh_dir=HAND_MESH_DIR):
    """Boxes [(centre, quat wxyz, half sizes)] in the link frame enclosing a hand link's mesh:
    the palm as slabs along the hand (PALM_SLABS_M), a finger segment as one box, the smaller of
    its axis-aligned and principal-axes boxes."""
    from controllers.mesh_lod import read_stl
    v, _ = read_stl(Path(mesh_dir) / f"{link_name}.STL")
    identity = (1.0, 0.0, 0.0, 0.0)
    if link_name.endswith("base_link"):
        boxes = []
        for lo, hi in zip(PALM_SLABS_M, PALM_SLABS_M[1:]):
            s = v[(v[:, 2] >= lo) & (v[:, 2] <= hi)]
            a, b = s.min(0), s.max(0)
            boxes.append(((a + b) / 2, identity, (b - a) / 2))
        return boxes
    a, b = v.min(0), v.max(0)
    best = ((a + b) / 2, identity, (b - a) / 2)
    mean = v.mean(0)
    _, _, vt = np.linalg.svd(v - mean, full_matrices=False)
    if np.linalg.det(vt) < 0:
        vt[2] *= -1.0
    local = (v - mean) @ vt.T
    lo, hi = local.min(0), local.max(0)
    if np.prod(hi - lo) < np.prod(b - a):
        rot = vt.T                                   # columns: box axes in the link frame
        quat = np.zeros(4)
        import mujoco
        mujoco.mju_mat2Quat(quat, rot.reshape(-1))
        best = (mean + rot @ ((lo + hi) / 2), tuple(quat), (hi - lo) / 2)
    return [best]


def _hand_tree(urdf_root):
    links = {l.get("name"): l for l in urdf_root.findall("link")}
    children = {}
    for j in urdf_root.findall("joint"):
        children.setdefault(j.find("parent").get("link"), []).append(j)
    return links, children


def hand_mesh_files(urdf_path=INSPIRE_URDF):
    """STL files of both hands (base link and everything below it)."""
    links, children = _hand_tree(ET.parse(urdf_path).getroot())
    files = []

    def walk(name):
        mesh = links[name].find("visual/geometry/mesh")
        if mesh is not None:
            files.append(mesh.get("filename").split("/")[-1])
        for j in children.get(name, []):
            walk(j.find("child").get("link"))

    for side in SIDES:
        walk(f"{side}_base_link")
    return files


def attach_inspire_hands(mjcf_root, urdf_path=INSPIRE_URDF):
    """Replace the rubber hands of the G1 MJCF (in place) with the two Inspire hands.

    Adds the hand meshes/materials, the hand bodies under <side>_wrist_yaw_link (with the URDF
    wrist-yaw inertial, which no longer includes the rubber hand), joint equalities for the
    coupled finger joints and position actuators for the 12 actuated joints.
    """
    urdf_root = ET.parse(urdf_path).getroot()
    links, children = _hand_tree(urdf_root)
    asset = mjcf_root.find("asset")
    for mesh in list(asset.findall("mesh")):
        if "rubber_hand" in mesh.get("name", ""):
            asset.remove(mesh)
    ET.SubElement(asset, "material", name="inspire_shell", rgba="0.79 0.82 0.93 1")
    ET.SubElement(asset, "material", name="inspire_pad", rgba="0.41 0.41 0.41 1")
    mesh_names = set()
    equality = mjcf_root.find("equality")
    if equality is None:
        equality = ET.SubElement(mjcf_root, "equality")
    actuator = mjcf_root.find("actuator")
    if actuator is None:
        actuator = ET.SubElement(mjcf_root, "actuator")

    def inertial(parent, link):
        node = link.find("inertial")
        i = node.find("inertia")
        ET.SubElement(parent, "inertial", pos=_fmt(_floats(node.find("origin").get("xyz"))),
                      mass=f"{float(node.find('mass').get('value')):.9g}",
                      fullinertia=_fmt(float(i.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")))

    def body(parent, link_name, joint=None):
        link = links[link_name]
        if joint is None:
            node = parent
        else:
            origin = joint.find("origin")
            node = ET.SubElement(parent, "body", name=link_name,
                                 pos=_fmt(_floats(origin.get("xyz"))),
                                 quat=_fmt(_rpy_to_quat(*_floats(origin.get("rpy")))))
        inertial(node, link)
        if joint is not None and joint.get("type") == "revolute":
            lim = joint.find("limit")
            ET.SubElement(node, "joint", name=joint.get("name"), axis=_fmt(_floats(joint.find("axis").get("xyz"))),
                          range=f"{float(lim.get('lower')):.6g} {float(lim.get('upper')):.6g}",
                          armature=f"{HAND_ARMATURE:g}", damping=f"{HAND_DAMPING:g}")
            mimic = joint.find("mimic")
            if mimic is not None:
                ET.SubElement(equality, "joint", name=f"{joint.get('name')}_coupling",
                              joint1=joint.get("name"), joint2=mimic.get("joint"),
                              polycoef=f"{float(mimic.get('offset', 0)):g} {float(mimic.get('multiplier', 1)):g} 0 0 0")
        mesh = link.find("visual/geometry/mesh")
        if mesh is not None:
            file = mesh.get("filename").split("/")[-1]
            name = file[:-4]
            if name not in mesh_names:
                mesh_names.add(name)
                ET.SubElement(asset, "mesh", name=name, file=file)
            ET.SubElement(node, "geom", {"class": "visual", "mesh": name,
                                         "material": "inspire_pad" if "force_sensor" in name else "inspire_shell"})
        if any(link_name.endswith(f"_{n}") for n in CONTACT_LINKS):
            for k, (centre, quat, half) in enumerate(contact_boxes(link_name)):
                attrs = {"name": f"{link_name}_contact_{k}", "type": "box", "pos": _fmt(centre),
                         "size": _fmt(half), "contype": "0", "conaffinity": str(GRASP_BIT),
                         "condim": "4", "friction": CONTACT_FRICTION, "solref": GRASP_SOLREF,
                         "solimp": GRASP_SOLIMP, "group": "3", "rgba": "0.95 0.55 0.2 0.5"}
                if quat != (1.0, 0.0, 0.0, 0.0):
                    attrs["quat"] = _fmt(quat)
                ET.SubElement(node, "geom", attrs)
        for j in children.get(link_name, []):
            body(node, j.find("child").get("link"), j)

    worldbody = mjcf_root.find("worldbody")
    for side in SIDES:
        wrist = next(b for b in worldbody.iter("body") if b.get("name") == f"{side}_wrist_yaw_link")
        for child in list(wrist):
            if child.tag == "inertial" or (child.tag == "geom" and "rubber_hand" in child.get("mesh", "")):
                wrist.remove(child)
            elif child.tag == "geom" and child.get("name") == f"{side}_hand_collision":
                child.set("size", HAND_COLLISION[side]["size"])
                child.set("fromto", HAND_COLLISION[side]["fromto"])
        tmp = ET.Element("tmp")
        inertial(tmp, links[f"{side}_wrist_yaw_link"])      # wrist-yaw link alone (no rubber hand)
        wrist.insert(0, tmp[0])
        base_joint = next(j for j in children[f"{side}_wrist_yaw_link"]
                          if j.find("child").get("link") == f"{side}_base_link")
        body(wrist, f"{side}_base_link", base_joint)
        for jname in actuated_joints(side):
            ET.SubElement(actuator, "position", name=jname, joint=jname, kp=f"{HAND_KP:g}",
                          kv=f"{HAND_KV:g}", forcerange=f"{-HAND_FORCE:g} {HAND_FORCE:g}")
    return mjcf_root


def apply_default_pose(model, data, set_qpos=True):
    """Command (and optionally place) both hands in HAND_DEFAULT_POSE; coupled joints follow."""
    import mujoco
    targets = default_targets()
    for jname, value in targets.items():
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, jname)
        if aid < 0:
            continue                                   # model without Inspire hands
        data.ctrl[aid] = value
        if set_qpos:
            data.qpos[model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)]] = value
    if set_qpos:
        for e in range(model.neq):
            if model.eq_type[e] != mujoco.mjtEq.mjEQ_JOINT:
                continue
            j1, j2 = model.eq_obj1id[e], model.eq_obj2id[e]
            c = model.eq_data[e]
            q2 = data.qpos[model.jnt_qposadr[j2]]
            data.qpos[model.jnt_qposadr[j1]] = c[0] + c[1] * q2 + c[2] * q2 ** 2
