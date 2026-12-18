"""Build the MuJoCo MJCF scene combining official Unitree G1 29-DOF and exact Blender V10 Office map."""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

try:
    from controllers.inspire_hand import DEFAULT_HANDS, HAND_OPTIONS, attach_inspire_hands
    from controllers.manipulation_objects import SURFACE_CONTYPE, add_objects
    from controllers.mesh_lod import apply_visual_lod, ensure_lod_files
except ModuleNotFoundError:                     # run as a script: python controllers/mujoco_scene.py
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from controllers.inspire_hand import DEFAULT_HANDS, HAND_OPTIONS, attach_inspire_hands
    from controllers.manipulation_objects import SURFACE_CONTYPE, add_objects
    from controllers.mesh_lod import apply_visual_lod, ensure_lod_files

ROOT = Path(__file__).resolve().parents[1]
G1_SOURCE_XML = ROOT / "checkpoints/unitree_g1_mjlab_velocity_v0/g1_source.xml"
DEPLOY_JSON = ROOT / "checkpoints/unitree_g1_mjlab_velocity_v0/deploy.json"
LOCO_CFG = ROOT / "configs/locomotion_mjlab.yaml"
FACTORY_CFG = ROOT / "configs/factory_v2.json"
BLOCKER_CFG = ROOT / "configs/blocker_humans.json"
OUT_DIR = ROOT / "assets/robot/mujoco_g1"
SCENE_XML = OUT_DIR / "office_g1.xml"                       # Inspire hands (real robot)
SCENE_XML_RUBBER = OUT_DIR / "office_g1_rubber_hands.xml"   # original rubber hands


def _armature_and_effort(joint_name: str):
    """Exact reflected inertia (armature) and effort limit from unitree_rl_mjlab g1_constants.py."""
    def reflected(inertias, gears):
        return sum(j * (g ** 2) for j, g in zip(inertias, gears))

    arm_5020 = reflected((0.139e-4, 0.017e-4, 0.169e-4), (1.0, 1.0 + 46 / 18, 1.0 + 56 / 16))
    arm_7520_14 = reflected((0.489e-4, 0.098e-4, 0.533e-4), (1.0, 4.5, 1.0 + 48 / 22))
    arm_7520_22 = reflected((0.489e-4, 0.109e-4, 0.738e-4), (1.0, 4.5, 5.0))
    arm_4010 = reflected((0.068e-4, 0.0, 0.0), (1.0, 5.0, 5.0))

    if any(k in joint_name for k in ("hip_roll", "knee")):
        return arm_7520_22, 139.0
    if any(k in joint_name for k in ("hip_pitch", "hip_yaw", "waist_yaw")):
        return arm_7520_14, 88.0
    if any(k in joint_name for k in ("ankle_pitch", "ankle_roll", "waist_pitch", "waist_roll")):
        return arm_5020 * 2.0, 50.0
    if any(k in joint_name for k in ("wrist_pitch", "wrist_yaw")):
        return arm_4010, 5.0
    return arm_5020, 25.0


def _euler_to_quat_wxyz(rx: float, ry: float, rz: float):
    cx, sx = math.cos(rx / 2.0), math.sin(rx / 2.0)
    cy, sy = math.cos(ry / 2.0), math.sin(ry / 2.0)
    cz, sz = math.cos(rz / 2.0), math.sin(rz / 2.0)
    w = cx * cy * cz + sx * sy * sz
    x = sx * cy * cz - cx * sy * sz
    y = cx * sy * cz + sx * cy * sz
    z = cx * cy * sz - sx * sy * cz
    return w, x, y, z


class _OfficeV10Builder:
    """1-to-1 port of scripts/build_v10.py geometry & Blender materials into MuJoCo geoms."""
    def __init__(self, worldbody):
        self.worldbody = worldbody
        self.count = 0
        # Exact Blender V10 materials (RGB -> RGBA)
        self.white = (0.86, 0.87, 0.84, 1.0)
        self.black = (0.12, 0.14, 0.15, 1.0)
        self.wood = (0.48, 0.30, 0.17, 1.0)
        self.cream = (0.82, 0.78, 0.67, 1.0)
        self.teal = (0.20, 0.45, 0.45, 1.0)
        self.steel = (0.58, 0.62, 0.65, 1.0)
        self.dark = (0.22, 0.24, 0.25, 1.0)
        self.carpet = (0.56, 0.58, 0.54, 1.0)
        self.glass = (0.42, 0.66, 0.74, 0.38)

    def _emit_geom(self, gtype, loc, size, rgba, rot=(0.0, 0.0, 0.0), prefix="v10", contype=0):
        self.count += 1
        attrs = {
            "name": f"{prefix}_{self.count}",
            "type": gtype,
            "pos": f"{loc[0]:.4f} {loc[1]:.4f} {loc[2]:.4f}",
            "size": " ".join(f"{max(1e-4, float(v)):.4f}" for v in size),
            "rgba": f"{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} {rgba[3]:.3f}",
            "contype": str(contype),
            "conaffinity": "0",
            "group": "1",
        }
        if any(abs(a) > 1e-6 for a in rot):
            qw, qx, qy, qz = _euler_to_quat_wxyz(*rot)
            attrs["quat"] = f"{qw:.5f} {qx:.5f} {qy:.5f} {qz:.5f}"
        ET.SubElement(self.worldbody, "geom", **attrs)

    def box(self, name, loc, dim, rgba, rot=(0.0, 0.0, 0.0), contype=0):
        # Blender box dimensions are full extents; MuJoCo box sizes are half extents.
        self._emit_geom("box", loc, (dim[0] / 2.0, dim[1] / 2.0, dim[2] / 2.0), rgba, rot=rot, prefix=name,
                        contype=contype)

    def cyl(self, name, loc, rad, depth, rgba, rot=(0.0, 0.0, 0.0)):
        # MuJoCo cylinder size is (radius, half_height).
        self._emit_geom("cylinder", loc, (rad, depth / 2.0), rgba, rot=rot, prefix=name)

    def wall(self, a, b, height=2.9):
        x, y = a
        xx, yy = b
        self.box("wall", ((x + xx) / 2.0, (y + yy) / 2.0, height / 2.0), (abs(xx - x) or 0.14, abs(yy - y) or 0.14, height), self.white)

    def glasswall(self, x, y1, y2):
        lo, hi = min(y1, y2), max(y1, y2)
        for y in [lo + i * 1.5 for i in range(int((hi - lo) / 1.5) + 1)]:
            self.box("mullion", (x, y, 1.45), (0.07, 0.06, 2.9), self.black)
        self.box("glass", (x, (lo + hi) / 2.0, 1.45), (0.025, hi - lo, 2.82), self.glass)
        for z in (0.05, 2.85):
            self.box("rail", (x, (lo + hi) / 2.0, z), (0.08, hi - lo, 0.07), self.black)

    def desk_unit(self, x, y, desk_dim=(2.0, 1.0, 0.07), desk_rgba=None, yaw=0.0, top_contype=0):
        """Desk + monitor + chair. yaw=0: monitor on the +y side, the seated person faces +y.
        top_contype != 0: objects can stand on the desk top (controllers/manipulation_objects.py)."""
        desk_rgba = desk_rgba or self.white
        parts = [
            ("box", (0.0, 0.0, 0.74), desk_dim, desk_rgba),
            ("box", (-0.85, 0.0, 0.36), (0.05, 0.8, 0.72), self.steel),
            ("box", (0.85, 0.0, 0.36), (0.05, 0.8, 0.72), self.steel),
            ("box", (0.0, 0.25, 1.08), (0.65, 0.06, 0.40), self.black),
            ("box", (0.0, 0.25, 0.87), (0.06, 0.06, 0.22), self.black),
            ("box", (0.0, -0.85, 0.46), (0.50, 0.50, 0.10), self.black),
            ("box", (0.0, -1.08, 0.78), (0.50, 0.08, 0.58), self.black),
            ("cyl", (0.0, -0.85, 0.23), (0.06, 0.44), self.steel),
        ]
        rot = (0.0, 0.0, yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        for i, (kind, (dx, dy, z), sz, rgba) in enumerate(parts):
            px, py = x + dx * c - dy * s, y + dx * s + dy * c
            if kind == "box":
                self.box("desk", (px, py, z), sz, rgba, rot=rot, contype=top_contype if i == 0 else 0)
            else:
                self.cyl("chair", (px, py, z), sz[0], sz[1], rgba)

    def lounge_chair(self, x, y, angle):
        def part(dx, dy, z, sz, rgba):
            xx = x + dx * math.cos(angle) - dy * math.sin(angle)
            yy = y + dx * math.sin(angle) + dy * math.cos(angle)
            self.box("lounge", (xx, yy, z), sz, rgba, rot=(0.0, 0.0, angle))

        part(0.0, 0.0, 0.45, (0.60, 0.57, 0.13), self.cream)
        part(0.0, -0.25, 0.76, (0.60, 0.11, 0.57), self.cream)
        for dx in (-0.27, 0.27):
            part(dx, 0.0, 0.66, (0.07, 0.55, 0.13), self.cream)
            for dy in (-0.21, 0.21):
                part(dx, dy, 0.22, (0.035, 0.035, 0.44), self.black)

    def suite(self, number, x, y, sign, orientation):
        for dx in (-0.60, 0.60):
            for dy in (-0.36, 0.36):
                self.box(f"p{number}_tbl", (x + dx, y + dy, 0.75), (1.198, 0.718, 0.065), self.wood)
                for lx in (-0.48, 0.48):
                    self.box(f"p{number}_leg", (x + dx + lx, y + dy, 0.36), (0.055, 0.53, 0.72), self.black)
        for dx in (-0.84, 0.0, 0.84):
            for side in (-1, 1):
                yy = y + side * 1.02
                self.box(f"p{number}_seat", (x + dx, yy, 0.45), (0.48, 0.45, 0.09), self.cream)
                self.box(f"p{number}_back", (x + dx, yy + side * 0.20, 0.69), (0.48, 0.065, 0.47), self.teal)
                self.cyl(f"p{number}_base", (x + dx, yy, 0.23), 0.075, 0.42, self.black)
        sx, sy = sign
        self.box(f"p{number}_plaque", (sx, sy, 1.62), (0.67, 0.035, 0.34), self.teal, rot=(0.0, 0.0, orientation))

    def build(self):
        # Exact coordinate transform from scripts/build_v10.py
        def X(u):
            return (u - 558) * 0.04

        def Y(v):
            return (858 - v) * 0.04

        def W(a, b, c, d):
            self.wall((X(a), Y(b)), (X(c), Y(d)))

        def floor_patch(name, a, b, c, d, rgba, z=0.002, h=0.004):
            self.box(name, ((X(a) + X(c)) / 2.0, (Y(b) + Y(d)) / 2.0, z), ((c - a) * 0.04, (d - b) * 0.04, h), rgba)

        # Floors & finishes
        floor_patch("circ_west", 275, 239, 558, 858, self.carpet, z=0.001, h=0.002)
        floor_patch("circ_east", 558, 97, 1073, 858, self.carpet, z=0.001, h=0.002)
        floor_patch("meeting5_flr", 275, 97, 558, 239, self.dark, z=0.002, h=0.004)
        for name, a, b, c, d, col in (
            ("work_flr", 275, 239, 803, 701, self.dark),
            ("cafe_flr", 943, 326, 1073, 485, self.wood),
            ("debug_flr", 275, 701, 803, 858, self.dark),
        ):
            floor_patch(name, a, b, c, d, col, z=0.003, h=0.004)

        # Main walls & partitions
        for a, b, c, d in (
            (558, 97, 1073, 97), (275, 858, 1073, 858), (558, 97, 558, 194), (558, 222, 558, 239),
            (275, 239, 275, 858), (1073, 97, 1073, 858), (275, 701, 466, 701), (494, 701, 803, 701),
            (943, 224, 1073, 224), (943, 326, 1073, 326), (943, 485, 1073, 485), (943, 615, 951, 615),
            (978, 615, 1073, 615), (1009, 677, 1073, 677), (1009, 677, 1009, 858),
            (275, 97, 558, 97), (275, 97, 275, 239),
            (558, 239, 558, 392), (275, 392, 803, 392), (558, 239, 803, 239),
            (531, 701, 531, 858), (1034, 615, 1034, 632), (1034, 673, 1034, 677),
        ):
            W(a, b, c, d)
        for x, a, b in ((943, 224, 248), (943, 276, 326), (943, 485, 615), (803, 701, 755), (803, 785, 858)):
            W(x, a, x, b)

        # WC doors
        self.box("upper_wc_door", (X(943) + 0.53, Y(276), 1.05), (1.02, 0.045, 2.1), self.white)
        self.box("lower_wc_door", (X(952), Y(615) + 0.52, 1.05), (0.045, 1.02, 2.1), self.white)

        # Glass walls along Work area
        for a, b in ((239, 300), (328, 429), (460, 573), (604, 701)):
            self.glasswall(X(803), Y(b), Y(a))

        # Debug room workstations (south of the Work area)
        for x in (2.2, 6.7):
            self.desk_unit(x, 2.7)
        # Work area: 4 pods of 4 desks pushed together; the two rows face each other
        # (monitors back to back on the middle seam, chairs on the outside).
        for cx in (-3.075, 4.45):
            for cy in (9.95, 16.3):
                for side in (-1.0, 1.0):
                    self.desk_unit(cx + side * 1.0, cy - 0.5)                # south row faces north
                    self.desk_unit(cx + side * 1.0, cy + 0.5, yaw=math.pi)   # north row faces south
        # Executive desks along the west wall: 3, evenly spaced between the south and north walls
        lo, hi = Y(701), Y(392)
        for k in range(3):
            self.desk_unit(-9.45, lo + (hi - lo) * (2 * k + 1) / 6.0,
                           desk_dim=(2.48, 1.10, 0.07), desk_rgba=self.wood, yaw=-math.pi / 2.0,
                           top_contype=SURFACE_CONTYPE)                # the water bottle stands here

        # Cafe lounge tables, chairs, coffee bar & panoramic window
        for x, y in ((16.9, 16.7), (19.0, 19.4)):
            self.cyl("cafe_tbl", (x, y, 0.74), 0.50, 0.06, self.white)
            self.cyl("cafe_ped", (x, y, 0.37), 0.09, 0.74, self.black)
            for k in (-1, 1):
                self.lounge_chair(x + k * 0.86, y, k * math.pi / 2.0)
        self.box("coffee_bar", (18.65, 20.8, 0.52), (3.0, 0.68, 1.04), self.teal)
        self.box("counter_top", (18.65, 20.8, 1.07), (3.1, 0.72, 0.06), self.white)
        for z in (0.1, 1.4, 2.7):
            self.box("win_rail", (20.49, 18.1, z), (0.07, 6.15, 0.06), self.black)
        self.box("win_glass", (20.48, 18.1, 1.5), (0.035, 6.15, 2.6), self.glass)
        for y in (15.1, 17.0, 19.0, 21.1):
            self.box("win_mull", (20.43, y, 1.45), (0.06, 0.05, 2.8), self.black)

        # Elevator doors (Thang May)
        for y in (7.83, 8.64):
            self.box("lift_door", (X(1034), y, 1.1), (0.12, 0.80, 2.2), self.steel)

        # North meeting rooms P.4, P.3, P.2, P.1
        for i in range(4):
            left = 558 + i * 129
            right = min(left + 129, 1073)
            if i:
                W(left, 97, left, 182)
            W(left, 182, left + 12, 182)
            W(left + 40, 182, right, 182)
            self.suite(4 - i, X(left + 68), Y(139), (X(left + 52), Y(182) - 0.09), 0.0)

        # Meeting room P.5 (large U-shape + lectern, rotated 180 deg around (cx, cy))
        cx, cy = X(417), Y(240)
        self.box("p5_plaque", (X(558) + 0.09, Y(232), 1.62), (0.67, 0.035, 0.34), self.teal, rot=(0.0, 0.0, math.pi / 2.0))
        layout = [(cx + (i - 1.5) * 1.2, cy - 2.5, 0.0) for i in range(4)]
        for sign in (-1, 1):
            for i in range(3):
                layout.append((cx + sign * 2.04, cy - 1.54 + i * 1.2, sign * math.pi / 2.0))
        for tx, ty, angle in layout:
            rx, ry, ra = 2 * cx - tx, 2 * cy - ty, angle + math.pi
            self.box("p5_tbl", (rx, ry, 0.75), (1.198, 0.718, 0.065), self.wood, rot=(0.0, 0.0, ra))
            for side in (-1, 1):
                lx, ly = tx + side * 0.48 * math.cos(angle), ty + side * 0.48 * math.sin(angle)
                self.box("p5_leg", (2 * cx - lx, 2 * cy - ly, 0.36), (0.055, 0.53, 0.72), self.black, rot=(0.0, 0.0, ra))
            sx, sy = tx + 0.75 * math.sin(angle), ty - 0.75 * math.cos(angle)
            bx, by = sx + 0.2 * math.sin(angle), sy - 0.2 * math.cos(angle)
            self.box("p5_seat", (2 * cx - sx, 2 * cy - sy, 0.45), (0.48, 0.45, 0.09), self.cream, rot=(0.0, 0.0, ra))
            self.box("p5_back", (2 * cx - bx, 2 * cy - by, 0.69), (0.48, 0.065, 0.47), self.teal, rot=(0.0, 0.0, ra))
            self.cyl("p5_base", (2 * cx - sx, 2 * cy - sy, 0.23), 0.08, 0.42, self.black)
        self.box("lectern_base", (cx, cy - 2.6, 0.05), (0.88, 0.65, 0.10), self.black, rot=(0.0, 0.0, math.pi))
        self.box("lectern_body", (cx, cy - 2.6, 0.55), (0.68, 0.43, 1.00), self.wood, rot=(0.0, 0.0, math.pi))
        self.box("lectern_top", (cx, cy - 2.6, 1.09), (0.94, 0.63, 0.07), self.wood, rot=(-0.13, 0.0, math.pi))


def _add_blocker_human(worldbody, idx: int, uniform: dict):
    """Create a reusable mocap human figure (parked underground until spawned)."""
    body = ET.SubElement(worldbody, "body", name=f"blocker_human_{idx}", mocap="true", pos="0 0 -10")
    shirt = uniform.get("shirt", [0.60, 0.74, 0.88])
    pants = uniform.get("pants", [0.16, 0.17, 0.20])
    skin = uniform.get("skin", [0.89, 0.72, 0.60])
    hair = uniform.get("hair", [0.06, 0.05, 0.05])
    badge = uniform.get("badge", [0.84, 0.19, 0.15])

    for side, y in (("l", 0.09), ("r", -0.09)):
        ET.SubElement(
            body, "geom", name=f"bh_{idx}_leg_{side}", type="capsule",
            fromto=f"0 {y:.2f} 0.06 0 {y:.2f} 0.82", size="0.065",
            rgba=f"{pants[0]:.2f} {pants[1]:.2f} {pants[2]:.2f} 1",
            contype="0", conaffinity="0", group="1",
        )
    ET.SubElement(
        body, "geom", name=f"bh_{idx}_torso", type="box",
        pos="0 0 1.12", size="0.11 0.18 0.26",
        rgba=f"{shirt[0]:.2f} {shirt[1]:.2f} {shirt[2]:.2f} 1",
        contype="0", conaffinity="0", group="1",
    )
    ET.SubElement(
        body, "geom", name=f"bh_{idx}_badge", type="box",
        pos="0.115 0.08 1.22", size="0.008 0.04 0.025",
        rgba=f"{badge[0]:.2f} {badge[1]:.2f} {badge[2]:.2f} 1",
        contype="0", conaffinity="0", group="1",
    )
    for side, y in (("l", 0.22), ("r", -0.22)):
        ET.SubElement(
            body, "geom", name=f"bh_{idx}_arm_{side}", type="capsule",
            fromto=f"0 {y:.2f} 1.30 0 {y:.2f} 0.86", size="0.045",
            rgba=f"{skin[0]:.2f} {skin[1]:.2f} {skin[2]:.2f} 1",
            contype="0", conaffinity="0", group="1",
        )
    ET.SubElement(
        body, "geom", name=f"bh_{idx}_head", type="sphere",
        pos="0 0 1.54", size="0.11",
        rgba=f"{skin[0]:.2f} {skin[1]:.2f} {skin[2]:.2f} 1",
        contype="0", conaffinity="0", group="1",
    )
    ET.SubElement(
        body, "geom", name=f"bh_{idx}_hair", type="sphere",
        pos="-0.01 0 1.58", size="0.105",
        rgba=f"{hair[0]:.2f} {hair[1]:.2f} {hair[2]:.2f} 1",
        contype="0", conaffinity="0", group="1",
    )


def _add_blocker_box(worldbody, idx: int):
    """Movable cardboard box (mocap, parked underground until spawned). Geom
    names start with 'ob_' so the simulated camera labels them 'box'."""
    body = ET.SubElement(worldbody, "body", name=f"blocker_box_{idx}", mocap="true", pos="0 0 -10")
    ET.SubElement(body, "geom", name=f"ob_{idx}_box", type="box", pos="0 0 0.25", size="0.30 0.24 0.25",
                  rgba="0.74 0.55 0.32 1", contype="0", conaffinity="0", group="1")
    ET.SubElement(body, "geom", name=f"ob_{idx}_tape", type="box", pos="0 0 0.502", size="0.31 0.04 0.003",
                  rgba="0.85 0.80 0.62 1", contype="0", conaffinity="0", group="1")


def scene_xml(hands: str = DEFAULT_HANDS) -> Path:
    """Scene file for the chosen hands ("inspire" or "rubber")."""
    if hands not in HAND_OPTIONS:
        raise ValueError(f"Unknown hands {hands!r}")
    return SCENE_XML if hands == "inspire" else SCENE_XML_RUBBER


def build_office_scene(output_path: Path | None = None, hands: str = DEFAULT_HANDS) -> Path:
    output_path = scene_xml(hands) if output_path is None else output_path
    deploy = json.loads(DEPLOY_JSON.read_text(encoding="utf-8"))
    loco_cfg = json.loads(LOCO_CFG.read_text(encoding="utf-8"))
    factory_cfg = json.loads(FACTORY_CFG.read_text(encoding="utf-8"))
    blocker_cfg = json.loads(BLOCKER_CFG.read_text(encoding="utf-8"))

    joint_names = list(loco_cfg["policy_joint_names"])
    kp_map = dict(zip(joint_names, deploy["stiffness"]))
    kd_map = dict(zip(joint_names, deploy["damping"]))

    tree = ET.parse(G1_SOURCE_XML)
    root = tree.getroot()
    root.set("model", "g1_office_v10_mujoco")

    option = root.find("option")
    if option is None:
        option = ET.Element("option")
        root.insert(0, option)
    option.set("timestep", str(factory_cfg.get("physics_dt", 0.005)))
    option.set("integrator", "implicitfast")
    option.set("iterations", "10")
    option.set("ls_iterations", "20")

    visual = root.find("visual")
    if visual is None:
        visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "headlight", diffuse="0.72 0.72 0.72", ambient="0.48 0.48 0.48", specular="0.12 0.12 0.12")
    ET.SubElement(visual, "global", offwidth="960", offheight="640")

    asset = root.find("asset")
    ET.SubElement(
        asset, "texture", name="skybox", type="skybox", builtin="gradient",
        rgb1="0.78 0.86 0.94", rgb2="0.93 0.95 0.98", width="256", height="256",
    )

    if hands == "inspire":
        # G1 Edu Ultimate C-U6: two Inspire RH56DFTP hands instead of the rubber hands (41 DoF).
        attach_inspire_hands(root)

    # Display meshes: draw the simplified copies (controllers/mesh_lod.py); physics and sensors unchanged.
    apply_visual_lod(root, output_path.parent / root.find("compiler").get("meshdir", ""))

    for joint in root.iter("joint"):
        jname = joint.get("name", "")
        if jname in kp_map:
            arm, _ = _armature_and_effort(jname)
            joint.set("armature", f"{arm:.6f}")

    # Exact unitree_rl_mjlab CollisionCfg
    for geom in root.iter("geom"):
        gname = geom.get("name", "")
        if not gname.endswith("_collision"):
            continue
        geom.set("contype", "0")
        geom.set("conaffinity", "1")
        if "_foot" in gname:
            geom.set("condim", "3")
            geom.set("priority", "1")
            geom.set("friction", "0.6 0.005 0.0001")
        else:
            geom.set("condim", "1")

    spawn_xy = factory_cfg["robot_spawn"]["position_from_marker_m"]
    heading_rad = math.radians(factory_cfg["robot_spawn"]["heading_deg"])
    qw, qz = math.cos(heading_rad / 2.0), math.sin(heading_rad / 2.0)

    worldbody = root.find("worldbody")
    pelvis = worldbody.find("body[@name='pelvis']")
    pelvis.set("pos", f"{spawn_xy[0]:.3f} {spawn_xy[1]:.3f} 0.800")
    pelvis.set("quat", f"{qw:.6f} 0 0 {qz:.6f}")

    for body in pelvis.iter("body"):
        if body.get("name") == "torso_link":
            ET.SubElement(
                body, "camera", name="head_camera",
                pos="0.10 0.0 0.52",
                xyaxes="0 -1 0 0.1736 0 0.9848",
                fovy="50",
            )
            break

    # Ground collision plane
    ET.SubElement(
        worldbody, "geom", name="office_floor", type="plane",
        pos="5 15 0", size="35 35 0.1", rgba="0.72 0.74 0.72 1",
        friction="1.0 0.005 0.0001", condim="6",
    )
    ET.SubElement(worldbody, "light", pos="6 16 14", dir="0 0 -1", diffuse="0.7 0.7 0.7", castshadow="false")
    ET.SubElement(worldbody, "light", pos="17 12 10", dir="0 0 -1", diffuse="0.5 0.5 0.5", castshadow="false")

    # Build the 1-to-1 Blender V10 office architecture & furniture
    _OfficeV10Builder(worldbody).build()

    # Waypoint blue dots hidden (doorways are auto-discovered from SemanticZoneMap + FreeSpace)

    for i in range(int(blocker_cfg.get("max_people", 3))):
        _add_blocker_human(worldbody, i, blocker_cfg.get("uniform", {}))
    for i in range(int(blocker_cfg.get("max_boxes", 3))):
        _add_blocker_box(worldbody, i)
    # Objects to pick up (the water bottle) are not part of the file: load_scene_model adds them
    # only when manipulation is enabled (configs/manipulation.json).

    actuator = root.find("actuator")
    if actuator is None:
        actuator = ET.SubElement(root, "actuator")
    for jname in joint_names:
        _, effort = _armature_and_effort(jname)
        kp = kp_map[jname]
        kd = kd_map[jname]
        ET.SubElement(
            actuator, "position", name=jname, joint=jname,
            kp=f"{kp:.3f}", kv=f"{kd:.3f}", forcerange=f"{-effort:.2f} {effort:.2f}",
        )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(output_path, encoding="utf-8", xml_declaration=False)
    return output_path


def load_scene_model(scene_path, objects=()):
    """MjModel of a generated scene; rebuilds missing simplified display meshes first
    (they are git-ignored, so a fresh checkout has none).

    `objects` (configs/manipulation.json entries, e.g. the water bottle) are added as free bodies
    after everything else. Without them the model is exactly the scene file: even an object
    resting untouched on a desk changes the solver's rounding, and some walking runs (the RL bow
    at Phong_Hop_2) are sensitive to that, so objects are only loaded when manipulation is on."""
    import mujoco
    ensure_lod_files(scene_path)
    if not objects:
        return mujoco.MjModel.from_xml_path(str(scene_path))
    root = ET.parse(scene_path).getroot()
    compiler = root.find("compiler")
    meshdir = (Path(scene_path).resolve().parent / compiler.get("meshdir", "")).resolve()
    compiler.set("meshdir", meshdir.as_posix())         # from a string: no file to resolve it from
    add_objects(root.find("worldbody"), objects)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


if __name__ == "__main__":
    for kind in HAND_OPTIONS:
        p = build_office_scene(hands=kind)
        print(f"Built exact Blender V10 MuJoCo scene ({kind} hands): {p}")
