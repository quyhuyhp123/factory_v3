"""Phase 1 of pick-carry-place: the water bottle in the office scene (configs/manipulation.json).

The bottle rests on anh Phong's desk, touches only the desk tops, the floor and the Inspire hand
contact boxes (collision bit 2), and is seen by the head camera as an object to pick up, never as
a navigation obstacle.
"""
import json
import math
import tempfile
import threading
import types
import unittest
from pathlib import Path
from unittest import mock

import mujoco
import numpy as np

from controllers.inspire_hand import GRASP_BIT, SIDES
from controllers.manipulation_objects import (MANIPULATION_CFG, OBJECT_CONAFFINITY, OBJECT_CONTYPE, PLACE_EDGE_M,
                                              PLACE_END_M, body_name, enabled_objects, load_config, save_enabled)
from controllers.mujoco_scene import ROOT, SCENE_XML, SCENE_XML_RUBBER, load_scene_model
from perception.sim_sensors import SimRgbdCamera

CFG = load_config()
BOTTLE = next(o for o in CFG["objects"] if o["kind"] == "bottle")
NAME = body_name(BOTTLE)
EXEC_DESK_TOPS = 3


def geoms_of(m, body):
    return [g for g in range(m.ngeom) if m.geom_bodyid[g] == body]


class ManipulationConfigTest(unittest.TestCase):
    def test_off_by_default_and_bottle_only(self):
        self.assertFalse(CFG["enabled"])                      # old behaviour unless switched on
        self.assertEqual(enabled_objects(), [])
        self.assertEqual(enabled_objects(dict(CFG, enabled=True)), CFG["objects"])
        self.assertEqual({o["kind"] for o in CFG["objects"]}, {"bottle"})
        self.assertEqual(BOTTLE["location_id"], "Ban_Anh_Phong")
        locations = {l["location_id"] for l in json.loads((ROOT / "configs/semantic_locations.json").read_text(encoding="utf-8"))}
        self.assertIn(BOTTLE["location_id"], locations)


class SceneWithoutManipulationTest(unittest.TestCase):
    def test_scene_files_have_no_objects(self):
        # Flag off: the model is the scene file, no free body besides the robot (bit-identical walking).
        for scene in (SCENE_XML, SCENE_XML_RUBBER):
            self.assertNotIn("bottle_", scene.read_text(encoding="utf-8"))
            m = load_scene_model(scene)
            self.assertEqual(sum(m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE for j in range(m.njnt)), 1)


class BottleSceneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_scene_model(SCENE_XML, CFG["objects"])

    def test_bottle_is_a_free_body_after_the_robot(self):
        m = self.model
        b = m.body(NAME).id
        j = m.body_jntadr[b]
        self.assertEqual(m.jnt_type[j], mujoco.mjtJoint.mjJNT_FREE)
        self.assertEqual(m.jnt_qposadr[m.body_jntadr[m.body("pelvis").id]], 0)   # robot free joint stays first
        self.assertGreater(m.jnt_qposadr[j], 7)
        self.assertAlmostEqual(m.body_subtreemass[b], BOTTLE["mass_kg"], places=6)

    def test_bottle_rests_on_phong_desk(self):
        m = self.model
        d = mujoco.MjData(m)
        b = m.body(NAME).id
        mujoco.mj_forward(m, d)
        p0 = d.xpos[b].copy()
        for _ in range(int(2.0 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        p = d.xpos[b]
        tilt = math.degrees(math.acos(min(1.0, d.xmat[b].reshape(3, 3)[2, 2])))
        self.assertLess(np.linalg.norm(p - p0), 1e-3)
        self.assertLess(tilt, 0.5)
        self.assertAlmostEqual(p[2], BOTTLE["surface_z_m"], delta=2e-3)
        # Standing on the desk top (contype bit 2), well inside its front edge (x = -8.9).
        desk = [g for g in range(m.ngeom) if m.geom_contype[g] & GRASP_BIT and m.geom_bodyid[g] == 0]
        self.assertEqual(len(desk), EXEC_DESK_TOPS)
        touching = {m.geom(c.geom1).name if m.geom_bodyid[c.geom2] == b else m.geom(c.geom2).name
                    for c in d.contact[:d.ncon] if b in (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2])}
        self.assertEqual(touching, {"desk_221"})
        self.assertLess(p[0], -8.9 - 0.05)

    def test_collision_bits_keep_the_robot_unchanged(self):
        m = self.model
        pelvis = m.body("pelvis").id
        boxes = 0
        for g in range(m.ngeom):
            name = m.geom(g).name
            robot = m.body_rootid[m.geom_bodyid[g]] == pelvis
            if name.endswith("_collision"):                              # unitree_rl_mjlab CollisionCfg
                self.assertEqual((m.geom_contype[g], m.geom_conaffinity[g]), (0, 1), name)
            elif "_contact_" in name:                                     # Inspire grasp boxes
                boxes += 1
                self.assertTrue(robot, name)
                self.assertEqual((m.geom_contype[g], m.geom_conaffinity[g], m.geom_group[g]), (0, GRASP_BIT, 3), name)
            elif robot:
                self.assertEqual((m.geom_contype[g], m.geom_conaffinity[g]), (0, 0), name)
            if m.geom_contype[g] & GRASP_BIT or m.geom_conaffinity[g] & GRASP_BIT:
                self.assertTrue(name.startswith("bottle_") or "_contact_" in name or name.startswith("desk_"), name)
        self.assertEqual(boxes, 2 * 14)                                   # 3 palm slabs + 11 finger segments

    def test_bottle_never_touches_robot_links_or_furniture(self):
        m = self.model
        b = m.body(NAME).id
        solid = [g for g in geoms_of(m, b) if m.geom_contype[g]]
        self.assertEqual(len(solid), 4)                                   # body, shoulder, neck, cap
        for g in solid:
            self.assertEqual((m.geom_contype[g], m.geom_conaffinity[g]), (OBJECT_CONTYPE, OBJECT_CONAFFINITY))
            self.assertEqual(m.geom_group[g], 1)                          # visible to the head camera
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == b:
                continue
            name = m.geom(g).name
            touches = (m.geom_contype[g] & OBJECT_CONAFFINITY) or (OBJECT_CONTYPE & m.geom_conaffinity[g])
            if name.endswith("_collision") or (m.geom_bodyid[g] == 0 and not name.startswith("desk_") and name != "office_floor"):
                self.assertFalse(touches, name)

    def test_hand_boxes_touch_the_bottle(self):
        m = self.model
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        b = m.body(NAME).id
        palm = m.geom("right_base_link_contact_2").id
        adr = m.jnt_qposadr[m.body_jntadr[b]]
        d.qpos[adr:adr + 3] = d.geom_xpos[palm] - [0, 0, 0.1]          # bottle through the right palm
        mujoco.mj_forward(m, d)
        pairs = [(m.geom(c.geom1).name, m.geom(c.geom2).name) for c in d.contact[:d.ncon]
                 if b in (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2])]
        others = {a if not a.startswith("bottle_") else c for a, c in pairs}
        self.assertTrue(any(n.startswith("right_") and "_contact_" in n for n in others), others)
        self.assertFalse(any(n.endswith("_collision") for n in others), others)

    def test_rubber_scene_has_the_bottle_but_no_grasp_boxes(self):
        m = load_scene_model(SCENE_XML_RUBBER, CFG["objects"])
        self.assertGreaterEqual(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, NAME), 0)
        self.assertFalse(any("_contact_" in m.geom(g).name for g in range(m.ngeom)))


class BottleCameraTest(unittest.TestCase):
    """The head camera reports the bottle for grasping (detect_objects) and never as an obstacle."""

    def test_seen_from_the_desk_approach(self):
        m = load_scene_model(SCENE_XML, CFG["objects"])
        d = mujoco.MjData(m)
        cfg = json.loads((ROOT / "configs/perception.json").read_text(encoding="utf-8"))["camera"]
        cam = SimRgbdCamera(m, d, cfg)
        try:
            x, y = BOTTLE["position_m"]
            top = BOTTLE["surface_z_m"] + BOTTLE["height_m"]
            for back in (0.8, 1.3):                                       # metres from the desk edge
                d.qpos[0:7] = [-8.9 + back, y - 0.13, 0.79, 0.0, 0.0, 0.0, 1.0]   # facing the desk (-x)
                mujoco.mj_forward(m, d)
                _, depth, seg, pose = cam.capture(rgb=False)
                self.assertEqual(cam.detect(None, depth, seg, pose), [])
                objs = cam.detect_objects(depth, seg, pose)
                self.assertEqual([o["name"] for o in objs], [NAME])
                o = objs[0]
                self.assertEqual(o["label"], "bottle")
                self.assertLess(math.dist(o["surface_xyz"][:2], (x, y)), BOTTLE["radius_m"] + 0.01)
                self.assertAlmostEqual(o["top_z"], top, delta=0.01)
        finally:
            cam.close()


class BottleResetTest(unittest.TestCase):
    def test_robot_reset_puts_the_bottle_back(self):
        from unittest import mock
        import controllers.mujoco_runtime as runtime_module
        with mock.patch.object(runtime_module, "enabled_objects", lambda: list(CFG["objects"])):
            rt = runtime_module.MujocoRuntime(agent_bridge=False, hands="inspire")
        try:
            m, d = rt.model, rt.data
            adr = m.jnt_qposadr[m.body_jntadr[m.body(NAME).id]]
            d.qpos[adr:adr + 3] = [0.0, 0.0, 0.1]
            rt.reset_robot()
            np.testing.assert_allclose(d.qpos[adr:adr + 2], BOTTLE["position_m"], atol=1e-3)
            self.assertIsNone(rt.fault)
        finally:
            rt.close()


class SaveEnabledTest(unittest.TestCase):
    def test_switch_changes_only_that_word(self):
        raw = MANIPULATION_CFG.read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "manipulation.json"
            path.write_bytes(raw)
            save_enabled(not CFG["enabled"], path)
            self.assertEqual(load_config(path), dict(CFG, enabled=not CFG["enabled"]))
            self.assertEqual(path.read_bytes().count(b"\n"), raw.count(b"\n"))
            self.assertEqual(path.read_bytes().count(b"\r"), raw.count(b"\r"))     # line endings kept
            save_enabled(CFG["enabled"], path)
            self.assertEqual(path.read_bytes(), raw)
            path.write_text('{"objects": []}', encoding="utf-8")                   # no "enabled" key yet
            save_enabled(True, path)
            self.assertEqual(load_config(path), {"objects": [], "enabled": True})


class BottlePlacementTest(unittest.TestCase):
    """Putting the bottle on a desk from the control panel (MujocoRuntime.place_object), its live state and
    the switch that adds it to the simulation."""

    @classmethod
    def setUpClass(cls):
        import controllers.mujoco_runtime as runtime_module
        cls.runtime_module = runtime_module
        with mock.patch.object(runtime_module, "enabled_objects", lambda: [dict(o) for o in CFG["objects"]]):
            cls.rt = runtime_module.MujocoRuntime(agent_bridge=False, hands="inspire")
        cls.obj = cls.rt.scene_objects[0]
        cls.desks = {loc: (name, a) for loc, name, a in cls.rt.object_desks()}

    @classmethod
    def tearDownClass(cls):
        cls.rt.close()

    def setUp(self):
        self.rt._placed.clear()
        self.rt.reset_robot()

    def base(self):
        return self.rt.grasp.object_pose(self.obj)

    def test_desk_areas_at_the_aisle_edge(self):
        self.assertEqual(set(self.desks), set(CFG["place_spots"]))
        for loc, (name, a) in self.desks.items():
            spot = CFG["place_spots"][loc]
            x0, x1, y0, y1 = a["desk"]
            self.assertAlmostEqual(x1, -8.9, places=3, msg=loc)                  # aisle side of the desk
            np.testing.assert_allclose(a["x"], (x1 - PLACE_EDGE_M[1], x1 - PLACE_EDGE_M[0]), atol=1e-6)
            np.testing.assert_allclose(a["y"], (y0 + PLACE_END_M, y1 - PLACE_END_M), atol=1e-6)
            self.assertAlmostEqual(a["z"], spot["surface_z_m"], delta=0.002, msg=loc)
            sx, sy = spot["position_m"]
            self.assertTrue(a["x"][0] <= sx <= a["x"][1] and a["y"][0] <= sy <= a["y"][1], loc)
            self.assertNotEqual(name, loc)                                       # display name for the panel
        np.testing.assert_allclose(self.desks["Ban_Anh_Phong"][1]["y"], (15.44, 17.72), atol=0.01)

    def test_placed_bottle_stays_put_over_reset_and_restart(self):
        rt = self.rt
        name, a = self.desks["Ban_Anh_Phong"]
        x, y = a["x"][0] + 0.02, a["y"][0] + 0.05                                # far corner of the area
        self.assertIn(name, rt.place_object(BOTTLE["id"], x, y, "Ban_Anh_Phong"))
        np.testing.assert_allclose(self.base()[0], (x, y, a["z"]), atol=1e-6)
        self.assertEqual(BOTTLE["position_m"], CFG["objects"][0]["position_m"])   # configuration untouched
        for _ in range(200):                                                     # 1 s: it stands still
            mujoco.mj_step(rt.model, rt.data)
        base, tilt = self.base()
        self.assertLess(np.linalg.norm(base[:2] - (x, y)), 0.005)
        self.assertLess(tilt, 2.0)
        self.assertEqual(rt.object_location(self.obj), "Ban_Anh_Phong")
        info = rt.object_info()[0]
        self.assertEqual((info["id"], info["where"]), (BOTTLE["id"], name))
        self.assertEqual(rt.ui_snapshot()["objects"][0]["where"], name)
        rt.reset_robot()
        np.testing.assert_allclose(self.base()[0][:2], (x, y), atol=1e-3)
        carried = rt.operator_settings()                                         # hands switch: restart
        self.assertIn(BOTTLE["id"], carried["objects"])
        rt._placed.clear()
        rt.reset_robot()
        np.testing.assert_allclose(self.base()[0][:2], BOTTLE["position_m"], atol=1e-3)
        self.assertTrue(rt.restore_operator_settings(carried))
        np.testing.assert_allclose(self.base()[0][:2], (x, y), atol=1e-3)

    def test_any_desk_by_the_point(self):
        name, a = self.desks["Ban_Anh_Vu"]
        self.assertIn(name, self.rt.place_object(BOTTLE["id"], *CFG["place_spots"]["Ban_Anh_Vu"]["position_m"]))
        self.assertEqual(self.rt.object_location(self.obj), "Ban_Anh_Vu")
        self.assertAlmostEqual(self.base()[0][2], a["z"], places=6)

    def test_refusals_leave_the_bottle_where_it_is(self):
        rt = self.rt
        before = self.base()[0].copy()
        vu = CFG["place_spots"]["Ban_Anh_Vu"]["position_m"]
        for obj_id, x, y, loc, why in ((BOTTLE["id"], -9.5, 16.0, "Ban_Anh_Phong", "không nằm trên"),  # too deep
                                       (BOTTLE["id"], -8.8, 16.0, None, "không nằm trên"),             # off the desk
                                       (BOTTLE["id"], vu[0], vu[1], "Ban_Anh_Phong", "không nằm trên"),
                                       (BOTTLE["id"], -9.0, 16.98, "Phong_Hop_1", "không có bàn"),
                                       (BOTTLE["id"], float("nan"), 16.98, None, "không hợp lệ"),
                                       ("ly_ca_phe", -9.0, 16.98, None, "chưa có chai nước")):
            with self.assertRaises(ValueError, msg=(x, y, loc)) as cm:
                rt.place_object(obj_id, x, y, loc)
            self.assertIn(why, str(cm.exception))
        rt.grasp.holding = self.obj
        try:
            with self.assertRaises(ValueError) as cm:
                rt.place_object(BOTTLE["id"], -9.0, 16.98, "Ban_Anh_Phong")
            self.assertIn("đang gắp", str(cm.exception))
        finally:
            rt.grasp.holding = None
        np.testing.assert_allclose(self.base()[0], before)
        self.assertEqual(rt._placed, {})

    def test_where_labels(self):
        rt = self.rt
        self.assertEqual(rt.object_info()[0]["where"], self.desks["Ban_Anh_Phong"][0])
        rt.grasp.holding = self.obj
        try:
            self.assertEqual(rt.object_info()[0]["where"], "trong tay robot")
            self.assertIsNone(rt.object_location(self.obj))
        finally:
            rt.grasp.holding = None
        rt._set_object_pose(self.obj, -5.0, 5.0, 0.0)
        self.assertEqual(rt.object_info()[0]["where"], "dưới sàn")
        rt._set_object_pose(self.obj, -9.0, 16.98, 1.2)                          # above the desk, not on it
        self.assertEqual(rt.object_info()[0]["where"], "")
        self.assertIsNone(rt.object_location(self.obj))

    def test_switch_restarts_only_on_a_change(self):
        rt = self.rt
        with mock.patch.object(self.runtime_module, "save_enabled") as save:
            self.assertFalse(rt.request_manipulation(True))                     # already there
            save.assert_not_called()
            self.assertFalse(rt.restart_requested)
            try:
                self.assertTrue(rt.request_manipulation(False))
                save.assert_called_once_with(False)
                self.assertTrue(rt.restart_requested)
                self.assertTrue(rt._stop_event.is_set())
            finally:
                rt.restart_requested = False
                rt._stop_event.clear()
        off = types.SimpleNamespace(scene_objects=[], restart_requested=False, status_message="",
                                    _stop_event=threading.Event())
        off._restart = types.MethodType(self.runtime_module.MujocoRuntime._restart, off)
        with mock.patch.object(self.runtime_module, "save_enabled") as save:
            self.assertTrue(self.runtime_module.MujocoRuntime.request_manipulation(off, True))
            save.assert_called_once_with(True)
        self.assertTrue(off.restart_requested and off._stop_event.is_set())


if __name__ == "__main__":
    unittest.main()
