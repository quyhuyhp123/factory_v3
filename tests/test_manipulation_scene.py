"""Phase 1 of pick-carry-place: the water bottle in the office scene (configs/manipulation.json).

The bottle rests on anh Phong's desk, touches only the desk tops, the floor and the Inspire hand
contact boxes (collision bit 2), and is seen by the head camera as an object to pick up, never as
a navigation obstacle.
"""
import json
import math
import unittest

import mujoco
import numpy as np

from controllers.inspire_hand import GRASP_BIT, SIDES
from controllers.manipulation_objects import (OBJECT_CONAFFINITY, OBJECT_CONTYPE, body_name, enabled_objects,
                                              load_config)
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


if __name__ == "__main__":
    unittest.main()
