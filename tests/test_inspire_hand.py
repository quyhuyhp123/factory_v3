"""G1 Edu Ultimate C-U6 model: Inspire RH56DFTP hands (41 DoF) in the MuJoCo scene."""
import sys
import unittest
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import tempfile  # noqa: E402

import controllers.mujoco_runtime as runtime_module  # noqa: E402
from controllers.arrival_greeting import GREETING_UPPER_TARGETS, greeting_targets  # noqa: E402
from controllers.inspire_hand import (ACTUATED, SIDES, all_actuated_joints, apply_default_pose,  # noqa: E402
                                      default_targets, hand_mesh_files, load_hands_setting,
                                      save_hands_setting)
from controllers.mujoco_scene import SCENE_XML, SCENE_XML_RUBBER, load_scene_model, scene_xml  # noqa: E402

BODY_JOINTS = 29


class InspireHandModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_scene_model(SCENE_XML)

    def robot_mass(self):
        m = self.model
        root = m.body("pelvis").id
        return sum(m.body_mass[i] for i in range(m.nbody) if m.body_rootid[i] == root)

    def test_dof_count_matches_real_robot(self):
        m = self.model
        self.assertEqual(m.nu, BODY_JOINTS + 2 * len(ACTUATED))           # 41 actuated DoF
        for name in all_actuated_joints():
            self.assertGreaterEqual(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, name), 0, name)
        couplings = [m.equality(e).name for e in range(m.neq) if m.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT]
        self.assertEqual(len(couplings), 12)

    def test_mass_matches_official_model(self):
        self.assertAlmostEqual(self.robot_mass(), 34.76, delta=0.05)       # spec sheet: ~35 kg
        m = self.model
        for side in SIDES:
            hand = [i for i in range(m.nbody) if m.body(i).name.startswith(f"{side}_")
                    and any(k in m.body(i).name for k in ("base_link", "thumb", "index", "middle", "ring", "little", "palm"))]
            self.assertAlmostEqual(sum(m.body_mass[i] for i in hand), 0.878, delta=0.01)

    def test_no_rubber_hand_left(self):
        m = self.model
        self.assertFalse(any("rubber_hand" in m.mesh(i).name for i in range(m.nmesh)))
        on_disk = {p.name for p in (SCENE_XML.parent / "assets").glob("*.STL")}
        self.assertEqual(set(hand_mesh_files()) - on_disk, set())

    def test_hand_geoms_invisible_to_sensors_and_robot(self):
        m = self.model
        for g in range(m.ngeom):
            name = m.body(m.geom_bodyid[g]).name
            if any(k in name for k in ("thumb", "index", "middle", "ring", "little", "_base_link")):
                self.assertIn(m.geom_group[g], (2, 3), name)              # sim lidar/camera skip 2-3
                self.assertEqual(m.geom_contype[g], 0, name)              # no self-collision

    def test_default_pose_holds_and_couplings_follow(self):
        m = self.model
        d = mujoco.MjData(m)
        d.qpos[2] = 0.79
        apply_default_pose(m, d)
        for _ in range(400):                                             # 2 s, pelvis held up
            d.qpos[0:7] = [d.qpos[0], d.qpos[1], 0.79, 1, 0, 0, 0]
            d.qvel[0:6] = 0
            mujoco.mj_step(m, d)
        self.assertTrue(np.isfinite(d.qpos).all())
        for jname, target in default_targets().items():
            q = d.qpos[m.jnt_qposadr[m.joint(jname).id]]
            self.assertAlmostEqual(q, target, delta=0.05, msg=jname)
        for e in range(m.neq):
            j1, j2 = m.eq_obj1id[e], m.eq_obj2id[e]
            q1, q2 = d.qpos[m.jnt_qposadr[j1]], d.qpos[m.jnt_qposadr[j2]]
            self.assertAlmostEqual(q1, m.eq_data[e][1] * q2, delta=0.01, msg=m.equality(e).name)


class HandSwitchTest(unittest.TestCase):
    """Inspire hands can be switched off: the robot goes back to the original rubber hands."""

    def test_rubber_scene_is_the_original_29_dof_model(self):
        self.assertEqual(scene_xml("rubber"), SCENE_XML_RUBBER)
        self.assertEqual(scene_xml("inspire"), SCENE_XML)
        m = load_scene_model(SCENE_XML_RUBBER)
        self.assertEqual(m.nu, BODY_JOINTS)
        self.assertEqual(m.neq, 0)
        root = m.body("pelvis").id
        self.assertAlmostEqual(sum(m.body_mass[i] for i in range(m.nbody) if m.body_rootid[i] == root), 33.34, delta=0.05)
        self.assertTrue(any("rubber_hand" in m.mesh(i).name for i in range(m.nmesh)))

    def test_setting_round_trip_and_fallback(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "robot_hands.json"
            self.assertEqual(load_hands_setting(path), "inspire")               # missing file -> default
            save_hands_setting("rubber", path)
            self.assertEqual(load_hands_setting(path), "rubber")
            path.write_text('{"hands": "metal"}', encoding="utf-8")
            self.assertEqual(load_hands_setting(path), "inspire")               # unknown -> default
            with self.assertRaises(ValueError):
                save_hands_setting("metal", path)

    def test_greeting_arm_targets_follow_hands(self):
        self.assertIs(greeting_targets("inspire"), GREETING_UPPER_TARGETS)
        rubber = greeting_targets("rubber")
        self.assertEqual(rubber["left_shoulder_pitch_joint"], 0.55)
        self.assertEqual(rubber["right_shoulder_roll_joint"], -0.68)

    def test_runtime_loads_chosen_hands_and_requests_restart(self):
        saved = []
        original = runtime_module.save_hands_setting
        runtime_module.save_hands_setting = saved.append                     # keep the real config untouched
        try:
            rt = runtime_module.MujocoRuntime(agent_bridge=False, hands="rubber")
            try:
                self.assertEqual(rt.model.nu, BODY_JOINTS)
                self.assertEqual(rt.greeting.upper_targets["left_shoulder_pitch_joint"], 0.55)
                for _ in range(20):
                    rt.step_once()
                self.assertIsNone(rt.fault)
                self.assertFalse(rt.request_hands("rubber"))                  # already wearing them
                self.assertFalse(rt.restart_requested)
                rt.patrol.set_speed(0.8)
                self.assertTrue(rt.request_hands("inspire"))
                self.assertEqual(saved, ["inspire"])
                self.assertTrue(rt.restart_requested)
                self.assertTrue(rt._stop_event.is_set())
                with self.assertRaises(ValueError):
                    rt.request_hands("metal")
                carried = rt.operator_settings()
            finally:
                rt.close()
        finally:
            runtime_module.save_hands_setting = original
        # The restarted run keeps the operator's speed (it fell back to 0.22 m/s before), and the water bottle
        # where it stood (none here: manipulation off).
        self.assertEqual(carried, {"speed": 0.8, "controller": "rl", "objects": {}, "homes": {}, "given": []})
        rt = runtime_module.MujocoRuntime(agent_bridge=False, hands="inspire")
        try:
            self.assertAlmostEqual(rt.patrol.config["local"]["max_speed_m_s"], 0.22)
            self.assertTrue(rt.restore_operator_settings(carried))
            self.assertAlmostEqual(rt.patrol.config["local"]["max_speed_m_s"], 0.8)
            self.assertEqual(rt.policy.active_name, "rl")
            self.assertFalse(rt.restore_operator_settings({"speed": 5.0, "controller": "nope"}))
            self.assertAlmostEqual(rt.patrol.config["local"]["max_speed_m_s"], 0.8)   # invalid values ignored
            self.assertIn("Speed must be", rt.status_message)
        finally:
            rt.close()


if __name__ == "__main__":
    unittest.main()
