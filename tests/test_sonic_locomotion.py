"""SONIC backend behind the RL/SONIC switch (controllers/locomotion_switch.py + sonic_locomotion.py).

Unit checks run everywhere; the closed-loop MuJoCo checks need the ONNX models in
checkpoints/sonic/ (gitignored, see scripts/download_sonic.py) and are skipped otherwise.
The planner runs synchronously with a fixed 4-frame (80 ms) delay so results are repeatable.
"""
import math
import unittest

import numpy as np

from controllers import sonic_locomotion as S
from controllers.locomotion_switch import BACKENDS

MODELS = all((S.MODEL_DIR / n).exists() for n in ("model_encoder.onnx", "model_decoder.onnx", "planner_sonic.onnx"))


class SonicUnitTests(unittest.TestCase):
    def test_index_maps_are_inverse(self):
        x = np.arange(29)
        np.testing.assert_equal(x[S.M2I][S.I2M], x)
        self.assertEqual(S.SDK_JOINTS[S.M2I[S.HIP_PITCH_I[0]]], "left_hip_pitch_joint")

    def test_planner_resampling_and_blend(self):
        n = 30
        qpos = np.zeros((n, 36)); qpos[:, 3] = 1.0; qpos[:, 0] = np.linspace(0, 1, n)
        m = S.Motion.from_planner(qpos, n)
        self.assertEqual(len(m), 50)                          # 1 s at 30 Hz -> 50 frames at 50 Hz
        self.assertAlmostEqual(m.pos[25, 0], 15 / 29, places=6)   # 50 Hz frame 25 = 30 Hz frame 15
        self.assertAlmostEqual(m.pos[-1, 0], 1.0, places=6)      # end clamps to the last planner frame
        b = S.blend(m, m, cur=10, fgen=12)
        self.assertEqual(len(b), 2 + len(m))
        np.testing.assert_allclose(b.pos[0], m.pos[10])       # starts where the old plan is now

    def test_backends_listed(self):
        self.assertEqual(set(BACKENDS), {"rl", "sonic"})

    def test_speed_offset_depends_on_speed(self):
        """+0.11 m/s at low speed (the robot walks slower than the planner reference), +0.05 from
        0.5 m/s and none at 1.0 m/s (it walks as fast or faster): a constant +0.11 overshot there."""
        self.assertAlmostEqual(S.speed_offset(0.1), S.SPEED_OFFSET)
        self.assertAlmostEqual(S.speed_offset(0.3), S.SPEED_OFFSET)
        self.assertAlmostEqual(S.speed_offset(0.5), 0.05)
        self.assertAlmostEqual(S.speed_offset(0.8), 0.05)
        self.assertAlmostEqual(S.speed_offset(1.0), 0.0)
        self.assertAlmostEqual(S.speed_offset(1.5), 0.0)
        requests = [v + S.speed_offset(v) for v in np.linspace(0.0, 1.2, 241)]
        self.assertTrue(all(b > a for a, b in zip(requests, requests[1:])))  # faster command, faster reference


@unittest.skipUnless(MODELS, "SONIC ONNX models not downloaded")
class SonicClosedLoopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from controllers.mujoco_runtime import MujocoRuntime
        cls.rt = MujocoRuntime(agent_bridge=False)
        for _ in range(50):
            cls.rt.step_once()
        cls.rl_gains = cls.rt.policy.gains.read()
        cls.rl_armature = cls.rt.policy.gains.read_armature()
        cls.rt.policy.sonic_options = {"synchronous": True, "latency_frames": 4}
        cls.rt.select_controller("sonic")

    @classmethod
    def tearDownClass(cls):
        cls.rt.select_controller("rl")
        cls.rt.close()

    def run_policy(self, cmd, steps):
        """Drive the controller directly (no navigation / manual wall guard)."""
        import mujoco
        rt = self.rt
        zmin = 9.0
        for _ in range(steps):
            rt.policy.step(cmd)
            for _ in range(rt.decimation):
                mujoco.mj_step(rt.model, rt.data)
            rt.last_state = rt.policy.feedback.read_feedback()
            zmin = min(zmin, rt.last_state["base_position_m"][2])
        return zmin

    def xy(self):
        return np.asarray(self.rt.last_state["base_position_m"][:2])

    def test_1_switched_with_training_gains(self):
        rt = self.rt
        self.assertEqual(rt.policy.active_name, "sonic")
        kp, _ = rt.policy.gains.read()
        np.testing.assert_allclose(kp, S.KP, rtol=1e-6)
        np.testing.assert_allclose(rt.policy.gains.read_armature(), S.ARMATURE, rtol=1e-6)
        self.assertEqual(rt.policy.velocity_window_steps, S.VELOCITY_WINDOW_STEPS)
        self.assertGreater(rt.policy.lane_extra_m, 0.0)
        self.assertFalse(rt.policy.uses_gesture_mask)

    def test_2_stands_still(self):
        p0 = self.xy()
        zmin = self.run_policy([0, 0, 0], 150)
        self.assertGreater(zmin, 0.72)
        self.assertLess(np.linalg.norm(self.xy() - p0), 0.05)

    def test_3_walks_at_commanded_speed_and_stops(self):
        rt = self.rt
        self.run_policy([0.3, 0, 0], 100)                      # accelerate
        p0 = self.xy()
        zmin = self.run_policy([0.3, 0, 0], 150)             # 3 s steady
        speed = np.linalg.norm(self.xy() - p0) / 3.0
        self.assertGreater(zmin, 0.70)
        self.assertGreater(speed, 0.2)
        self.assertLess(speed, 0.42)
        self.assertIn("đang đi", rt.policy.switch_blocker())  # no switching while walking
        p1 = self.xy()
        self.run_policy([0, 0, 0], 150)
        self.assertLess(np.linalg.norm(self.xy() - p1), 0.3)  # stops within the braking envelope
        self.assertIsNone(rt.fault)

    def test_3b_walks_fast_and_stops(self):
        """Operator speed 1.0 m/s (walk mode): mean speed near command, balanced, stops in ~0.5 m."""
        rt = self.rt
        self.run_policy([0, 0, 0], 50)
        self.run_policy([1.0, 0, 0], 75)                       # accelerate (spawn corridor: ~4 m free east)
        p0 = self.xy()
        zmin = self.run_policy([1.0, 0, 0], 75)              # 1.5 s steady
        speed = np.linalg.norm(self.xy() - p0) / 1.5
        self.assertGreater(zmin, 0.65)
        self.assertGreater(speed, 0.75)
        self.assertLess(speed, 1.25)
        p1 = self.xy()
        self.run_policy([0, 0, 0], 150)
        self.assertLess(np.linalg.norm(self.xy() - p1), 0.8)
        self.assertIsNone(rt.fault)

    def test_3c_turns_in_place_at_commanded_rate(self):
        """Keyboard A/D: 0.9 rad/s held 2 s must really turn (it stalled near 30 deg before)."""
        from navigation.local_planner import pose
        rt = self.rt
        self.run_policy([0, 0, 0], 50)
        h0 = pose(rt.last_state)[2]; p0 = self.xy()
        zmin = self.run_policy([0, 0, 0.9], 100)
        turned = math.degrees(math.remainder(pose(rt.last_state)[2] - h0, math.tau))
        self.run_policy([0, 0, 0], 100)
        self.assertGreater(turned, 60)
        self.assertGreater(zmin, 0.72)
        self.assertLess(np.linalg.norm(self.xy() - p0), 0.4)
        self.run_policy([0, 0, -0.9], 100)                     # face back east for the next tests
        self.run_policy([0, 0, 0], 100)

    def test_4_greeting_bow_tracks_reference(self):
        rt = self.rt
        names = list(rt.articulation.dof_names)
        hip = names.index("left_hip_pitch_joint"); roll = names.index("right_shoulder_roll_joint")
        self.run_policy([0, 0, 0], 100)                       # settle
        p0 = self.xy()
        rt.greeting.bow_greet(arm=True)
        min_hip, min_roll = 0.0, 0.0
        for _ in range(260):
            rt.step_once()
            q = rt.last_state["joint_positions_rad"]
            min_hip, min_roll = min(min_hip, q[hip]), min(min_roll, q[roll])
        self.assertFalse(rt.greeting.active)
        self.assertLess(min_hip, math.radians(-9))           # bows from the hips (~14 deg)
        self.assertLess(min_roll, math.radians(-25))         # inviting arm opens toward the door
        self.assertLess(np.linalg.norm(self.xy() - p0), 0.05)
        self.assertIsNone(rt.fault)

    def test_5_switch_back_restores_rl_gains(self):
        rt = self.rt
        self.run_policy([0, 0, 0], 60)
        rt.select_controller("rl")
        try:
            self.assertEqual(rt.policy.active_name, "rl")
            np.testing.assert_allclose(rt.policy.gains.read()[0], self.rl_gains[0])
            np.testing.assert_allclose(rt.policy.gains.read_armature(), self.rl_armature)
            self.assertEqual(rt.policy.velocity_window_steps, 30)
            self.assertEqual(rt.policy.lane_extra_m, 0.0)
        finally:
            rt.select_controller("sonic")


@unittest.skipUnless(MODELS, "SONIC ONNX models not downloaded")
class SonicStraightSpeedTest(unittest.TestCase):
    """0.8 m/s on a long straight corridor: the stride-averaged speed stays near the command, with no
    runaway surge and no stall (constant +0.11 offset: 0.54 <-> 1.10 m/s, the overspeed trim fighting it)."""

    def test_holds_0_8_m_s_on_a_straight_corridor(self):
        import mujoco
        from controllers.mujoco_runtime import MujocoRuntime
        from navigation.local_planner import pose
        rt = MujocoRuntime(agent_bridge=False)
        spawn = dict(rt.factory_cfg["robot_spawn"])
        try:
            for _ in range(20):
                rt.step_once()
            rt.patrol.navigate_to_location("Phong_Hop_2")          # its longest leg: the 15 m corridor
            leg = max(rt.patrol.route_plan["edges"], key=lambda e: math.dist(e["path"][0], e["path"][-1]))["path"]
            rt.patrol.stop("speed test")
            rt.patrol.selector.select("MANUAL")
            a, b = leg[0], leg[-1]
            self.assertGreater(math.dist(a, b), 12.0)
            psi = math.atan2(b[1] - a[1], b[0] - a[0])
            rt.policy.sonic_options = {"synchronous": True, "latency_frames": 4}
            rt.select_controller("sonic")
            self.assertEqual(rt.policy.active_name, "sonic")
            rt.factory_cfg["robot_spawn"] = dict(spawn, position_from_marker_m=[a[0], a[1], 0.0], heading_deg=math.degrees(psi))
            rt.reset_robot()
            speeds, zmin = [], 9.0
            for i in range(600):                                   # 12 s, ~9.5 m
                x, y, yaw = pose(rt.last_state)
                lateral = -(x - a[0]) * math.sin(psi) + (y - a[1]) * math.cos(psi)
                wz = max(-0.4, min(0.4, -1.2 * math.remainder(yaw - psi, math.tau) - 0.8 * lateral))
                rt.policy.step([0.8 * min(1.0, (i + 1) / 50), 0.0, wz])
                for _ in range(rt.decimation):
                    mujoco.mj_step(rt.model, rt.data)
                rt.last_state = rt.policy.feedback.read_feedback()
                speeds.append(math.hypot(*rt.last_state["base_linear_velocity_world_m_s"][:2]))
                zmin = min(zmin, rt.last_state["base_position_m"][2])
            stride = np.convolve(speeds, np.ones(50) / 50, mode="valid")[200:]    # 1 s averages, after 5 s
            self.assertGreater(zmin, 0.65)
            self.assertGreater(stride.mean(), 0.7)
            self.assertLess(stride.mean(), 0.95)
            self.assertGreater(stride.min(), 0.45)                 # SONIC still dips now and then, never stalls
            self.assertLess(stride.max(), 1.08)                    # no runaway (constant offset: up to 1.10)
            self.assertIsNone(rt.fault)
        finally:
            rt.factory_cfg["robot_spawn"] = spawn
            rt.close()


if __name__ == "__main__":
    unittest.main()
