"""Picking up / putting down the water bottle (controllers/bottle_grasp.py): SONIC only.

Fast checks: the refusals (RL, out of reach, nothing held) and the hand geometry the grasp relies on.
Closed loop (needs the SONIC ONNX models): standing in front of anh Phong's desk, pick the bottle up,
hold it 3 s (carrying: mode "g1", the arm held by the carry gesture), put it back: the reference repo's
criteria (lifted > 12 cm, thumb + index/middle on the bottle throughout), no step, upright on the desk
where it was, teleop off at the end.
"""
import math
import unittest
from unittest import mock

import mujoco
import numpy as np

from controllers import bottle_grasp as G
from controllers import mujoco_runtime as runtime_module
from controllers import sonic_locomotion as S
from controllers.manipulation_objects import load_config
from controllers.mujoco_runtime import MujocoRuntime

CFG = load_config()
BOTTLE = next(o for o in CFG["objects"] if o["kind"] == "bottle")
MODELS = all((S.MODEL_DIR / n).exists() for n in ("model_encoder.onnx", "model_decoder.onnx", "planner_sonic.onnx"))
DESK_EDGE_X = -8.9


def bottle_runtime():
    with mock.patch.object(runtime_module, "enabled_objects", lambda: list(CFG["objects"])):
        return MujocoRuntime(agent_bridge=False, hands="inspire")


def stand_at_desk(rt, back=0.30):
    """Robot facing the desk (-x), right shoulder in front of the bottle, RL standing for 2 s."""
    m, d = rt.model, rt.data
    bx, by = BOTTLE["position_m"]
    d.qpos[0:2] = [DESK_EDGE_X + back, by - 0.15]          # facing -x the right is +y: bottle 0.15 m to the right
    d.qpos[3:7] = [0.0, 0.0, 0.0, 1.0]                     # yaw = pi
    mujoco.mj_forward(m, d)
    rt.policy.reset()
    for _ in range(100):
        rt.step_once()


class GraspGeometryTest(unittest.TestCase):
    def test_thumb_swings_behind_the_bottle(self):
        """At every thumb rotation (thumb bent 0) the thumb boxes stay behind the bottle held at
        AXIS_IN_WRIST: opposing the thumb never pushes it."""
        rt = MujocoRuntime(agent_bridge=False, hands="inspire")
        try:
            m, d = rt.model, rt.data
            wr = m.body("right_wrist_yaw_link").id
            adr = {n: m.jnt_qposadr[m.joint(f"right_{n}_joint").id] for n in G.OPEN}
            back_of_bottle = G.AXIS_IN_WRIST[0] - BOTTLE["radius_m"]
            for q in np.linspace(0.0, G.OPPOSE["thumb_1"], 7):
                for n, v in dict(G.OPEN, thumb_1=q).items():     # OPEN -> OPPOSE: only the thumb rotates
                    d.qpos[adr[n]] = v
                for e in range(m.neq):                     # coupled thumb joints follow
                    if m.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT:
                        a, b = m.eq_obj1id[e], m.eq_obj2id[e]
                        d.qpos[m.jnt_qposadr[a]] = m.eq_data[e][0] + m.eq_data[e][1] * d.qpos[m.jnt_qposadr[b]]
                mujoco.mj_kinematics(m, d)
                R, p = d.xmat[wr].reshape(3, 3), d.xpos[wr]
                for g in range(m.ngeom):
                    name = m.geom(g).name or ""
                    if name.startswith("right_thumb") and "_contact_" in name:
                        Rg, c, h = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g], m.geom_size[g]
                        corners = [c + Rg @ (h * np.array([sx, sy, sz])) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
                        x_max = max(float(((k - p) @ R)[0]) for k in corners)
                        self.assertLess(x_max, back_of_bottle, f"{name} at thumb_1={q:.2f}")
        finally:
            rt.close()


class GraspRefusalTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rt = bottle_runtime()

    @classmethod
    def tearDownClass(cls):
        cls.rt.close()

    def test_rl_never_holds_objects(self):
        self.rt.reset_robot()
        self.assertEqual(self.rt.policy.active_name, "rl")
        reason = self.rt.grasp.pick(BOTTLE)
        self.assertIn("SONIC", reason)
        self.assertFalse(self.rt.grasp.active)

    def test_place_needs_something_in_hand(self):
        self.assertEqual(self.rt.grasp.place(), "Tay không cầm gì.")

    @unittest.skipUnless(MODELS, "SONIC ONNX models not downloaded")
    def test_out_of_reach_is_refused(self):
        self.rt.reset_robot()                              # at the spawn point, far from the desk
        self.rt.policy.sonic_options = {"synchronous": True, "latency_frames": 4}
        self.rt.select_controller("sonic")
        try:
            reason = self.rt.grasp.pick(BOTTLE)
            self.assertIn("ngoài tầm tay", reason)
            self.assertFalse(self.rt.policy.teleop_active)
        finally:
            self.rt.select_controller("rl")


@unittest.skipUnless(MODELS, "SONIC ONNX models not downloaded")
class StandingPickAndPlaceTest(unittest.TestCase):
    def test_pick_hold_and_put_back(self):
        rt = bottle_runtime()
        m, d = rt.model, rt.data
        try:
            stand_at_desk(rt)
            rt.policy.sonic_options = {"synchronous": True, "latency_frames": 4}
            rt.select_controller("sonic")
            for _ in range(150):
                rt.step_once()
            base0, _ = rt.grasp.object_pose(BOTTLE)
            pelvis0 = d.qpos[0:2].copy()
            ank = [m.body(n).id for n in ("left_ankle_roll_link", "right_ankle_roll_link")]
            feet0 = [d.xpos[b][2] for b in ank]
            lift = [0.0]

            def run(seconds, until_idle=True):
                for _ in range(int(seconds / rt.control_dt)):
                    rt.step_once()
                    lift[0] = max(lift[0], max(d.xpos[b][2] - feet0[i] for i, b in enumerate(ank)))
                    if until_idle and not rt.grasp.active:
                        return
                    self.assertIsNone(rt.fault)

            self.assertIsNone(rt.grasp.pick(BOTTLE))
            self.assertTrue(rt.policy.teleop_active)
            self.assertIn("teleop", rt.policy.switch_blocker())          # no controller change mid-grasp
            run(40)
            self.assertEqual(rt.grasp.result, (True, "Đã cầm Chai nước."))
            self.assertIs(rt.grasp.holding, BOTTLE)
            # Carrying: SONIC back in walking mode "g1", the arm held by the carry gesture, no RL.
            self.assertFalse(rt.policy.teleop_active)
            self.assertIsNotNone(rt.grasp.carry_gesture())
            self.assertIn("cầm đồ", rt.policy.switch_blocker())
            held = []
            for _ in range(int(3.0 / rt.control_dt)):
                rt.step_once()
                held.append(rt.grasp.gripped(BOTTLE))
            self.assertTrue(all(held), "thumb + index/middle on the bottle throughout the hold")
            self.assertGreater(rt.grasp.object_pose(BOTTLE)[0][2] - base0[2], 0.12)

            self.assertIsNone(rt.grasp.place(base0))
            run(40)
            run(2.0, until_idle=False)
            self.assertEqual(rt.grasp.result, (True, "Đã đặt Chai nước xuống."))
            self.assertIsNone(rt.grasp.holding)
            self.assertFalse(rt.policy.teleop_active)
            base1, tilt = rt.grasp.object_pose(BOTTLE)
            self.assertLess(tilt, 5.0)
            self.assertLess(float(np.linalg.norm((base1 - base0)[:2])), 0.03)
            self.assertLess(lift[0], 0.01, "the feet never left the floor")
            self.assertLess(float(np.linalg.norm(d.qpos[0:2] - pelvis0)), 0.05)
        finally:
            rt.close()


class QuietSettleTest(unittest.TestCase):
    """RL greeting: SETTLE waits for a quiet body (no yaw creep) before bowing; SONIC keeps the fixed pause."""

    def greeting(self, rl, yaw_rate):
        from controllers.arrival_greeting import ArrivalGreeting
        rt = mock.Mock()
        rt.hands = "inspire"
        rt.fault = None
        rt.policy.uses_gesture_mask = rl
        rt.last_state = {"base_linear_velocity_world_m_s": [0.0, 0.0, 0.0],
                         "base_angular_velocity_world_rad_s": [0.0, 0.0, yaw_rate]}
        g = ArrivalGreeting(rt)
        g.phase, g.elapsed, g.quiet_t = "SETTLE", 0.0, 0.0
        return g

    def settle_time(self, g, dt=0.02):
        t = 0.0
        while t < 10.0:
            g.elapsed += dt
            t += dt
            if g._settled(dt):
                return t
        return None

    def test_rl_waits_out_yaw_creep_up_to_the_cap(self):
        from controllers.arrival_greeting import ArrivalGreeting as A
        quiet = self.settle_time(self.greeting(True, 0.0))
        self.assertAlmostEqual(quiet, A.SETTLE_S, delta=0.03)
        creeping = self.settle_time(self.greeting(True, math.radians(3.0)))   # 3 deg/s: not quiet
        self.assertAlmostEqual(creeping, A.SETTLE_MAX_S, delta=0.03)

    def test_sonic_keeps_the_fixed_pause(self):
        from controllers.arrival_greeting import ArrivalGreeting as A
        self.assertAlmostEqual(self.settle_time(self.greeting(False, math.radians(3.0))), A.SETTLE_S, delta=0.03)


if __name__ == "__main__":
    unittest.main()
