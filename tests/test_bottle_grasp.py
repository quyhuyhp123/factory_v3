"""Picking up / putting down the water bottle on SONIC (controllers/sonic_bottle_grasp.py, the shared state
machine in controllers/bottle_grasp.py); RL's own grasp: tests/test_rl_bottle_grasp.py.

Fast checks: the refusals (RL, out of reach, nothing held) and the hand geometry the grasp relies on; the carry
poses ("desk", "walk", "offer") and handing the bottle over (the simulation takes it out of the office).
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
from controllers.manipulation_objects import body_name, load_config
from controllers.rl_bottle_grasp import RlBottleGrasp
from controllers.sonic_bottle_grasp import SonicBottleGrasp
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

    def test_each_controller_has_its_own_grasp(self):
        self.rt.reset_robot()
        self.assertEqual(self.rt.policy.active_name, "rl")
        self.assertIsInstance(self.rt.grasp, RlBottleGrasp)
        sonic = self.rt.grasps["sonic"]
        self.assertIsInstance(sonic, SonicBottleGrasp)
        self.assertIn("SONIC", sonic.pick(BOTTLE))                  # SONIC's grasp refuses on RL
        self.assertFalse(sonic.active)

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


class CarryPoseTest(unittest.TestCase):
    """Carrying: the arm glides between the high "desk" pose and the relaxed "walk" pose (joint space)."""

    @classmethod
    def setUpClass(cls):
        cls.rt = bottle_runtime()

    @classmethod
    def tearDownClass(cls):
        cls.rt.close()

    def setUp(self):
        self.rt.reset_robot()
        self.g = self.rt.grasps["sonic"]                           # the IK arm's poses (RL's alike)

    def tearDown(self):
        self.g.cancel()

    def hand_rel(self, targets):
        """Hand reference relative to the pelvis (robot frame) and bottle tilt (wrist z, nominal grasp) at
        the given arm joint angles, the rest of the robot as it stands (kinematics only)."""
        m = self.rt.model
        d = mujoco.MjData(m)
        d.qpos[:] = self.rt.data.qpos
        for n, v in targets.items():
            d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
        mujoco.mj_kinematics(m, d)
        b = m.body("right_wrist_yaw_link").id
        R = d.xmat[b].reshape(3, 3)
        hand = d.xpos[b] + R @ G.AXIS_IN_WRIST
        p, yaw = self.g._pelvis()
        return G._yaw_rot(yaw).T @ (hand - p), math.degrees(math.acos(min(1.0, R[2, 2])))

    def hold(self):
        """As after a pick: the bottle in the hand (nominal grasp), the arm at the desk pose."""
        p, yaw = self.g._robot_frame()
        quat = G.qmul(G._yaw_quat(yaw + math.radians(G.CARRY_YAW_DEG)), G._pitch_quat(G.CARRY_PITCH_DEG))
        desk = self.g._arm_ik(p + G._yaw_rot(yaw) @ G.CARRY_REL, quat)
        self.assertIsNotNone(desk)
        m, d = self.rt.model, self.rt.data
        for n, v in desk.items():                                  # the arm there (the IK warm-starts from it)
            d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
        mujoco.mj_forward(m, d)
        self.g.obj = self.g.holding = BOTTLE
        self.g.carry_targets, self.g._desk_targets, self.g.carry_pose_name = dict(desk), dict(desk), "desk"
        self.g._carry_bias = {n: 0.0 for n in G.CARRY_JOINTS}
        self.g.axis_in_wrist = np.array([0.0, 0.0, 1.0])
        return desk

    def test_walk_pose_is_relaxed_and_keeps_the_bottle_upright(self):
        desk = self.hold()
        with mock.patch.object(self.g, "_measure_in_hand"):
            self.assertIsNone(self.g.set_carry_pose("walk"))
        walk = self.g._arm_move[1]
        rel, tilt = self.hand_rel(walk)
        np.testing.assert_allclose(rel, G.WALK_REL, atol=0.02)
        self.assertLess(tilt, 3.0)
        self.assertLess(max(abs(v) for v in walk.values()), 1.0)                 # nearer the arm's rest ...
        self.assertGreater(max(abs(v) for v in desk.values()), 1.4)              # ... than the twisted desk pose
        m = self.rt.model
        for n, v in walk.items():
            lo, hi = m.jnt_range[m.joint(n).id]
            self.assertTrue(lo <= v <= hi, n)
        # The glide on the way: the hand only comes down and in, the bottle only straightens up.
        heights, tilts = [], []
        for s in np.linspace(0.0, 1.0, 11):
            r, t = self.hand_rel({n: (1 - s) * desk[n] + s * walk[n] for n in walk})
            heights.append(r[2])
            tilts.append(t)
        self.assertTrue(all(a >= b - 1e-3 for a, b in zip(heights, heights[1:])))
        self.assertTrue(all(a >= b - 0.5 for a, b in zip(tilts, tilts[1:])))
        self.assertGreater(heights[0] - heights[-1], 0.08)

    def test_glide_there_and_back(self):
        desk = self.hold()
        with mock.patch.object(self.g, "_measure_in_hand"):
            self.assertIsNone(self.g.set_carry_pose("walk"))
        self.assertTrue(self.g.arm_moving)
        self.assertIn("chưa ở tư thế đặt", self.g.place())                     # never put down from it
        walk = dict(self.g._arm_move[1])
        dt = self.rt.control_dt
        with mock.patch.object(self.g, "_in_hand", return_value=True):
            for _ in range(int((G.ARM_MOVE_S + G.ARM_SETTLE_S[1]) / dt) + 2):
                self.assertIsNone(self.g.step(dt))                              # the robot may stand / walk
            self.assertFalse(self.g.arm_moving)
            self.assertEqual(self.g.carry_targets, walk)
            self.assertEqual(self.g.carry_pose_name, "walk")
            self.assertIsNone(self.g.set_carry_pose("walk"))                    # already there: nothing to do
            self.assertFalse(self.g.arm_moving)
            self.assertIsNone(self.g.set_carry_pose("desk"))
            self.glide()
        self.assertEqual(self.g.carry_targets, desk)
        self.assertEqual(self.g.carry_pose_name, "desk")
        gesture = self.g.carry_gesture()
        self.assertEqual(set(gesture), set(G.CARRY_JOINTS))

    def test_refusals(self):
        self.assertEqual(self.g.set_carry_pose("walk"), "Tay không cầm gì.")
        with self.assertRaises(ValueError):
            self.g.set_carry_pose("sideways")
        self.hold()
        with mock.patch.object(self.g, "_arm_ik", return_value=None), mock.patch.object(self.g, "_measure_in_hand"):
            self.assertIn("Không tính được", self.g.set_carry_pose("walk"))
        self.assertEqual(self.g.carry_pose_name, "desk")                         # the arm stays where it is
        self.assertFalse(self.g.arm_moving)

    def glide(self, limit_s=G.ARM_MOVE_S + G.ARM_SETTLE_S[1]):
        dt = self.rt.control_dt
        for _ in range(int(limit_s / dt) + 2):
            self.g.step(dt)

    def test_offer_pose_holds_the_bottle_out(self):
        self.hold()
        with mock.patch.object(self.g, "_measure_in_hand"):
            self.assertIsNone(self.g.set_carry_pose("offer"))
        offer = dict(self.g._arm_move[1])
        rel, tilt = self.hand_rel(offer)
        np.testing.assert_allclose(rel, G.OFFER_REL, atol=0.02)
        self.assertLess(tilt, 3.0)                                              # upright for the receiver
        self.assertGreater(rel[0], G.WALK_REL[0] + 0.05)    # held out ahead
        m = self.rt.model
        for n, v in offer.items():
            lo, hi = m.jnt_range[m.joint(n).id]
            self.assertTrue(lo <= v <= hi, n)
        with mock.patch.object(self.g, "_in_hand", return_value=True):
            self.glide()
        self.assertEqual((self.g.carry_pose_name, self.g.carry_targets), ("offer", offer))
        self.assertIn("chưa ở tư thế đặt", self.g.place())                     # not put down from it

    def test_hand_over(self):
        home = self.g._joint_angles(G.CARRY_JOINTS)                             # the arm hanging, before the pick
        self.hold()
        self.g._home_joints = dict(home)
        dt = self.rt.control_dt
        with mock.patch.object(self.g, "_measure_in_hand"), mock.patch.object(self.g, "_in_hand", return_value=True):
            self.assertIsNone(self.g.set_carry_pose("offer"))
            self.assertIn("đang di chuyển", self.g.hand_over())                # not while the arm moves
            self.glide()
            self.assertIsNone(self.g.hand_over())
        self.assertTrue(self.g.giving)
        self.assertEqual(self.g.hand_over(), "Robot đang cầm/đặt đồ.")
        weights, given_at = [], None
        for i in range(int((G.GIVE_RELEASE_S + G.ARM_MOVE_S + G.ARM_SETTLE_S[1] + G.GIVE_FADE_S) / dt) + 10):
            if not self.g.giving:
                break
            self.assertEqual(self.g.step(dt), [0.0, 0.0, 0.0])                  # standing still meanwhile
            if given_at is None and self.g.holding is None:
                given_at = i * dt
                self.assertTrue(self.rt.object_handed_over(BOTTLE))            # the receiver has it
                self.assertIsNotNone(self.g.carry_gesture())                    # the arm still held, gliding home
            if self.g.giving:
                weights.append(self.g.carry_weight)
        self.assertFalse(self.g.giving)
        self.assertAlmostEqual(given_at, G.GIVE_RELEASE_S, delta=2 * dt)
        self.assertEqual(self.g.result, (True, "Đã đưa Chai nước cho người nhận."))
        self.assertIsNone(self.g.carry_gesture())                               # the arm back to SONIC
        self.assertTrue(all(a >= b for a, b in zip(weights, weights[1:])))      # faded out, never jumped back
        self.assertLess(weights[-1], 0.1)
        self.assertEqual(self.g.hand_over(), "Tay không cầm gì.")
        # Simulation: out of the office, drawn by no camera, seen by no sensor, until put on a desk again.
        m = self.rt.model
        bid = m.body(body_name(BOTTLE)).id
        groups = {int(m.geom_group[g]) for g in range(m.ngeom) if m.geom_bodyid[g] == bid}
        self.assertEqual(groups, {runtime_module.HIDDEN_GROUP})
        self.assertGreater(float(np.linalg.norm(self.rt.grasp.object_pose(BOTTLE)[0][:2] - self.rt.data.qpos[:2])), 20.0)
        self.assertIsNone(self.rt.object_location(BOTTLE))
        self.assertEqual(self.rt.object_info()[0]["where"], "đã đưa cho người nhận")
        self.rt.place_object(BOTTLE["id"], *BOTTLE["position_m"])
        try:
            self.assertFalse(self.rt.object_handed_over(BOTTLE))
            self.assertEqual(self.rt.object_location(BOTTLE), BOTTLE["location_id"])
            self.assertNotIn(runtime_module.HIDDEN_GROUP, set(int(v) for v in m.geom_group))
        finally:
            self.rt._placed.clear()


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
            # The arm's IK targets go into SONIC's walking reference as a gesture: no teleop mode.
            self.assertFalse(rt.policy.teleop_active)
            self.assertEqual(rt.grasp.arm_gesture()[1], 1.0)
            self.assertIn("gắp", rt.policy.switch_blocker())             # no controller change mid-grasp
            run(40)
            self.assertEqual(rt.grasp.result, (True, "Đã cầm Chai nước."))
            self.assertIs(rt.grasp.holding, BOTTLE)
            # Carrying: the arm held by the carry gesture.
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
            self.assertIsNone(rt.grasp.arm_gesture())                     # the arm is SONIC's again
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
