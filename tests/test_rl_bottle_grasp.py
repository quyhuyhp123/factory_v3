"""Picking up / putting down the water bottle on RL (controllers/rl_bottle_grasp.py): RL keeps the legs, the right
arm follows inverse-kinematics targets hidden from the policy.

Fast checks: the arm is RL's own unless the hand works or holds something; carrying stiffens it and gives RL's gains
back; standing with the hand busy, a zero command holds
the pose where it came to rest.
Closed loop: standing in front of anh Phong's desk on RL, pick the bottle up, hold it 3 s, put it back: lifted
> 12 cm, thumb + index/middle on it throughout the hold, upright where it was, no step, the arm back to RL.
"""
import unittest
from unittest import mock

import numpy as np

from controllers import arrival_greeting as AG
from controllers import bottle_grasp as G
from controllers import ik_arm_grasp as IA
from controllers import rl_bottle_grasp as RG
from controllers.rl_bottle_grasp import RlBottleGrasp
from tests.test_bottle_grasp import BOTTLE, bottle_runtime, stand_at_desk


class RlArmTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rt = bottle_runtime()

    @classmethod
    def tearDownClass(cls):
        cls.rt.close()

    def test_arm_is_rls_own_until_the_hand_works(self):
        self.rt.reset_robot()
        g = self.rt.grasp
        self.assertIsInstance(g, RlBottleGrasp)
        self.assertIsNone(g.arm_command())
        self.assertIsNone(g.arm_mask(self.rt.policy.default))

    def test_hand_targets_drive_the_arm_hidden_from_the_policy(self):
        self.rt.reset_robot()
        for _ in range(150):                                      # settle on the floor
            self.rt.step_once()
        g = self.rt.grasp
        try:
            g._anchor(g._pelvis()[1], 0.75)
            g._arm_on()
            mask = g.arm_mask(self.rt.policy.default)
            self.assertEqual(len(mask), 7)
            self.assertTrue(all(spec[0] == "blend" and spec[2] == 1.0 for spec in mask.values()))
            pelvis = g._pelvis()[0]                               # as over a bottle: ahead, right, desk height
            goal = np.array([*(pelvis[:2] + 0.35 * g.fwd[:2] + 0.20 * g.right[:2]), 0.90])
            errs = []
            for _ in range(150):                                  # 3 s
                g._target(goal, g.q_goal)
                self.rt.step_once()
                errs.append(float(np.linalg.norm(g.hand_point() - goal)))
            self.assertLess(float(np.mean(errs[-50:])), 0.03)     # the last second
        finally:
            g.cancel()
        self.assertIsNone(g.arm_command())


    def test_carrying_stiffens_the_arm_until_it_is_rls_again(self):
        self.rt.reset_robot()
        g, m = self.rt.grasp, self.rt.model
        act = g._indices()["act"]
        kp0, kd0 = m.actuator_gainprm[act, 0].copy(), m.actuator_biasprm[act, 2].copy()
        g.obj = g.holding = BOTTLE
        g.carry_targets = {n: float(self.rt.data.qpos[m.jnt_qposadr[m.joint(n).id]]) for n in G.CARRY_JOINTS}
        g._desk_targets, g.carry_pose_name = dict(g.carry_targets), "desk"
        g._carry_bias = {n: 0.0 for n in G.CARRY_JOINTS}
        try:
            self.assertIsNotNone(g.arm_mask(self.rt.policy.default))
            g.apply_arm(self.rt.control_dt)
            np.testing.assert_allclose(m.actuator_gainprm[act, 0], IA.ARM_HOLD_GAIN * kp0)
            np.testing.assert_allclose(m.actuator_biasprm[act, 2], IA.ARM_HOLD_GAIN * kd0)
        finally:
            g.cancel()
        np.testing.assert_allclose(m.actuator_gainprm[act, 0], kp0)
        np.testing.assert_allclose(m.actuator_biasprm[act, 1], -kp0)
        np.testing.assert_allclose(m.actuator_biasprm[act, 2], kd0)

    def test_carrying_lets_navigation_back_out_of_a_tighter_spot(self):
        self.rt.reset_robot()
        p = self.rt.policy
        self.assertEqual((p.escape_clearance_m, p.lane_extra_m), (0.10, 0.0))
        with mock.patch.object(self.rt.grasp, "holding", BOTTLE):              # and keeps further off the wall
            self.assertEqual((p.escape_clearance_m, p.lane_extra_m),
                             (RG.RL_CARRY_ESCAPE_CLEARANCE_M, RG.RL_CARRY_LANE_EXTRA_M))
        self.assertEqual((p.escape_clearance_m, p.lane_extra_m), (0.10, 0.0))

    def test_standing_with_the_hand_busy_holds_the_rest_pose(self):
        g = self.rt.grasp
        def state(x, vx=0.0):
            return {"base_position_m": (x, 2.0, 0.8), "base_orientation_wxyz": (1.0, 0.0, 0.0, 0.0),
                    "base_linear_velocity_world_m_s": (vx, 0.0, 0.0)}
        zero = [0.0, 0.0, 0.0]
        with mock.patch.object(self.rt, "last_state", state(1.0, vx=0.2)):
            self.assertEqual(g.stand_command(zero, 0.02), zero)                  # the hand free: as commanded
        with mock.patch.object(g, "holding", BOTTLE):
            self.assertEqual(g.stand_command([0.2, 0.0, 0.0], 0.02), [0.2, 0.0, 0.0])   # told to walk
            with mock.patch.object(self.rt, "last_state", state(1.0, vx=0.2)):
                self.assertEqual(g.stand_command(zero, 0.02), zero)              # still coasting: no rest pose
            with mock.patch.object(self.rt, "last_state", state(1.05)):
                self.assertEqual(g.stand_command(zero, 0.02), [0.0, 0.0, 0.0])   # at rest there
            with mock.patch.object(self.rt, "last_state", state(1.25)):        # tipped 20 cm forward: back
                cmd = g.stand_command(zero, 0.02)
            self.assertAlmostEqual(cmd[0], -0.2 * AG.BOW_HOLD_GAIN)
            with mock.patch.object(self.rt, "last_state", state(2.0)):
                self.assertEqual(g.stand_command(zero, 0.02)[0], -AG.BOW_HOLD_MAX_V)
            g.stand_command([0.1, 0.0, 0.0], 0.02)                                # walking again: a new rest pose
            with mock.patch.object(self.rt, "last_state", state(2.0)):
                self.assertEqual(g.stand_command(zero, 0.02), [0.0, 0.0, 0.0])
        g.stand_command(zero, 0.02)
        for grasp in self.rt.grasps.values():
            if grasp is not g:                                                    # SONIC: its own reference
                with mock.patch.object(grasp, "holding", BOTTLE):
                    self.assertIs(grasp.stand_command(zero, 0.02), zero)


class RlStandingPickAndPlaceTest(unittest.TestCase):
    def test_pick_hold_and_put_back(self):
        rt = bottle_runtime()
        m, d = rt.model, rt.data
        try:
            stand_at_desk(rt)
            for _ in range(150):
                rt.step_once()
            self.assertEqual(rt.policy.active_name, "rl")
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
            self.assertIn("gắp", rt.policy.switch_blocker())             # no controller change mid-grasp
            run(40)
            self.assertEqual(rt.grasp.result, (True, "Đã cầm Chai nước."))
            self.assertIs(rt.grasp.holding, BOTTLE)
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
            self.assertIsNone(rt.grasp.arm_command())                     # the arm is RL's again
            base1, tilt = rt.grasp.object_pose(BOTTLE)
            self.assertLess(tilt, 5.0)
            self.assertLess(float(np.linalg.norm((base1 - base0)[:2])), 0.03)
            self.assertLess(lift[0], 0.01, "the feet never left the floor")
            self.assertLess(float(np.linalg.norm(d.qpos[0:2] - pelvis0)), 0.05)
        finally:
            rt.close()


if __name__ == "__main__":
    unittest.main()
