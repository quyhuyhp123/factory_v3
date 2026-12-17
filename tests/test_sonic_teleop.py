"""SONIC encoder mode "teleop" (1) for picking things up (controllers/sonic_locomotion.py).

Checks the encoder layout against the official deploy (docs/sonic_teleop_doi_chieu.md, section 3),
that mode "g1" is unchanged, the frame of the 3-point targets, and in closed loop that the arms
hold still when the targets are where the hands already are. Needs the SONIC ONNX models
(checkpoints/sonic/, scripts/download_sonic.py); skipped otherwise.
"""
import math
import unittest

import mujoco
import numpy as np

from controllers import sonic_locomotion as S

MODELS = all((S.MODEL_DIR / n).exists() for n in ("model_encoder.onnx", "model_decoder.onnx", "planner_sonic.onnx"))
G1_FIELDS = [(4, 294), (294, 584), (601, 661)]
TELEOP_FIELDS = [(595, 601), (661, 781), (781, 901), (901, 910), (910, 922)]


def reference_g1_obs(sonic, quat):
    """Mode "g1" encoder input exactly as before teleop existed (copy of the original _encoder_obs)."""
    obs = np.zeros(1762, np.float32)
    last = len(sonic.motion) - 1
    frames = [min(sonic.frame + 5 * k, last) for k in range(10)]
    joints = sonic.motion.joints[frames]
    tilt = None
    if sonic.gesture is not None:
        idx, values, w, bow = sonic.gesture
        joints = joints.copy()
        if len(idx):
            joints[:, idx] = (1.0 - w) * joints[:, idx] + w * values
        if bow:
            joints[:, S.HIP_PITCH_I] -= w * bow
            tilt = np.array([math.cos(w * bow / 2), 0.0, math.sin(w * bow / 2), 0.0])
    obs[4:294] = joints.reshape(-1)
    obs[294:584] = sonic.motion.vel[frames].reshape(-1)
    inv = S.qconj(quat)
    rows = []
    for f in frames:
        ref = sonic.motion.quat[f] if tilt is None else S.qmul(sonic.motion.quat[f], tilt)
        r = S.rotmat(S.qmul(inv, S.qmul(sonic.apply, ref)))
        rows.append([r[0, 0], r[0, 1], r[1, 0], r[1, 1], r[2, 0], r[2, 1]])
    obs[601:661] = np.asarray(rows).reshape(-1)
    return obs


class TeleopConstantsTest(unittest.TestCase):
    def test_lower_body_indices_match_the_deploy(self):
        np.testing.assert_array_equal(S.LOWER, [0, 3, 6, 9, 13, 17, 1, 4, 7, 10, 14, 18])
        self.assertEqual([S.SDK_JOINTS[m] for m in range(12)], [S.SDK_JOINTS[S.M2I[i]] for i in S.LOWER])


@unittest.skipUnless(MODELS, "SONIC ONNX models not downloaded")
class SonicTeleopTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from controllers.mujoco_runtime import MujocoRuntime
        cls.rt = MujocoRuntime(agent_bridge=False, hands="inspire")
        for _ in range(50):
            cls.rt.step_once()
        cls.rt.policy.sonic_options = {"synchronous": True, "latency_frames": 4}
        cls.rt.select_controller("sonic")
        cls.sonic = cls.rt.policy.active
        cls.drive(150)                                               # stand 3 s in mode "g1"

    @classmethod
    def tearDownClass(cls):
        cls.rt.policy.stop_teleop()
        cls.rt.select_controller("rl")
        cls.rt.close()

    @classmethod
    def drive(cls, steps, each=None):
        rt = cls.rt
        zmin = 9.0
        for _ in range(steps):
            rt.policy.step([0.0, 0.0, 0.0])
            for _ in range(rt.decimation):
                mujoco.mj_step(rt.model, rt.data)
            rt.last_state = rt.policy.feedback.read_feedback()
            zmin = min(zmin, rt.last_state["base_position_m"][2])
            if each is not None:
                each()
        return zmin

    def quat(self):
        return S.qnormalize(np.asarray(self.rt.data.qpos[3:7], dtype=np.float64))

    def feet(self):
        """World positions (2, 3) of the two ankle-roll links."""
        m, d = self.rt.model, self.rt.data
        return np.array([d.xpos[m.body(n).id].copy() for n in ("left_ankle_roll_link", "right_ankle_roll_link")])

    def tearDown(self):
        self.rt.policy.stop_teleop()

    def test_1_mode_g1_input_unchanged(self):
        self.assertEqual(self.sonic.encoder_mode, S.ENC_G1)
        obs = self.sonic._encoder_obs(self.quat())
        np.testing.assert_array_equal(obs, reference_g1_obs(self.sonic, self.quat()))
        for a, b in TELEOP_FIELDS + [(0, 4)]:
            self.assertFalse(obs[a:b].any(), (a, b))

    def test_2_teleop_layout(self):
        self.rt.policy.start_teleop()
        q = self.quat()
        obs = self.sonic._encoder_obs(q)
        np.testing.assert_array_equal(obs[0:4], [1, 0, 0, 0])
        for a, b in G1_FIELDS + [(584, 595), (922, 1762)]:
            self.assertFalse(obs[a:b].any(), (a, b))
        g1 = reference_g1_obs(self.sonic, q)
        np.testing.assert_allclose(obs[595:601], g1[601:607])               # anchor = first of the 10 frames
        lower = g1[4:294].reshape(10, 29)[:, S.LOWER]
        np.testing.assert_allclose(obs[661:781], lower.reshape(-1))
        np.testing.assert_allclose(obs[781:901], g1[294:584].reshape(10, 29)[:, S.LOWER].reshape(-1))
        np.testing.assert_allclose(obs[901:910][6:], S.HEAD_LOCAL_POS, atol=1e-6)
        np.testing.assert_allclose(obs[910:922][8:], S.HEAD_LOCAL_QUAT, atol=1e-6)

    def test_3_targets_in_the_reference_root_frame(self):
        # Standing still, the reference root is the pelvis (up to tracking error): the wrist targets of
        # a holding start are the wrist points in the pelvis frame, and the official head constant is
        # close to the robot's own head point.
        rt = self.rt
        rt.policy.start_teleop()
        pos, quat = self.sonic.local_targets()
        p_world, q_world = self.sonic.three_points()
        pelvis = rt.model.body("pelvis").id
        R = rt.data.xmat[pelvis].reshape(3, 3)
        for i in range(2):
            np.testing.assert_allclose(pos[i], R.T @ (p_world[i] - rt.data.xpos[pelvis]), atol=0.03)
        self.assertLess(np.linalg.norm(pos[2] - R.T @ (p_world[2] - rt.data.xpos[pelvis])), 0.05)
        self.assertGreater(pos[0][1], pos[1][1])                            # left wrist is left (+y) of the right

    def test_4_holding_start_keeps_the_hands_still(self):
        # Goals = where the wrists are. With the outer loop the hands stay within ~1 cm (raw teleop
        # settles 2-4 cm off). The feet never lift; SONIC creeps ~1.7 cm in 10 s standing in "g1" too.
        rt = self.rt
        p0, _ = self.sonic.three_points()
        f0 = self.feet()
        rt.policy.start_teleop()
        self.assertEqual(self.sonic.encoder_mode, S.ENC_TELEOP)
        errs, lift = [], [0.0]

        def track():
            p, _ = self.sonic.three_points()
            errs.append(np.linalg.norm(p[:2] - p0[:2], axis=1))
            lift[0] = max(lift[0], float((self.feet()[:, 2] - f0[:, 2]).max()))
        zmin = self.drive(500, track)                                         # 10 s
        late = np.array(errs[250:])                                           # last 5 s
        self.assertGreater(zmin, 0.72)
        self.assertLess(late.mean(), 0.01, f"mean wrist error {late.mean(0) * 100} cm")
        self.assertLess(late.max(), 0.02, f"peak wrist error {late.max(0) * 100} cm")
        self.assertLess(lift[0], 0.005)                                       # no step
        self.assertLess(np.linalg.norm((self.feet() - f0)[:, :2], axis=1).max(), 0.03)
        self.assertLess(max(e for e, _ in self.sonic.hand_errors().values()), 0.02)
        self.assertEqual(rt.policy.step([0.0, 0.0, 0.0])["sonic_encoder_mode"], S.ENC_TELEOP)

    def test_5_switch_guarded_and_reset_leaves_teleop(self):
        rt = self.rt
        rt.policy.start_teleop()
        self.assertTrue(rt.policy.teleop_active)
        self.assertIn("gắp", rt.policy.switch_blocker())
        with self.assertRaises(ValueError):
            rt.policy.select("rl")
        self.sonic.reset()
        self.assertFalse(rt.policy.teleop_active)
        self.assertEqual(self.sonic.encoder_mode, S.ENC_G1)
        self.drive(100)

    def test_6_targets_only_in_teleop(self):
        with self.assertRaises(ValueError):
            self.rt.policy.set_hand_target("right", np.zeros(3), np.array([1.0, 0, 0, 0]))

    def test_7_wrist_follows_the_commanded_direction(self):
        # Raw teleop (no loop): a 6 cm goal step forward / left / up moves the right wrist point that
        # way (measured gain 0.6-0.7). Not down: standing, the arm already hangs near full reach.
        rt = self.rt
        rt.policy.start_teleop(correction=False)
        self.drive(100)
        pelvis = rt.model.body("pelvis").id
        R = rt.data.xmat[pelvis].reshape(3, 3).copy()
        p, q = self.sonic.three_points()
        p_start, q_start = p[1].copy(), q[1].copy()
        for axis in ([1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]):
            axis = np.asarray(axis)
            rt.policy.set_hand_target("right", p_start + R @ (0.06 * axis), q_start)
            self.drive(100)
            moved = R.T @ (self.sonic.three_points()[0][1] - p_start)
            self.assertGreater(moved @ axis / 0.06, 0.4, f"axis {axis}: moved {moved * 100} cm")
            rt.policy.set_hand_target("right", p_start, q_start)
            self.drive(100)


class TeleopNeedsSonicTest(unittest.TestCase):
    def test_rl_refuses_teleop(self):
        from controllers.locomotion_switch import LocomotionSwitch

        class Rt:
            model = data = None
        sw = LocomotionSwitch.__new__(LocomotionSwitch)
        sw.backends = {"rl": object()}
        sw.active_name = "rl"
        self.assertFalse(sw.teleop_active)
        with self.assertRaises(ValueError):
            sw.start_teleop()
        sw.stop_teleop()                                                    # no SONIC loaded: no-op


if __name__ == "__main__":
    unittest.main()
