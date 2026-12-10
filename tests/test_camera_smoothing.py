"""Display-only camera stabilisation: the gait weave is filtered out of the panel's head
camera view and the viewer's follow camera, without the view trailing the robot."""
import math
import types
import unittest

import numpy as np

from controllers.camera_smoothing import PoseSmoother, level_camera_axes
from controllers.mujoco_runtime import MujocoRuntime


def jerk(series, dt, k=5):
    """RMS second difference over k samples: how hard the view swings."""
    s = np.asarray(series, dtype=float)
    return float(np.sqrt(np.mean(((s[2 * k:] - 2 * s[k:-k] + s[:-2 * k]) / (k * dt) ** 2) ** 2)))


class PoseSmootherTest(unittest.TestCase):
    def walk(self, seconds=8.0, dt=0.02, speed=0.8):
        t = np.arange(0.0, seconds, dt)
        # Torso weave per stride (0.8 Hz) and a smaller jolt per step (1.8 Hz), as measured.
        sway = 0.05 * np.sin(2 * np.pi * 0.8 * t) + 0.01 * np.sin(2 * np.pi * 1.8 * t)
        yaw = 0.05 * np.sin(2 * np.pi * 0.8 * t + 1.0) + 0.015 * np.sin(2 * np.pi * 1.8 * t)
        pos = np.column_stack([speed * t, sway, np.full_like(t, 1.2)])
        smoother = PoseSmoother(0.3)
        out = [smoother.update(p, (a,), dt) for p, a in zip(pos, yaw)]
        return t, pos, yaw, np.array([o[0] for o in out]), np.array([o[1][0] for o in out])

    def test_gait_weave_is_filtered(self):
        t, pos, yaw, spos, syaw = self.walk()
        settled = t > 3.0
        # Two 0.3 s stages pass 30 % of the 0.8 Hz weave and 8 % of the 1.8 Hz jolt (sideways: + a
        # little from the lag compensation along the wobbling heading); the jerk, which reads as
        # shaking and comes mostly from the jolts, drops far more than the swing.
        self.assertLess(np.ptp(spos[settled, 1]), 0.45 * np.ptp(pos[settled, 1]))
        self.assertLess(np.ptp(syaw[settled]), 0.35 * np.ptp(yaw[settled]))
        self.assertLess(jerk(spos[settled, 1], 0.02), 0.35 * jerk(pos[settled, 1], 0.02))
        self.assertLess(jerk(syaw[settled], 0.02), 0.25 * jerk(yaw[settled], 0.02))

    def test_view_keeps_up_with_the_robot(self):
        t, pos, _, spos, _ = self.walk()
        settled = t > 3.0
        self.assertLess(np.abs(spos[settled, 0] - pos[settled, 0]).max(), 0.03)   # lag added back along the path

    def test_pause_holds_and_teleport_restarts(self):
        s = PoseSmoother(0.3)
        s.update([0, 0, 0], (0.0,), 0.02)
        moved = s.update([0.02, 0, 0], (0.1,), 0.02)
        held = s.update([0.5, 0, 0], (0.5,), 0.0)                       # paused: nothing moves on screen
        self.assertTrue(np.allclose(held[0], moved[0]) and np.allclose(held[1], moved[1]))
        jumped = s.update([5.0, 3.0, 0.0], (1.0,), 0.02)                # reset / relocalised: follow at once
        self.assertTrue(np.allclose(jumped[0], [5.0, 3.0, 0.0]) and np.isclose(jumped[1][0], 1.0))

    def test_heading_wraps_around(self):
        s = PoseSmoother(0.3)
        for i in range(100):
            _, (yaw,) = s.update([0, 0, 0], (math.pi - 0.01 if i % 2 else -math.pi + 0.01,), 0.02)
        self.assertAlmostEqual(abs(math.remainder(yaw, 2 * math.pi)), math.pi, delta=0.02)

    def test_level_camera(self):
        R = level_camera_axes(0.7, -0.17)
        self.assertTrue(np.allclose(R.T @ R, np.eye(3)))
        self.assertAlmostEqual(np.linalg.det(R), 1.0)
        self.assertAlmostEqual(R[2, 0], 0.0)                              # right axis horizontal: no roll
        forward = -R[:, 2]
        self.assertAlmostEqual(math.atan2(forward[1], forward[0]), 0.7)
        self.assertAlmostEqual(math.asin(forward[2]), -0.17)


class RuntimeCameraTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rt = MujocoRuntime(agent_bridge=False)
        for _ in range(15):
            cls.rt.step_once()

    @classmethod
    def tearDownClass(cls):
        cls.rt.close()

    def test_detection_boxes_follow_the_stabilised_view(self):
        det = self.rt.patrol.detector
        cam = det.camera
        det._scan_pose = cam.pose()
        det.detections = [{"label": "person", "confidence": 0.95, "bbox_xyxy": [180, 60, 240, 200], "depth_m": 3.0}]
        p, R = det._scan_pose
        same = det._boxes_in_view((p, R))
        self.assertTrue(np.allclose(same[0]["bbox_xyxy"], [180, 60, 240, 200], atol=1))
        turn = math.radians(5.0)                                          # view turned 5° to the left
        rot = np.array([[math.cos(turn), -math.sin(turn), 0], [math.sin(turn), math.cos(turn), 0], [0, 0, 1]])
        moved = det._boxes_in_view((p, rot @ R))[0]["bbox_xyxy"]
        shift = cam.f * math.tan(turn)                                    # objects move right in the image
        self.assertAlmostEqual((moved[0] + moved[2]) / 2 - 210, shift, delta=4)

    def test_follow_camera_swings_less_than_the_robot(self):
        rt = self.rt
        rt.patrol.selector.select("MANUAL")
        rt.camera_mode = "follow"
        viewer = types.SimpleNamespace(cam=types.SimpleNamespace(lookat=np.zeros(3), distance=0.0, elevation=0.0, azimuth=0.0))
        azimuth, heading = [], []
        for _ in range(300):
            rt.keys.pulse(0.6, 0.0, 0.0, "test")
            rt.step_once()
            rt._update_viewer_camera(viewer)
            azimuth.append(math.radians(viewer.cam.azimuth - 180.0))
            w, x, y, z = rt.last_state["base_orientation_wxyz"]
            heading.append(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        rt.camera_mode = "free"
        self.assertFalse(rt.fault)
        settled = slice(100, None)
        self.assertLess(jerk(np.unwrap(azimuth)[settled], rt.control_dt), 0.35 * jerk(np.unwrap(heading)[settled], rt.control_dt))


if __name__ == "__main__":
    unittest.main()
