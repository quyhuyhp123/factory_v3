"""Display-only camera stabilisation for the walking robot (like a gimbal).

Walking makes the torso weave: the head camera turned ±2° (RL) to ±4° (SONIC, up to 26°
peak to peak), rolled ±1.5° and swayed ~10 cm sideways at 0.4-0.9 Hz, and the viewer's
follow camera (aimed from the pelvis) swung with it. `PoseSmoother` passes heading and
position through two first-order low-pass stages (time constant `tau`), and adds the
filter's lag back along the smoothed heading only (2 * tau * speed), so the view does not
trail the robot on straights while the sideways weave stays filtered. (A more slowly
smoothed direction for that term wobbles less on paper but lagged in the turns: 22 cm off
the robot instead of 12 cm, and more sideways jerk on the recorded trips.) Measured on the trip to
Meeting room 2 at 0.8 m/s, tau 0.3 s: sideways jerk 1.7 -> 0.16 m/s^2, turning jerk
311 -> 17 deg/s^2 (RL head camera); along the path the view stays within ~1 cm of the
robot on average (95 % within 3-5 cm).

Only what is shown on screen uses this: navigation reads the real camera.
"""
import math

import numpy as np

SMOOTHING_TAU_S = 0.3


def _wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class PoseSmoother:
    """Smoothed position (3,) and angles (heading first, e.g. (yaw, pitch)) of a moving pose."""

    def __init__(self, tau=SMOOTHING_TAU_S, reset_jump_m=1.0, reset_gap_s=1.0):
        self.tau = float(tau)
        self.reset_jump_m = float(reset_jump_m)
        self.reset_gap_s = float(reset_gap_s)
        self._state = None
        self._out = None

    def reset(self):
        self._state = None
        self._out = None

    def update(self, position, angles, dt):
        """Feed the raw pose after `dt` seconds of simulation; returns (position, angles).
        dt == 0 (paused) holds the view; a jump (reset, teleport) or a long gap restarts it."""
        p = np.asarray(position, dtype=float)
        angles = np.asarray(angles, dtype=float)
        s = self._state
        if s is not None and dt <= 0.0:
            return self._out
        if s is None or dt > self.reset_gap_s or np.linalg.norm(p[:2] - s["raw"][:2]) > self.reset_jump_m:
            self._state = {"raw": p.copy(), "p1": p.copy(), "p2": p.copy(),
                           "v1": np.zeros(3), "v2": np.zeros(3), "a1": angles.copy(), "a2": angles.copy()}
            self._out = (p.copy(), angles.copy())
            return self._out
        a = 1.0 - math.exp(-dt / self.tau)
        unwrapped = s["a1"] + np.array([_wrap(x) for x in angles - s["a1"]])
        s["a1"] += a * (unwrapped - s["a1"])
        s["a2"] += a * (s["a1"] - s["a2"])
        s["v1"] += a * ((p - s["raw"]) / dt - s["v1"])
        s["v2"] += a * (s["v1"] - s["v2"])
        s["raw"] = p.copy()
        s["p1"] += a * (p - s["p1"])
        s["p2"] += a * (s["p1"] - s["p2"])
        heading = np.array([math.cos(s["a2"][0]), math.sin(s["a2"][0]), 0.0])
        out = s["p2"] + 2.0 * self.tau * float(s["v2"] @ heading) * heading
        self._out = (out, s["a2"].copy())
        return self._out


def level_camera_axes(yaw, pitch):
    """Rotation (columns: right, up, back) of a camera looking along yaw / pitch with a level
    horizon (no roll); the same convention as MuJoCo's cam_xmat (looks along -z)."""
    forward = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch)])
    right = np.cross(forward, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    return np.column_stack([right, up, -forward])
