"""Locomotion switch: the single owner of the G1 joint targets in MuJoCo.

The runtime, navigation and agent keep calling ``runtime.policy`` (step / reset / default /
feedback / command limits). This switch routes those calls to the backend selected in the
control panel:

    "rl"    -> RL Locomotion: Unitree Mjlab velocity policy (controllers/g1_mjlab_locomotion.py)
    "sonic" -> SONIC: NVIDIA GEAR-SONIC planner + encoder + decoder (controllers/sonic_locomotion.py)

Both backends take the same body-frame velocity command [vx, vy, yaw_rate] and write position
targets to the same MuJoCo actuators. Each backend owns its PD gains: switching swaps the
actuator gains and resets the new backend's history, so nothing of one controller leaks
into the other. A request is never silently replaced by the other controller: if SONIC can't
be loaded, the switch reports why and RL stays active.
"""
import math

import numpy as np

from controllers.controller_interface import ControllerUnavailable

BACKENDS = {"rl": "RL Locomotion", "sonic": "SONIC"}


class ActuatorGains:
    """Read / write the per-joint actuator model of each controller: kp, kd of the MuJoCo <position>
    actuators (gainprm[0]=kp, biasprm=[0,-kp,-kd]), force limits and rotor armature."""

    def __init__(self, model, act_ids, dof_ids):
        self.model = model
        self.act_ids = list(act_ids)
        self.dof_ids = list(dof_ids)

    def read_armature(self):
        return np.array([self.model.dof_armature[d] for d in self.dof_ids], dtype=np.float64)

    def write_armature(self, values):
        for d, v in zip(self.dof_ids, values):
            self.model.dof_armature[d] = v

    def read(self):
        m = self.model
        return (np.array([m.actuator_gainprm[a, 0] for a in self.act_ids], dtype=np.float64),
                np.array([-m.actuator_biasprm[a, 2] for a in self.act_ids], dtype=np.float64))

    def write(self, kp, kd):
        m = self.model
        for a, p, d in zip(self.act_ids, kp, kd):
            m.actuator_gainprm[a, 0] = p
            m.actuator_biasprm[a, 1] = -p
            m.actuator_biasprm[a, 2] = -d

    def read_force_limits(self):
        return np.array([self.model.actuator_forcerange[a, 1] for a in self.act_ids], dtype=np.float64)

    def write_force_limits(self, limits):
        for a, f in zip(self.act_ids, limits):
            self.model.actuator_forcerange[a] = (-f, f)


class LocomotionSwitch:
    def __init__(self, runtime, rl_policy):
        self.runtime = runtime
        self.backends = {"rl": rl_policy}
        self.active_name = "rl"
        self.gains = ActuatorGains(runtime.model, runtime.articulation.act_ids, runtime.articulation.qvel_adr)
        rl_policy.pd_gains = self.gains.read()      # gains from the MJCF scene (Mjlab deploy)
        rl_policy.force_limits = self.gains.read_force_limits()
        rl_policy.armature = self.gains.read_armature()
        self.last_error = ""
        self.sonic_options = {}                     # e.g. {"synchronous": True, "latency_frames": 4} in tests

    # ----------------------------------------------------- what the runtime uses
    @property
    def active(self):
        return self.backends[self.active_name]

    @property
    def active_label(self):
        return BACKENDS[self.active_name]

    @property
    def default(self):
        return self.active.default

    @property
    def feedback(self):
        return self.backends["rl"].feedback          # same articulation for every backend

    @property
    def command_low(self):
        return self.backends["rl"].command_low       # navigation limits stay those already verified

    @property
    def command_high(self):
        return self.backends["rl"].command_high

    @property
    def velocity_window_steps(self):
        """Samples (50 Hz) navigation averages the measured velocity over: about one stride, so
        gait sway is not projected as drift toward a wall. RL keeps the original 0.6 s."""
        return int(getattr(self.active, "velocity_window_steps", 30))

    @property
    def escape_sidestep(self):
        """Back out of a tight spot sideways instead of turning in place first (SONIC)."""
        return bool(getattr(self.active, "escape_sidestep", False))

    def _grasp(self):
        """The active controller's own grasp (runtime.grasps), or None."""
        return (getattr(self.runtime, "grasps", None) or {}).get(self.active_name)

    @property
    def escape_clearance_m(self):
        """Body clearance from which navigation backs out of a tight spot by itself (RL: 10 cm); the grasp may
        ask for less while it holds something (RlBottleGrasp.escape_clearance_m)."""
        own = float(getattr(self.active, "escape_clearance_m", 0.10))
        held = getattr(self._grasp(), "escape_clearance_m", None)
        return min(own, float(held)) if isinstance(held, (int, float)) else own

    @property
    def averaged_speed_envelope(self):
        """Judge the over-speed envelope on the stride-averaged speed (SONIC); RL keeps the instantaneous one."""
        return bool(getattr(self.active, "averaged_speed_envelope", False))

    @property
    def lane_extra_m(self):
        """Extra keep-right wall gap the active controller needs for its step sway; the grasp may ask for more
        while it holds something (RlBottleGrasp.lane_extra_m)."""
        own = float(getattr(self.active, "lane_extra_m", 0.0))
        held = getattr(self._grasp(), "lane_extra_m", None)
        return max(own, float(held)) if isinstance(held, (int, float)) else own

    @property
    def uses_gesture_mask(self):
        """The waist-bow trick shifts the RL policy's observation; other backends skip it."""
        return self.active_name == "rl"

    def reset(self):
        return self.active.reset()

    def step(self, command):
        return self.active.step(command)

    def set_gesture(self, targets, weight):
        """Greeting gesture for backends that track it in their reference (SONIC); RL uses the mask."""
        fn = getattr(self.active, "set_gesture", None)
        if fn is not None:
            fn(targets, weight)

    # ----------------------------------------------------- SONIC teleop (picking things up)
    @property
    def teleop_active(self):
        """SONIC is in encoder mode "teleop" (hands driven by 3-point targets)."""
        return getattr(self.backends.get("sonic"), "teleop", None) is not None and self.active_name == "sonic"

    def start_teleop(self, correction=True, bias=None):
        """SONIC encoder mode "teleop" with the hands holding where they are. Only with SONIC active."""
        if self.active_name != "sonic":
            raise ValueError("Chế độ gắp (teleop) chỉ có với SONIC: chuyển sang SONIC trước.")
        if bias is None:
            self.active.start_teleop(correction=correction)
        else:
            self.active.start_teleop(correction=correction, bias=bias)

    def teleop_bias(self):
        """SONIC's teleop correction now (see SonicLocomotion.teleop_bias), or None."""
        return self.active.teleop_bias() if self.teleop_active else None

    def set_hand_target(self, side, position, orientation):
        if not self.teleop_active:
            raise ValueError("SONIC chưa ở chế độ gắp (teleop).")
        self.active.set_hand_target(side, position, orientation)

    def stop_teleop(self):
        """Back to SONIC mode "g1" (no-op when not in teleop)."""
        sonic = self.backends.get("sonic")
        if sonic is not None:
            sonic.stop_teleop()

    @property
    def coarse_stance(self):
        """The active controller cannot stop within a few cm (RL): any stance with the target in reach will do."""
        return bool(getattr(self.active, "coarse_stance", False))

    @property
    def min_back_speed_m_s(self):
        """Slowest backward walking command the active controller still steps on (0: no limit of its own)."""
        return float(getattr(self.active, "min_back_speed_m_s", 0.0))

    @property
    def stop_lead_s(self):
        """How long the active controller keeps moving after a zero command (RL stops within ~0)."""
        return float(getattr(self.active, "stop_lead_s", 0.0))

    # ----------------------------------------------------------------- switching
    def switch_blocker(self):
        """Reason the robot can't change controller now, or '' when it can."""
        rt = self.runtime
        if rt.fault:
            return "Robot đang lỗi (FAULT): bấm Reset trước khi đổi bộ điều khiển."
        if getattr(getattr(rt, "fetch", None), "active", False) is True:
            return "Robot đang mang đồ: dừng việc mang đồ rồi đổi bộ điều khiển."
        nav = getattr(rt, "patrol", None)
        if nav is not None and nav.mode != "MANUAL" and nav.scheduler.state not in ("IDLE", "STOPPED", "ARRIVED"):
            return "Robot đang tự di chuyển: bấm STOP rồi đổi bộ điều khiển."
        if getattr(getattr(rt, "greeting", None), "active", False):
            return "Robot đang cúi chào: chờ xong rồi đổi bộ điều khiển."
        if self.teleop_active or getattr(getattr(rt, "grasp", None), "active", False) is True:
            return "Robot đang gắp/đặt đồ: kết thúc gắp rồi đổi bộ điều khiển."
        if isinstance(getattr(getattr(rt, "grasp", None), "holding", None), dict):
            return "Robot đang cầm đồ: đặt xuống rồi mới đổi bộ điều khiển."
        if getattr(getattr(rt, "grasp", None), "giving", False) is True:
            return "Robot đang đưa đồ cho người nhận: chờ xong rồi đổi bộ điều khiển."
        v = rt.last_state["base_linear_velocity_world_m_s"]
        if math.hypot(v[0], v[1]) > 0.10 or any(abs(c) > 1e-6 for c in rt.keys.current()):
            return "Robot còn đang đi: thả phím / chờ robot đứng yên rồi đổi bộ điều khiển."
        return ""

    def _load(self, name):
        if name in self.backends:
            return self.backends[name]
        if name == "sonic":
            from controllers.sonic_locomotion import SonicLocomotion
            backend = SonicLocomotion(self.runtime.articulation, self.runtime.model, self.runtime.data,
                                      self.backends["rl"].feedback, **self.sonic_options)
        else:
            raise ValueError(f"Bộ điều khiển không hợp lệ: {name}")
        self.backends[name] = backend
        return backend

    def select(self, name):
        """Switch controller; returns a Vietnamese status line. Raises ValueError when refused."""
        if name not in BACKENDS:
            raise ValueError(f"Bộ điều khiển không hợp lệ: {name}")
        if name == self.active_name:
            return f"Đang dùng {BACKENDS[name]}."
        blocker = self.switch_blocker()
        if blocker:
            raise ValueError(blocker)
        try:
            backend = self._load(name)
        except (ControllerUnavailable, FileNotFoundError, ImportError, ValueError) as exc:
            self.last_error = str(exc)
            raise ValueError(f"Không bật được {BACKENDS[name]}: {exc}. Vẫn dùng {self.active_label}.") from None
        self.gains.write(*backend.pd_gains)
        self.gains.write_force_limits(backend.force_limits)
        self.gains.write_armature(backend.armature)
        # Hold the current pose while the new controller's history starts up.
        q = np.asarray(self.runtime.data.qpos[self.runtime.articulation.qpos_adr], dtype=np.float64)
        for a, value in zip(self.runtime.articulation.act_ids, q):
            self.runtime.data.ctrl[a] = value
        backend.reset()
        self.active_name = name
        self.last_error = ""
        return f"Đã chuyển sang {BACKENDS[name]}."
