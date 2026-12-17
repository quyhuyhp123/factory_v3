"""SONIC (NVIDIA GEAR-SONIC) locomotion for the Unitree G1 in MuJoCo.

Velocity command [vx, vy, yaw_rate] (body frame) -> kinematic planner -> 50 Hz motion
reference -> encoder (mode "g1") -> 64-D token -> decoder with 10-frame proprioceptive
history -> 29 joint position targets with SONIC's own PD gains.

Encoder mode "teleop" (1), for picking things up (configs/manipulation.json): the encoder reads
only the lower body of the reference plus 3 target points (left / right wrist, head) in the frame
of the reference root, and the decoder places the arms itself. Entered with start_teleop() (the
hands hold where they are), left with stop_teleop() or reset(); mode "g1" is untouched by it.
Layout and conventions: docs/sonic_teleop_doi_chieu.md.

Re-implemented from the C++ deploy of NVlabs/GR00T-WholeBodyControl at commit
1e1ec4f5f27e6c3e03048f693bd7c60cce04afda (gear_sonic_deploy/src/g1/g1_deploy_onnx_ref):
  policy_parameters.hpp        gains, default pose, action scale, joint index maps
  g1_deploy_onnx_ref.cpp       encoder/decoder observation layout, action -> target,
                               plan blending, replan triggers, heading alignment
  localmotion_kplanner.hpp     30 Hz planner output -> 50 Hz reference, replan context
  state_logger.cpp             decoder history order and reset padding
Model files: checkpoints/sonic/*.onnx (scripts/download_sonic.py, hashes in provenance.json).

Differences from the official deploy, kept deliberately small:
  - The planner runs in a worker thread and is swapped in when ready (official: 10 Hz thread).
  - No 3 s startup ramp: the switch happens from a standing robot, and the first plan starts
    from the measured joint angles.
  - The idle end-of-plan lower-body adaptation is not ported.
"""
import json
import math
import time
from collections import deque
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL_DIR = ROOT / "checkpoints/sonic"

# MuJoCo / SDK motor order (as controllers/g1 configs and the MJCF actuators).
SDK_JOINTS = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
    "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint",
    "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_joint",
    "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint", "right_elbow_joint",
    "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
]
# isaac[i] = mj[M2I[i]] ; mj[m] = isaac[I2M[m]]   (policy_parameters.hpp:100-104)
M2I = np.array([0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10, 16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28])
I2M = np.array([0, 3, 6, 9, 13, 17, 1, 4, 7, 10, 14, 18, 2, 5, 8, 11, 15, 19, 21, 23, 25, 27, 12, 16, 20, 22, 24, 26, 28])

# policy_parameters.hpp:40-65 and 109-240 (MuJoCo order).
_W = 10 * 2.0 * 3.1415926535
_ARM = {"5020": 0.003609725, "7520_14": 0.010177520, "7520_22": 0.025101925, "4010": 0.00425}
_EFFORT = {"5020": 25.0, "7520_14": 88.0, "7520_22": 139.0, "4010": 5.0}
_LEG = ["7520_22", "7520_22", "7520_14", "7520_22", "5020", "5020"]
_ARMS = ["5020"] * 5 + ["4010", "4010"]
MOTORS = _LEG + _LEG + ["7520_14", "5020", "5020"] + _ARMS + _ARMS
DOUBLED = {4, 5, 10, 11, 13, 14}            # ankles, waist roll / pitch: 2x stiffness and damping
KP = np.array([_ARM[t] * _W ** 2 * (2.0 if m in DOUBLED else 1.0) for m, t in enumerate(MOTORS)])
KD = np.array([2.0 * 2.0 * _ARM[t] * _W * (2.0 if m in DOUBLED else 1.0) for m, t in enumerate(MOTORS)])
ACTION_SCALE = np.array([0.25 * _EFFORT[t] / (_ARM[t] * _W ** 2) for t in MOTORS])
DEFAULT = np.array([-0.312, 0, 0, 0.669, -0.363, 0, -0.312, 0, 0, 0.669, -0.363, 0, 0, 0, 0,
                    0.2, 0.2, 0, 0.6, 0, 0, 0, 0.2, -0.2, 0, 0.6, 0, 0, 0])
# Training armature (g1.py): ankles and waist roll / pitch use 2x the 5020 value.
ARMATURE = np.array([_ARM[t] * (2.0 if m in DOUBLED else 1.0) for m, t in enumerate(MOTORS)])
# Training effort limits (gear_sonic/envs/manager_env/robots/g1.py): hip yaw 88, hip roll/pitch 139,
# knee 139, ankle 50, waist yaw 88, waist roll/pitch 50, arms 25, wrist pitch/yaw 5.
FORCE_LIMIT = np.array([139, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + ([25] * 5 + [5, 5]) * 2, dtype=float)

LANE_EXTRA_M = 0.06            # SONIC's pelvis sways ~19 cm p2p vs ~10 cm for RL: keep further off the wall
STOP_LEAD_S = 0.4              # SONIC still travels ~0.4 s x speed after a stop command (measured 7-16 cm)
VELOCITY_WINDOW_STEPS = 60     # navigation averages measured velocity over ~one SONIC stride (1.2 s)
CONTROL_DT = 0.02               # 50 Hz policy step
PLANNER_HZ, REF_HZ = 30.0, 50.0
MODE_IDLE, MODE_SLOW_WALK, MODE_WALK = 0, 1, 2
INIT_ROOT_Z = 0.788740
TOKENS = np.array([[0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0]], np.int64)   # 36-44 planner frames
LOOK_AHEAD = 2                 # gen_frame = current_frame + 2
BLEND_FRAMES = 8
HISTORY = 10
FACING_MAX_LEAD = 0.8          # rad: most the facing target may lead the body (planner turns ~in proportion)
REPLAN_MOVING_S = 1.0          # timer replan while moving
REPLAN_MIN_S = 0.1             # planner thread rate (10 Hz)
REPLAN_STEER_S = 0.3           # small steering changes while walking replan at most this often
FACING_HOLD_RAD = 0.15         # heading-hold band without a yaw command: wider than the step yaw sway
FACING_LEAD_S = 1.0            # extra lead allowed per rad/s of commanded yaw rate
STEER_BODY_FRAME = True
MOVE_REPLAN = 0.07             # change of the unit movement direction (~4 deg) that triggers a replan
TURN_MIN_RATE = 0.1            # rad/s: a real turn-in-place request (navigation's floor is 0.15)
TURN_MIN_LEAD = 0.25           # rad: smallest facing step the planner reliably executes in place
FACING_RATE_SMOOTHED = 1       # integrate the low-passed yaw-rate command into the facing target
FACING_RATE_DEADBAND = 0.1     # rad/s: smaller (sway-driven) navigation heading nudges leave the target alone
IDLE_HOLD_S = 0.3              # near-zero (not exactly zero) commands keep walking this long before idling
HEADING_WINDOW_S = 1.0         # ~one stride: window of the heading trend fit
YAW_RATE_SMOOTH_S = 0.3        # low-pass of the yaw-rate command for the "turning" decision
TURNING_RAD_S = 0.25           # above this yaw rate the robot is really turning: replan at 10 Hz
FACING_REPLAN_RAD = 0.05       # heading-target change that triggers a replan
SLOW_WALK_RANGE = (0.2, 0.8)   # m/s, as the official gamepad / keyboard handlers clamp slowWalk
# Measured sim2sim gap in this MuJoCo scene (Unitree mjlab G1 model, not NVIDIA's): at low speed the
# robot walks about 0.11 m/s slower than the planner reference (reference 0.21 -> robot 0.09,
# 0.37 -> 0.26 m/s), so the requested planner speed is raised by this offset there.
SPEED_OFFSET = 0.11
# From ~0.5 m/s on the gap closes and turns over (straight corridor, stride-averaged, Inspire hands:
# reference 0.51 -> 0.50, 0.61 -> 0.65, 0.71 -> 0.78, 0.81 -> 0.84, 1.01 -> 1.14 m/s). A constant
# +0.11 made the robot overshoot there (0.6 -> 0.71-0.78, 1.0 -> 1.05-1.15 m/s, stride peaks up to
# 1.31 m/s next to the 1.3 m/s envelope), and the overspeed trim below, always fighting that offset,
# made the walk surge 0.54 <-> 1.10 m/s on a straight corridor at 0.8 m/s.
# Following a navigation path (steering, replans) it walks ~0.05 m/s slower than on a straight
# corridor, hence +0.05 in the middle; at 1.0 m/s any offset lets the walk run away (1.40 m/s peaks).
# Offset per commanded speed (m/s -> m/s), linear in between, constant beyond the ends. Measured with
# it, stride-averaged mean: straight corridor (Inspire / rubber hands) 0.6 -> 0.63 / 0.70,
# 0.8 -> 0.84 / 0.81, 1.0 -> 1.02 / 1.00 m/s; cruising on navigation trips 0.6 -> 0.63,
# 0.8 -> 0.79, 1.0 -> 0.92 m/s (constant +0.11: 0.66, 0.84, 1.04).
SPEED_OFFSET_TABLE = ((0.30, SPEED_OFFSET), (0.50, 0.05), (0.85, 0.05), (1.00, 0.0))


def speed_offset(speed):
    """Planner reference minus commanded speed that makes the robot walk at `speed`."""
    xs, ys = zip(*SPEED_OFFSET_TABLE)
    return float(np.interp(speed, xs, ys))


# Overspeed trim (safety net): with heavier arms (Inspire hands, +0.7 kg each) and the constant offset
# SONIC's walk ran away above ~1 m/s (stride-averaged 1.3+ m/s for a 1.0 m/s command, body dipping). When the robot's
# stride-averaged speed exceeds the command, the requested planner speed is lowered by the excess
# (never raised). Same averaging window as navigation's velocity envelope (~one stride).
# The trim follows the excess slowly: the stride average lags ~0.6 s, and a fast, strong trim
# made the walk surge and crawl in turn on straight corridors (0.4 <-> 0.9 m/s every ~5 s).
SPEED_TRIM_GAIN = 1.0
SPEED_TRIM_DEADBAND = 0.05     # m/s above the command before trimming
SPEED_TRIM_MAX = 0.4           # m/s, largest reduction of the requested speed
SPEED_TRIM_TAU_S = 1.5         # s, time constant of the trim

# ------------------------------------------------------------------ teleop (encoder mode 1)
ENC_G1, ENC_TELEOP = 0, 1
LOWER = I2M[:12]               # policy_parameters.hpp lower-body indices {0,3,6,9,13,17,1,4,7,10,14,18}
# The 3 points (training motion.yaml): link, offset in the link frame. Order: left wrist, right wrist, head.
VR3_LINKS = ("left_wrist_yaw_link", "right_wrist_yaw_link", "torso_link")
VR3_OFFSETS = np.array([[0.18, -0.025, 0.0], [0.18, 0.025, 0.0], [0.0, 0.0, 0.35]])
HAND_SIDES = ("left", "right")
# Head point without a VR headset (ros2_input_handler.hpp): upright torso, ~4.6 deg forward.
HEAD_LOCAL_POS = np.array([0.0241, -0.0081, 0.4028])
HEAD_LOCAL_QUAT = np.array([0.9991, 0.011, 0.0402, -0.0002])
# Outer correction loop on the measured wrist points. Raw teleop holds the hands steadily but 2-4 cm /
# ~9 deg away from where it is asked to (standing, Inspire hands; rubber hands: the other way), so the
# commanded target is goal + bias, with the bias integrating the measured error. It only integrates
# while the goal moves slower than TELEOP_GATE_SPEED (during a move the error is mostly lag). Measured
# holding still for 10 s: mean error 0.7 cm, peaks ~1.3 cm; higher gains chase the arm's lag and
# fluctuate more, lower ones are slower without being calmer. SONIC standing in "g1" sways ~0.4 cm.
TELEOP_KI = 1.0                 # 1/s
TELEOP_GATE_SPEED = 0.05        # m/s
TELEOP_BIAS_MAX_M = 0.10
TELEOP_BIAS_MAX_RAD = math.radians(30.0)


# ------------------------------------------------------------------ quaternion helpers (wxyz)
def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def qconj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qnormalize(q):
    n = np.linalg.norm(q)
    return q / n if n > 1e-12 else np.array([1.0, 0, 0, 0])


def heading(q):
    return qnormalize(np.array([q[0], 0.0, 0.0, q[3]]))


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def rotate(q, v):
    """Rotate vector v by quaternion q (math_utils quat_rotate_d; zero q gives the deploy's quirk)."""
    w, x, y, z = q
    u = np.array([x, y, z])
    v = np.asarray(v, dtype=float)
    return v * (2 * w * w - 1) + np.cross(u, v) * 2 * w + u * 2 * np.dot(u, v)


def rotmat(q):
    w, x, y, z = qnormalize(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rotvec(q):
    """Rotation vector (axis * angle, rad) of a wxyz quaternion, shortest way round."""
    q = qnormalize(np.asarray(q, dtype=np.float64))
    if q[0] < 0:
        q = -q
    s = float(np.linalg.norm(q[1:]))
    return np.zeros(3) if s < 1e-12 else q[1:] / s * 2.0 * math.atan2(s, q[0])


def quat_from_rotvec(v):
    a = float(np.linalg.norm(v))
    if a < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    return np.concatenate([[math.cos(a / 2)], math.sin(a / 2) * np.asarray(v, dtype=np.float64) / a])


def slerp(a, b, t):
    a, b = qnormalize(a), qnormalize(b)
    d = float(np.dot(a, b))
    if d < 0:
        b, d = -b, -d
    if d > 0.9995:
        return qnormalize(a + t * (b - a))
    th = math.acos(d)
    return (math.sin((1 - t) * th) * a + math.sin(t * th) * b) / math.sin(th)


# ------------------------------------------------------------------ motion reference (50 Hz)
class Motion:
    """Root position (T,3), root quaternion wxyz (T,4), joints and joint velocities (T,29) IsaacLab order."""

    def __init__(self, pos, quat, joints, vel):
        self.pos, self.quat, self.joints, self.vel = pos, quat, joints, vel

    def __len__(self):
        return len(self.pos)

    @classmethod
    def from_planner(cls, qpos, n):
        """localmotion_kplanner.hpp:395-519 — 30 Hz planner qpos -> 50 Hz reference."""
        qpos = np.asarray(qpos, dtype=np.float64)[:n]
        frames = max(2, int(math.floor(n / PLANNER_HZ * REF_HZ)))
        pos = np.zeros((frames, 3)); quat = np.zeros((frames, 4)); joints = np.zeros((frames, 29))
        for f in range(frames):
            f30 = f / REF_HZ * PLANNER_HZ
            f0 = min(int(math.floor(f30)), n - 1); f1 = min(f0 + 1, n - 1); a = f30 - f0
            pos[f] = (1 - a) * qpos[f0, :3] + a * qpos[f1, :3]
            quat[f] = slerp(qpos[f0, 3:7], qpos[f1, 3:7], a)
            jm = (1 - a) * qpos[f0, 7:] + a * qpos[f1, 7:]
            joints[f] = jm[M2I]
        return cls(pos, quat, joints, velocities(joints))

    def sample(self, t):
        """Interpolated (pos, quat, joints IsaacLab) at time t seconds from frame 0."""
        x = min(max(t * REF_HZ, 0.0), len(self) - 1)
        f0 = int(math.floor(x)); f1 = min(f0 + 1, len(self) - 1); a = x - f0
        return ((1 - a) * self.pos[f0] + a * self.pos[f1], slerp(self.quat[f0], self.quat[f1], a),
                (1 - a) * self.joints[f0] + a * self.joints[f1])


def velocities(joints):
    vel = np.zeros_like(joints)
    vel[:-1] = (joints[1:] - joints[:-1]) * REF_HZ
    vel[-1] = vel[-2] if len(joints) > 1 else 0.0
    return vel


def blend(old, new, cur, fgen):
    """g1_deploy_onnx_ref.cpp:3226-3295 — new plan generated at frame fgen of the old one."""
    length = fgen - cur + len(new)
    start = max(0, fgen - cur)
    pos = np.zeros((length, 3)); quat = np.zeros((length, 4)); joints = np.zeros((length, 29)); vel = np.zeros((length, 29))
    for f in range(length):
        fo = min(max(f + cur, 0), len(old) - 1)
        fn = min(max(f + cur - fgen, 0), len(new) - 1)
        w = min(max((f - start) / BLEND_FRAMES, 0.0), 1.0)
        pos[f] = (1 - w) * old.pos[fo] + w * new.pos[fn]
        joints[f] = (1 - w) * old.joints[fo] + w * new.joints[fn]
        vel[f] = (1 - w) * old.vel[fo] + w * new.vel[fn]
        quat[f] = slerp(old.quat[fo], new.quat[fn], w)
    return Motion(pos, quat, joints, vel)


HIP_PITCH_I = [I2M[SDK_JOINTS.index("left_hip_pitch_joint")], I2M[SDK_JOINTS.index("right_hip_pitch_joint")]]


# ------------------------------------------------------------------ backend
class SonicLocomotion:
    """Same interface as G1MjlabLocomotion: reset(), step(command), default, feedback, pd_gains."""

    def __init__(self, articulation, model, data, feedback, synchronous=False, latency_frames=0):
        """synchronous=True plans in the control thread (deterministic, for tests); latency_frames
        then holds each new plan back that many 50 Hz frames, like the ~60-90 ms of the async planner."""
        import onnxruntime as ort
        if list(articulation.dof_names) != SDK_JOINTS:
            raise ValueError("Thứ tự khớp MuJoCo khác thứ tự SDK mà SONIC dùng")
        prov = json.loads((MODEL_DIR / "provenance.json").read_text(encoding="utf-8"))
        sizes = {f["name"]: f["bytes"] for f in prov["files"]}
        paths = {}
        for name in ("model_encoder.onnx", "model_decoder.onnx", "planner_sonic.onnx"):
            p = MODEL_DIR / name
            if not p.is_file():
                raise FileNotFoundError(f"thiếu {p.relative_to(ROOT)} — chạy python scripts/download_sonic.py")
            if p.stat().st_size != sizes[name]:
                raise ValueError(f"{name} khác bản đã kiểm chứng trong provenance.json")
            paths[name] = p
        opts = ort.SessionOptions(); opts.intra_op_num_threads = 2; opts.inter_op_num_threads = 1
        cpu = ["CPUExecutionProvider"]
        self.encoder = ort.InferenceSession(str(paths["model_encoder.onnx"]), sess_options=opts, providers=cpu)
        self.decoder = ort.InferenceSession(str(paths["model_decoder.onnx"]), sess_options=opts, providers=cpu)
        self.planner = ort.InferenceSession(str(paths["planner_sonic.onnx"]), sess_options=opts, providers=cpu)
        if (self.encoder.get_inputs()[0].shape != [1, 1762] or self.decoder.get_inputs()[0].shape != [1, 994]
                or self.decoder.get_outputs()[0].shape != [1, 29]):
            raise ValueError("Mô hình SONIC không đúng hợp đồng encoder 1762 / decoder 994 -> 29")
        self.articulation, self.model, self.data, self.feedback = articulation, model, data, feedback
        self.default = DEFAULT.astype(np.float32)
        self.pd_gains = (KP.copy(), KD.copy())
        self.force_limits = FORCE_LIMIT.copy()
        self.armature = ARMATURE.copy()
        self.lane_extra_m = LANE_EXTRA_M
        self.velocity_window_steps = int(VELOCITY_WINDOW_STEPS)
        self.stop_lead_s = STOP_LEAD_S
        self.averaged_speed_envelope = True    # pelvis surges ~45 % above the mean speed within a step
        self.escape_clearance_m = 0.05         # coasts/sways into the 5-10 cm band more often than RL
        self.escape_sidestep = True            # turning in place near a wall drifts the pelvis ~8 cm
        self.synchronous = synchronous
        self.latency_frames = int(latency_frames)
        self.pool = None if synchronous else ThreadPoolExecutor(max_workers=1, thread_name_prefix="sonic-planner")
        self.last_inference_ms = 0.0
        self.last_planner_ms = 0.0
        self.vr3_bodies = [model.body(name).id for name in VR3_LINKS]
        self.reset()

    # -------------------------------------------------------------- state
    def _measure(self):
        d, a = self.data, self.articulation
        q = np.asarray(d.qpos[a.qpos_adr], dtype=np.float64)
        dq = np.asarray(d.qvel[a.qvel_adr], dtype=np.float64)
        quat = qnormalize(np.asarray(d.qpos[3:7], dtype=np.float64))
        ang = np.asarray(d.qvel[3:6], dtype=np.float64)          # free joint: body-frame angular velocity
        return q, dq, quat, ang

    def reset(self):
        q, _, quat, _ = self._measure()
        self.last_action = np.zeros(29)
        zero = {"ang": np.zeros(3), "q": np.zeros(29), "dq": np.zeros(29), "act": np.zeros(29),
                "grav": rotate(np.zeros(4), [0, 0, -1])}          # padded frames: gravity (0,0,+1) quirk
        self.history = deque([zero] * (HISTORY - 1), maxlen=HISTORY)
        if getattr(self, "pending", None) is not None:
            self.pending[0].cancel()
        self.pending = None
        self.gesture = None
        self.teleop = None             # mode "teleop": world targets of the wrist points, else None ("g1")
        # Planner frame = robot heading at start (identity yaw); first plan from measured joints.
        ctx = np.zeros((1, 4, 36), np.float32)
        ctx[0, :, 2] = INIT_ROOT_Z
        ctx[0, :, 3] = 1.0
        ctx[0, :, 7:] = q
        self.request = {"mode": MODE_IDLE, "speed": -1.0, "move": np.zeros(3), "facing": 0.0}
        self.motion = Motion.from_planner(*self._plan(ctx, self.request))
        self.frame = 0
        self.init_base = heading(quat)
        self.init_ref = heading(self.motion.quat[0])
        self.apply = qmul(self.init_base, qconj(self.init_ref))
        self.base_yaw0 = yaw_of(quat)
        self.facing_target = 0.0       # heading target in the planner frame, integrated from yaw-rate commands
        self.last_active_t = 0.0       # last time a clearly non-zero command arrived
        self.last_yaw_rate = 0.0       # commanded yaw rate, low-passed (decides "really turning")
        self.heading_hist = deque(maxlen=int(round(HEADING_WINDOW_S / CONTROL_DT)))
        self.replan_counts = {}        # why the planner was re-run (diagnostics)
        self.velocity_hist = deque(maxlen=VELOCITY_WINDOW_STEPS)  # measured planar velocity, one stride
        self.speed_trim = 0.0          # current overspeed reduction of the requested speed (m/s)
        self.last_replan_t = 0.0
        self.clock = 0.0

    # -------------------------------------------------------------- planner
    def _plan(self, ctx, req):
        feed = {
            "context_mujoco_qpos": np.asarray(ctx, np.float32),
            "target_vel": np.array([req["speed"]], np.float32),
            "mode": np.array([req["mode"]], np.int64),
            "movement_direction": np.asarray(req["move"], np.float32).reshape(1, 3),
            "facing_direction": np.array([[math.cos(req["facing"]), math.sin(req["facing"]), 0.0]], np.float32),
            "height": np.array([-1.0], np.float32),
            "random_seed": np.array([1234], np.int64),
            "has_specific_target": np.zeros((1, 1), np.int64),
            "specific_target_positions": np.zeros((1, 4, 3), np.float32),
            "specific_target_headings": np.zeros((1, 4), np.float32),
            "allowed_pred_num_tokens": TOKENS,
        }
        t0 = time.perf_counter()
        qpos, n = self.planner.run(["mujoco_qpos", "num_pred_frames"], feed)
        self.last_planner_ms = (time.perf_counter() - t0) * 1000.0
        n = int(np.asarray(n).reshape(-1)[0])
        if not 2 <= n <= 64 or not np.isfinite(qpos[0, :n]).all():
            raise ValueError("Planner SONIC trả kết quả không hợp lệ")
        return qpos[0], n

    def _context(self, gen_frame):
        """Replan context: 4 samples of the current reference at gen_frame/50 + k/30 (k=0..3)."""
        ctx = np.zeros((1, 4, 36), np.float32)
        for k in range(4):
            pos, quat, joints = self.motion.sample(gen_frame / REF_HZ + k / PLANNER_HZ)
            ctx[0, k, :3] = pos
            ctx[0, k, 3:7] = quat
            ctx[0, k, 7 + M2I] = joints
        return ctx

    def _heading_trend(self, psi):
        """Heading with the gait's periodic yaw sway removed: a straight line fitted through the last
        HEADING_WINDOW_S of heading, evaluated now. Cancels the ~1 Hz step sway, yet follows a
        steady turn without the lag of a low-pass filter."""
        h = self.heading_hist
        if h:
            psi = h[-1] + math.remainder(psi - h[-1], math.tau)  # unwrap
        h.append(psi)
        if len(h) < 10:
            return psi
        y = np.asarray(h); t = np.arange(len(y), dtype=float)
        slope, icpt = np.polyfit(t, y, 1)
        return float(icpt + slope * t[-1])

    def _command_request(self, command, quat):
        """Body-frame [vx, vy, yaw_rate] -> planner mode / speed / direction / facing (planner frame)."""
        vx, vy, wz = (float(c) for c in command)
        self.last_yaw_rate += (wz - self.last_yaw_rate) * min(1.0, CONTROL_DT / YAW_RATE_SMOOTH_S)
        psi = yaw_of(quat) - self.base_yaw0                       # robot heading in the planner frame
        trend = self._heading_trend(psi)                          # same, without the per-step pelvis yaw sway
        speed = math.hypot(vx, vy)
        tiny = speed < 0.05 and abs(wz) < 0.05
        if not tiny:
            self.last_active_t = self.clock
        elif (max(abs(vx), abs(vy), abs(wz)) > 1e-6 and self.request["mode"] != MODE_IDLE
              and self.clock - self.last_active_t < IDLE_HOLD_S):
            # A near-zero but non-zero command (navigation settling / creeping) right after walking:
            # keep the current plan briefly instead of flipping idle <-> walk every few frames
            # (each flip re-plans and the robot loses its step). An exact zero stops at once.
            return self.request
        if tiny:
            self.facing_target = trend                             # stand: next move starts from where it faces
            return {"mode": MODE_IDLE, "speed": -1.0, "move": np.zeros(3), "facing": self.request["facing"]}
        # The target turns at exactly the commanded rate; while walking straight it stays put, so
        # small heading drift is corrected. Its lead over the body is bounded in proportion to the
        # commanded rate: SONIC turns with a lag, and an unbounded (or fixed-bound) target winds up,
        # overshoots and makes the navigation heading loop oscillate in narrow corridors.
        bound = min(FACING_MAX_LEAD, FACING_HOLD_RAD + abs(wz) * FACING_LEAD_S)
        # The bound is taken around the heading trend, not the pelvis: SONIC's pelvis yaws +-5-8 deg
        # every step, and a target dragged along with it changed by > FACING_REPLAN_RAD several times
        # a second - each replan re-blends the gait reference and makes the walk stagger.
        rate = self.last_yaw_rate if FACING_RATE_SMOOTHED else wz
        if abs(self.last_yaw_rate) < FACING_RATE_DEADBAND:
            rate = 0.0                                           # sway-driven heading nudges: keep the target
        lead = math.remainder(self.facing_target + rate * CONTROL_DT - trend, math.tau)
        if abs(wz) >= TURN_MIN_RATE and lead * wz < 0.0:
            # Turn reversed (e.g. left in place, then right while walking): drop the stale lead
            # instead of unwinding it at the new rate, which delayed the new turn by ~1 s.
            lead = 0.0
        if speed < 0.05 and abs(wz) >= TURN_MIN_RATE:
            # Turning in place: the planner takes no step for a facing change below ~8-10 deg, so
            # navigation's last 10-15 deg of turn (at its 0.15 rad/s floor) would never happen.
            bound = max(bound, TURN_MIN_LEAD)
            lead = math.copysign(max(lead * math.copysign(1.0, wz), TURN_MIN_LEAD), wz)
        self.facing_target = trend + max(-bound, min(bound, lead))
        facing = self.facing_target
        if speed < 0.05:                                          # turn in place: no movement direction
            return {"mode": MODE_SLOW_WALK, "speed": -1.0, "move": np.zeros(3), "facing": facing}
        if STEER_BODY_FRAME and (abs(vy) > 0.02 or abs(wz) > 0.05):
            # Steering command (navigation, keyboard turn): vx/vy were computed from this very heading,
            # so heading + atan2(vy, vx) is exactly the world direction the caller wants.
            ang = psi + math.atan2(vy, vx)
        else:
            ang = self.facing_target + math.atan2(vy, vx)        # straight drive: stable target, not the swaying body
        vh = self.velocity_hist
        measured = math.hypot(*np.mean(vh, axis=0)) if len(vh) == vh.maxlen else 0.0
        excess = min(SPEED_TRIM_MAX, max(0.0, SPEED_TRIM_GAIN * (measured - speed - SPEED_TRIM_DEADBAND)))
        self.speed_trim += (excess - self.speed_trim) * min(1.0, CONTROL_DT / SPEED_TRIM_TAU_S)
        offset = speed_offset(speed)
        mode = MODE_SLOW_WALK if speed + offset <= SLOW_WALK_RANGE[1] else MODE_WALK  # untrimmed: no mode flips
        wanted = speed + offset - self.speed_trim
        target = (min(max(wanted, SLOW_WALK_RANGE[0]), SLOW_WALK_RANGE[1]) if mode == MODE_SLOW_WALK
                  else min(wanted, 1.5))
        return {"mode": mode, "speed": target, "move": np.array([math.cos(ang), math.sin(ang), 0.0]), "facing": facing}

    def _needs_replan(self, req):
        old = self.request
        if self.clock - self.last_replan_t < REPLAN_MIN_S:
            return False
        if req["mode"] != old["mode"]:
            return "mode"
        # Navigation keeps nudging the heading; replanning restarts the gait, so steer at a calmer rate.
        turning = abs(self.last_yaw_rate) > TURNING_RAD_S
        steer_ok = old["mode"] == MODE_IDLE or turning or self.clock - self.last_replan_t >= REPLAN_STEER_S
        if not steer_ok:
            return False
        if abs(math.remainder(req["facing"] - old["facing"], math.tau)) > FACING_REPLAN_RAD:
            return "facing"
        if req["mode"] != MODE_IDLE:
            if abs(req["speed"] - old["speed"]) > 0.05:
                return "speed"
            if np.linalg.norm(req["move"] - old["move"]) > MOVE_REPLAN:
                return "direction"
            if self.clock - self.last_replan_t >= REPLAN_MOVING_S:
                return "timer"
        return ""

    def _update_plan(self, command, quat):
        if self.pending is not None and self.pending[0].done() and self.clock >= self.pending[2] - 1e-9:
            future, fgen, _ = self.pending
            self.pending = None
            new = Motion.from_planner(*future.result())
            self.motion = blend(self.motion, new, self.frame, fgen)
            self.frame = 0
        req = self._command_request(command, quat)
        reason = self._needs_replan(req) if self.pending is None else ""
        if reason:
            self.replan_counts[reason] = self.replan_counts.get(reason, 0) + 1
            fgen = self.frame + LOOK_AHEAD
            ctx = self._context(fgen)
            self.request = req
            self.last_replan_t = self.clock
            if self.synchronous and self.latency_frames <= 0:
                new = Motion.from_planner(*self._plan(ctx, req))
                self.motion = blend(self.motion, new, self.frame, fgen)
                self.frame = 0
            elif self.synchronous:
                done = Future()
                done.set_result(self._plan(ctx, dict(req)))
                self.pending = (done, fgen, self.clock + self.latency_frames * CONTROL_DT)
            else:
                self.pending = (self.pool.submit(self._plan, ctx, dict(req)), fgen, 0.0)

    def set_gesture(self, targets, weight):
        """Gesture blended into the reference motion with weight 0..1: MuJoCo joint name -> angle (rad),
        plus the optional key "bow_pitch" (rad, forward bow from the hips). SONIC tracks it like any
        motion and keeps its balance, so nothing overrides the actuator targets (the RL backend's
        observation-shift trick is not needed)."""
        if weight <= 1e-4 or not targets:
            self.gesture = None
            return
        names = list(self.articulation.dof_names)
        idx, values = [], []
        for name, value in targets.items():
            if name in names and name != "waist_pitch_joint":       # waist pitch is not tracked: use bow_pitch
                idx.append(I2M[names.index(name)]); values.append(float(value))
        bow = float(targets.get("bow_pitch", 0.0))
        self.gesture = (np.asarray(idx, dtype=int), np.asarray(values), float(min(1.0, weight)), bow)

    # -------------------------------------------------------------- teleop (encoder mode 1)
    @property
    def encoder_mode(self):
        return ENC_G1 if self.teleop is None else ENC_TELEOP

    def three_points(self):
        """World poses of SONIC's 3 points on the robot now: positions (3, 3) and link orientations
        wxyz (3, 4) of the left wrist, right wrist (wrist-yaw link + offset) and head (torso + 0.35 m)."""
        d = self.data
        pos = np.array([d.xpos[b] + d.xmat[b].reshape(3, 3) @ off for b, off in zip(self.vr3_bodies, VR3_OFFSETS)])
        quat = np.array([qnormalize(np.asarray(d.xquat[b], dtype=np.float64)) for b in self.vr3_bodies])
        return pos, quat

    def start_teleop(self, correction=True, bias=None):
        """Switch the encoder to mode "teleop" with both wrist goals where the wrists are now, head at
        the official constant. Move the hands with set_hand_target(). correction=False sends the goals
        as they are (no outer loop: the hands settle 2-4 cm off, see TELEOP_KI). bias: world-frame
        correction (position (2, 3), rotation vector (2, 3)) to start the loop from, e.g. the one it had
        reached holding the same hand pose before (teleop_bias()); from zero a hand holding a load sags
        ~6 cm in the first 0.2 s, before the loop catches up."""
        pos, quat = self.three_points()
        bp = np.zeros((2, 3)) if bias is None else np.array(bias[0], dtype=np.float64).reshape(2, 3)
        br = np.zeros((2, 3)) if bias is None else np.array(bias[1], dtype=np.float64).reshape(2, 3)
        self.teleop = {"pos": pos[:2].copy(), "quat": quat[:2].copy(), "correction": bool(correction),
                       "bias_p": bp, "bias_r": br, "prev": pos[:2].copy()}

    def teleop_bias(self):
        """World-frame correction the outer loop has reached (position (2, 3), rotation vector (2, 3)),
        or None outside mode "teleop"."""
        if self.teleop is None:
            return None
        return self.teleop["bias_p"].copy(), self.teleop["bias_r"].copy()

    def stop_teleop(self):
        """Back to mode "g1" (the arms follow the planner reference again)."""
        self.teleop = None

    def set_hand_target(self, side, position, orientation):
        """World-frame goal of one wrist point (wrist-yaw link + VR3 offset) and of that link's
        orientation (wxyz). Only in mode "teleop". Move it gradually (a few cm per step at most):
        SONIC follows a jump with a jerk."""
        if self.teleop is None:
            raise RuntimeError("SONIC không ở mode teleop: gọi start_teleop() trước")
        i = HAND_SIDES.index(side)
        self.teleop["pos"][i] = np.asarray(position, dtype=np.float64)
        self.teleop["quat"][i] = qnormalize(np.asarray(orientation, dtype=np.float64))

    def hand_targets(self):
        """Current world goals {side: (position, quat)} in mode "teleop", else {}."""
        if self.teleop is None:
            return {}
        return {s: (self.teleop["pos"][i].copy(), self.teleop["quat"][i].copy()) for i, s in enumerate(HAND_SIDES)}

    def hand_errors(self):
        """Measured error of each wrist point now {side: (metres, radians)} in mode "teleop", else {}."""
        if self.teleop is None:
            return {}
        pos, quat = self.three_points()
        return {s: (float(np.linalg.norm(self.teleop["pos"][i] - pos[i])),
                    float(np.linalg.norm(rotvec(qmul(self.teleop["quat"][i], qconj(quat[i]))))))
                for i, s in enumerate(HAND_SIDES)}

    def commanded_targets(self):
        """World targets actually sent: goal + correction bias (position), bias rotation * goal."""
        t = self.teleop
        pos = t["pos"] + t["bias_p"]
        quat = np.array([qnormalize(qmul(quat_from_rotvec(t["bias_r"][i]), t["quat"][i])) for i in range(2)])
        return pos, quat

    def _correct(self):
        """One step of the outer loop (TELEOP_KI): integrate the measured wrist-point error while the
        goal is (nearly) still; the bias is bounded."""
        t = self.teleop
        speed = np.linalg.norm(t["pos"] - t["prev"], axis=1) / CONTROL_DT
        t["prev"] = t["pos"].copy()
        if not t["correction"]:
            return
        pos, quat = self.three_points()
        for i in range(2):
            if speed[i] >= TELEOP_GATE_SPEED:
                continue
            b = t["bias_p"][i] + TELEOP_KI * CONTROL_DT * (t["pos"][i] - pos[i])
            n = float(np.linalg.norm(b))
            t["bias_p"][i] = b if n <= TELEOP_BIAS_MAX_M else b * (TELEOP_BIAS_MAX_M / n)
            r = t["bias_r"][i] + TELEOP_KI * CONTROL_DT * rotvec(qmul(t["quat"][i], qconj(quat[i])))
            a = float(np.linalg.norm(r))
            t["bias_r"][i] = r if a <= TELEOP_BIAS_MAX_RAD else r * (TELEOP_BIAS_MAX_RAD / a)

    def reference_root(self):
        """World pose the 3 targets are expressed in: the orientation of the reference root at the
        current frame (planner frame aligned to the world by `apply`), the position of the measured
        pelvis (the planner reference carries no world translation). The robot stands while in
        mode "teleop", so both roots coincide up to the tracking error."""
        q_root = qnormalize(qmul(self.apply, self.motion.quat[self.frame]))
        return np.asarray(self.data.qpos[0:3], dtype=np.float64).copy(), q_root

    def local_targets(self):
        """The 3 targets in the reference-root frame, as the encoder reads them:
        local = R_root^-1 (p - p_root), q_local = conj(q_root) q (docs/sonic_teleop_doi_chieu.md 4.4-4.5)."""
        p_root, q_root = self.reference_root()
        rot_t = rotmat(q_root).T
        inv = qconj(q_root)
        world_p, world_q = self.commanded_targets()
        pos = np.zeros((3, 3)); quat = np.zeros((3, 4))
        for i in range(2):
            pos[i] = rot_t @ (world_p[i] - p_root)
            quat[i] = qnormalize(qmul(inv, world_q[i]))
        pos[2], quat[2] = HEAD_LOCAL_POS, HEAD_LOCAL_QUAT
        return pos, quat

    def _teleop_obs(self, quat):
        """Encoder input in mode "teleop": mode code, anchor orientation of the current frame, lower
        body of the reference (10 frames, step 5) and the 3 points; every "g1" field stays 0."""
        obs = np.zeros(1762, np.float32)
        obs[0] = ENC_TELEOP
        last = len(self.motion) - 1
        frames = [min(self.frame + 5 * k, last) for k in range(10)]
        r = rotmat(qmul(qconj(quat), qmul(self.apply, self.motion.quat[frames[0]])))
        obs[595:601] = [r[0, 0], r[0, 1], r[1, 0], r[1, 1], r[2, 0], r[2, 1]]
        obs[661:781] = self.motion.joints[frames][:, LOWER].reshape(-1)
        obs[781:901] = self.motion.vel[frames][:, LOWER].reshape(-1)
        pos, q = self.local_targets()
        obs[901:910] = pos.reshape(-1)
        obs[910:922] = q.reshape(-1)
        return obs

    # -------------------------------------------------------------- observations
    def _encoder_obs(self, quat):
        if self.teleop is not None:
            return self._teleop_obs(quat)
        obs = np.zeros(1762, np.float32)                          # mode "g1": encoder_mode_4 = [0,0,0,0]
        last = len(self.motion) - 1
        frames = [min(self.frame + 5 * k, last) for k in range(10)]
        joints = self.motion.joints[frames]
        tilt = None
        if self.gesture is not None:                              # bow / invite overlaid on the reference
            idx, values, w, bow = self.gesture
            joints = joints.copy()
            if len(idx):
                joints[:, idx] = (1.0 - w) * joints[:, idx] + w * values
            if bow:
                # SONIC keeps the torso upright over the pelvis (a waist-pitch reference is ignored), so
                # bow like a person: pelvis pitched forward, both hips flexed by the same angle.
                joints[:, HIP_PITCH_I] -= w * bow
                tilt = np.array([math.cos(w * bow / 2), 0.0, math.sin(w * bow / 2), 0.0])
        obs[4:294] = joints.reshape(-1)
        obs[294:584] = self.motion.vel[frames].reshape(-1)
        inv = qconj(quat)
        rows = []
        for f in frames:
            ref = self.motion.quat[f] if tilt is None else qmul(self.motion.quat[f], tilt)
            r = rotmat(qmul(inv, qmul(self.apply, ref)))
            rows.append([r[0, 0], r[0, 1], r[1, 0], r[1, 1], r[2, 0], r[2, 1]])
        obs[601:661] = np.asarray(rows).reshape(-1)
        return obs

    def _decoder_obs(self, token):
        parts = [token.reshape(-1)]
        for key in ("ang", "q", "dq", "act", "grav"):
            parts.extend(h[key] for h in self.history)            # oldest -> newest
        obs = np.concatenate(parts).astype(np.float32)
        if obs.shape != (994,):
            raise ValueError("Decoder SONIC cần 994 giá trị")
        return obs

    # -------------------------------------------------------------- control step (50 Hz)
    def step(self, command):
        state = self.feedback.read_feedback()
        q, dq, quat, ang = self._measure()
        self.velocity_hist.append(np.asarray(state["base_linear_velocity_world_m_s"][:2], dtype=np.float64))
        self._update_plan(command, quat)
        if self.teleop is not None:
            self._correct()
        self.history.append({"ang": ang, "q": q[M2I] - DEFAULT[M2I], "dq": dq[M2I],
                             "act": self.last_action.copy(), "grav": rotate(qconj(quat), [0, 0, -1])})
        t0 = time.perf_counter()
        enc = self._encoder_obs(quat)
        token = self.encoder.run(None, {"obs_dict": enc[None]})[0]
        action = self.decoder.run(None, {"obs_dict": self._decoder_obs(token)[None]})[0].reshape(29).astype(np.float64)
        self.last_inference_ms = (time.perf_counter() - t0) * 1000.0
        if not np.isfinite(action).all():
            raise ValueError("SONIC trả hành động không hữu hạn")
        target = DEFAULT + action[I2M] * ACTION_SCALE                 # MuJoCo order
        self.articulation.set_dof_position_targets(target.tolist())
        self.last_action = action
        self.frame = min(self.frame + 1, len(self.motion) - 1)
        self.clock += CONTROL_DT
        state.update({"command_body_m_s_rad_s": list(command), "target_policy_order_rad": target.tolist(),
                      "inference_ms": self.last_inference_ms, "sonic_mode": self.request["mode"],
                      "sonic_frame": self.frame, "sonic_encoder_mode": self.encoder_mode})
        return state

    def close(self):
        if self.pool is not None:
            self.pool.shutdown(wait=False, cancel_futures=True)
