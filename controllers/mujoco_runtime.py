"""Native Windows/Linux MuJoCo runtime for Unitree G1 + Navigation + Perception + Agent Bridge."""
from datetime import datetime
import ctypes
import json
import logging
import math
import os
from pathlib import Path
import queue
import random
import threading
import time
import numpy as np
import mujoco
import mujoco.viewer
from scipy import ndimage

from agent.runtime_session import AgentSession
from controllers.rl_bottle_grasp import RlBottleGrasp
from controllers.sonic_bottle_grasp import SonicBottleGrasp
from controllers.fetch_task import FetchTask
from controllers.arrival_greeting import ArrivalGreeting
from controllers.camera_smoothing import PoseSmoother, level_camera_axes
from controllers.g1_mjlab_locomotion import G1MjlabLocomotion
from controllers.locomotion_switch import LocomotionSwitch
from controllers.inspire_hand import (HAND_OPTIONS, apply_default_pose as apply_hand_pose,
                                      load_hands_setting, save_hands_setting)
from controllers.manipulation_objects import body_name, desk_areas, display_name, enabled_objects, save_enabled
from controllers.mujoco_scene import build_office_scene, load_scene_model, scene_xml
from navigation.blocker_humans import IDLE_STATES, guidance_path, load_config as load_blocker_config, pick_pose
from navigation.local_planner import pose
from navigation.multi_route_controller import MultiRouteController
from perception.local_costmap import LocalCostmap, load_config as load_costmap_config
from perception.obstacle_tracker import ObstacleTracker
from perception.sim_sensors import SimLidar, SimRgbdCamera, depth_points
from perception.yolo_detector import annotate

ROOT = Path(__file__).resolve().parents[1]

# MuJoCo viewer refresh (viewer.sync: ~3 ms, up to 16 ms while the viewer's render
# thread is busy): after every control step while the simulation is on time, skipped
# while it catches up, but never more than this apart.
VIEWER_MAX_GAP_S = 1.0 / 30.0

# An object handed over to a person (BottleGrasp.hand_over) leaves the simulated office: parked on the floor
# out of the building, its geoms in a group neither drawn (viewer groups 0-2) nor seen by the lidar / head
# camera (configs/perception.json visible_groups), until the control panel stands it on a desk again.
GIVEN_PARK_XY = (38.0, 48.0)
HIDDEN_GROUP = 5

# GLFW keycodes for MuJoCo viewer callback
GLFW_KEY_RIGHT = 262
GLFW_KEY_LEFT = 263
GLFW_KEY_DOWN = 264
GLFW_KEY_UP = 265


def _poll_windows_drive_keys(fwd=0.35, back=0.25, strafe=0.20, yaw=0.45):
    """Poll real-time key hold state on Windows when MuJoCo or Control Panel is focused."""
    if os.name != "nt":
        return None
    try:
        u32 = ctypes.windll.user32
        hwnd = u32.GetForegroundWindow()
        if not hwnd:
            return None
        # InternalGetWindowText reads the caption without a message. GetWindowTextW
        # sends WM_GETTEXT when the window is ours (the MuJoCo viewer) and waits for
        # the viewer's render thread to pump it: ~150 ms on every control step while
        # the viewer had focus, i.e. the sim ran at ~1/8 of real time.
        get_text = getattr(u32, "InternalGetWindowText", None) or u32.GetWindowTextW
        buf = ctypes.create_unicode_buffer(256)
        get_text(hwnd, buf, 256)
        title = buf.value.lower()
        if "mujoco" not in title:
            return None

        def down(vk):
            return bool(u32.GetAsyncKeyState(vk) & 0x8000)

        vx = 0.0
        vy = 0.0
        vyaw = 0.0
        # Up (0x26) / W (0x57), Down (0x28) / S (0x53)
        if down(0x26) or down(0x57):
            vx += fwd
        if down(0x28) or down(0x53):
            vx -= back
        # Left (0x25) / A (0x41), Right (0x27) / D (0x44)
        if down(0x25) or down(0x41):
            vyaw += yaw
        if down(0x27) or down(0x44):
            vyaw -= yaw
        # Q (0x51), E (0x45)
        if down(0x51):
            vy += strafe
        if down(0x45):
            vy -= strafe
        return (vx, vy, vyaw) if (vx or vy or vyaw) else None
    except Exception:
        return None


class RealtimePacer:
    """Real-time pacing of the fixed control step on an absolute schedule.

    The lidar + camera scan for navigation runs in the simulation thread and takes ~0.1 s every
    ~0.2 s, while a step has 20 ms. Sleeping "20 ms minus this step" never paid that back: the
    simulation ran at ~0.8x real time, varying with the scan load (0.56-0.89x), so on screen the
    robot looked slower than its set speed and faster / slower from one second to the next.
    Here a slow step is made up by the following steps (no sleep until back on schedule); a debt
    above `max_lag_s` (machine too slow, paused debugger) is dropped instead of raced after."""

    def __init__(self, dt, max_lag_s=0.25, clock=time.perf_counter, sleep=time.sleep):
        self.dt = float(dt)
        self.max_lag_s = float(max_lag_s)
        self.clock = clock
        self.sleep = sleep
        self.next_t = None

    def reset(self):
        self.next_t = self.clock()

    def slack(self):
        """Seconds left before the next step is due (negative: behind schedule)."""
        if self.next_t is None:
            return self.dt
        return self.next_t + self.dt - self.clock()

    def wait(self):
        """Call once after each step: sleeps until the next step is due."""
        now = self.clock()
        if self.next_t is None:
            self.next_t = now
        self.next_t += self.dt
        if self.next_t > now:
            self.sleep(self.next_t - now)
        elif now - self.next_t > self.max_lag_s:
            self.next_t = now


class _SimpleTimeline:
    def __init__(self):
        self._playing = True

    def is_playing(self):
        return self._playing

    def play(self):
        self._playing = True

    def pause(self):
        self._playing = False


class _ManualDriveKeys:
    """Keyboard & panel velocity controller with smooth hold decay (works in GLFW & Tkinter)."""
    def __init__(self, hold_seconds=0.35):
        self.stop_generation = 0
        self.hold_seconds = hold_seconds
        self.command = [0.0, 0.0, 0.0]
        self.last_reason = ""
        self._expires_at = 0.0
        self._held_cmd = None
        self._lock = threading.Lock()

    def pulse(self, vx=0.0, vy=0.0, vyaw=0.0, reason="Keyboard"):
        with self._lock:
            self.command = [float(vx), float(vy), float(vyaw)]
            self._expires_at = time.perf_counter() + self.hold_seconds
            self.last_reason = reason

    def hold(self, vx=0.0, vy=0.0, vyaw=0.0, reason="Panel hold"):
        with self._lock:
            self._held_cmd = [float(vx), float(vy), float(vyaw)]
            self.command = list(self._held_cmd)
            self.last_reason = reason

    def release(self):
        with self._lock:
            self._held_cmd = None
            self.command = [0.0, 0.0, 0.0]
            self._expires_at = 0.0

    def current(self):
        with self._lock:
            if self._held_cmd is not None:
                return list(self._held_cmd)
            if time.perf_counter() > self._expires_at:
                self.command = [0.0, 0.0, 0.0]
            return list(self.command)

    def clear(self, reason=""):
        with self._lock:
            self._held_cmd = None
            self.command = [0.0, 0.0, 0.0]
            self._expires_at = 0.0
            self.last_reason = reason

    def stop(self, reason="Manual stop"):
        with self._lock:
            self.stop_generation += 1
            self._held_cmd = None
            self.command = [0.0, 0.0, 0.0]
            self._expires_at = 0.0
            self.last_reason = reason


class MujocoArticulation:
    """Adapter exposing MuJoCo G1 joints with the exact G1JointTargets interface."""
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, expected_names):
        self.model = model
        self.data = data
        self.dof_names = list(expected_names)
        self.pelvis_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
        self.joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in self.dof_names]
        self.act_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in self.dof_names]
        if any(i < 0 for i in self.joint_ids) or any(i < 0 for i in self.act_ids):
            raise ValueError("Missing G1 joint or actuator in MuJoCo model")
        self.qpos_adr = np.array([model.jnt_qposadr[j] for j in self.joint_ids], dtype=np.int32)
        self.qvel_adr = np.array([model.jnt_dofadr[j] for j in self.joint_ids], dtype=np.int32)
        self._lower = np.array([model.jnt_range[j, 0] for j in self.joint_ids], dtype=np.float32)
        self._upper = np.array([model.jnt_range[j, 1] for j in self.joint_ids], dtype=np.float32)
        self._gesture_mask = None

    def set_gesture_mask(self, mask):
        """Optional {dof_idx: spec} observation mask to keep RL leg policy calm during upper-body gestures.

        Supported spec tuples:
          - ("blend", default_val, weight): blend qpos toward default_val and attenuate qvel by (1 - weight)
          - ("shift", delta_pos, vel_weight): shift qpos by delta_pos while optionally keeping qvel unmasked
            so the RL policy actively stabilizes and damps a shifted equilibrium (e.g. polite waist bow)
          - legacy (default_val, weight): treated as ("blend", default_val, weight)
        """
        self._gesture_mask = mask

    def get_dof_limits(self):
        return self._lower.copy(), self._upper.copy()

    def set_dof_position_targets(self, values, dof_indices=None):
        if dof_indices is None:
            dof_indices = range(len(values))
        for idx, val in zip(dof_indices, values):
            self.data.ctrl[self.act_ids[idx]] = float(val)

    def get_world_poses(self):
        pos = np.asarray(self.data.qpos[0:3], dtype=np.float64).copy()
        quat = np.asarray(self.data.qpos[3:7], dtype=np.float64).copy()
        return pos, quat

    def get_velocities(self):
        lin_world = np.asarray(self.data.qvel[0:3], dtype=np.float64).copy()
        rot = np.asarray(self.data.xmat[self.pelvis_body_id], dtype=np.float64).reshape(3, 3)
        ang_world = rot @ np.asarray(self.data.qvel[3:6], dtype=np.float64)
        return lin_world, ang_world

    def get_dof_positions(self):
        pos = np.asarray(self.data.qpos[self.qpos_adr], dtype=np.float64).copy()
        if self._gesture_mask:
            for idx, spec in self._gesture_mask.items():
                if len(spec) == 3 and spec[0] == "shift":
                    pos[idx] = pos[idx] + spec[1]
                else:
                    default_val, w = (spec[1], spec[2]) if len(spec) == 3 else spec
                    pos[idx] = pos[idx] * (1.0 - w) + default_val * w
        return pos

    def get_dof_velocities(self):
        vel = np.asarray(self.data.qvel[self.qvel_adr], dtype=np.float64).copy()
        if self._gesture_mask:
            for idx, spec in self._gesture_mask.items():
                if len(spec) == 3 and spec[0] == "shift":
                    w = spec[2]
                else:
                    w = spec[2] if len(spec) == 3 else spec[1]
                vel[idx] = vel[idx] * (1.0 - w)
        return vel


class MujocoObstacleDetector:
    """Ground-truth obstacle detector backed by MuJoCo blocker humans & floor bounds."""
    mode = "MUJOCO GROUND TRUTH"

    def __init__(self, runtime, config):
        self.runtime = runtime
        self.config = config
        self.floor = [[-2.0, -2.0], [24.0, 32.0]]
        self.obstacles = []
        self.timestamp = 0.0

    def update(self, now):
        objects = []
        blockers = getattr(self.runtime, "_mujoco_blockers", None)
        if blockers is not None:
            for item in blockers.active:
                x, y = item["position"]
                half = 0.24
                moving = item.get("walk_left", 0.0) > 0.0
                objects.append(
                    {
                        "id": f"/World/BlockerHumans/Person_{item['index']}",
                        "kind": "human",
                        "label": "person",
                        "human_id": f"/World/BlockerHumans/Person_{item['index']}",
                        "dynamic": moving,
                        "bounds": [[x - half, y - half], [x + half, y + half]],
                        "height_range_m": [0.0, 1.72],
                        "velocity": list(item.get("velocity", [0.0, 0.0])) if moving else [0.0, 0.0],
                        "timestamp": now,
                    }
                )
        boxes = getattr(self.runtime, "_mujoco_boxes", None)
        if boxes is not None:
            for item in boxes.active:
                x, y = item["position"]
                c, s_ = abs(math.cos(item["yaw"])), abs(math.sin(item["yaw"]))
                hx, hy = 0.31 * c + 0.24 * s_, 0.31 * s_ + 0.24 * c
                objects.append({"id": f"/World/BlockerBoxes/Box_{item['index']}", "kind": "object", "label": "box",
                                "dynamic": False, "bounds": [[x - hx, y - hy], [x + hx, y + hy]],
                                "height_range_m": [0.0, 0.5], "velocity": [0.0, 0.0], "timestamp": now})
        self.obstacles = objects
        self.timestamp = now


class MujocoBlockerHumans:
    """Spawn/remove simulated company-uniform people on the robot's path in MuJoCo."""
    body_prefix = "blocker_human"
    runtime_attr = "_mujoco_blockers"
    max_key = "max_people"
    noun = "người cản đường"

    def __init__(self, runtime, nav):
        self.runtime = runtime
        self.nav = nav
        self.cfg = load_blocker_config()
        self.rng = random.Random()
        self.max_people = int(self.cfg.get(self.max_key, 3))
        self.active = []
        self.mocap_ids = []
        for i in range(self.max_people):
            bid = mujoco.mj_name2id(runtime.model, mujoco.mjtObj.mjOBJ_BODY, f"{self.body_prefix}_{i}")
            mid = runtime.model.body_mocapid[bid] if bid >= 0 else -1
            self.mocap_ids.append(mid)
        setattr(runtime, self.runtime_attr, self)

    def walk(self, index, velocity, seconds):
        """Make figure #index walk at `velocity` (m/s, world) for `seconds` (tests)."""
        item = self.active[index - 1]
        item["velocity"] = [float(velocity[0]), float(velocity[1])]
        item["walk_left"] = float(seconds)

    def advance(self, dt):
        """Move walking figures; called every control step by the runtime."""
        for k, item in enumerate(self.active):
            if item.get("walk_left", 0.0) <= 0.0:
                item["velocity"] = [0.0, 0.0]
                continue
            item["walk_left"] -= dt
            x, y = item["position"]
            x, y = x + item["velocity"][0] * dt, y + item["velocity"][1] * dt
            item["position"] = (x, y)
            mid = self.mocap_ids[k]
            if mid >= 0:
                self.runtime.data.mocap_pos[mid] = [x, y, 0.0]

    def place(self, x, y, yaw=0.0):
        """Put the next free figure at an exact pose (tests / scripted scenes)."""
        if len(self.active) >= self.max_people:
            raise ValueError(f"Đã đủ tối đa {self.max_people} {self.noun}")
        idx = len(self.active)
        mid = self.mocap_ids[idx]
        if mid >= 0:
            self.runtime.data.mocap_pos[mid] = [x, y, 0.0]
            self.runtime.data.mocap_quat[mid] = [math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]
            mujoco.mj_kinematics(self.runtime.model, self.runtime.data)
        info = {"index": idx + 1, "position": (x, y), "yaw": yaw, "style": "male" if idx % 2 == 0 else "female",
                "robot_idle": self.nav.scheduler.state in IDLE_STATES}
        self.active.append(info)
        self.nav.refresh_obstacles(force=True)
        return info

    @property
    def count(self):
        return len(self.active)

    def spawn(self):
        if len(self.active) >= self.max_people:
            raise ValueError(f"Đã đủ tối đa {self.max_people} {self.noun}")
        robot_xy = pose(self.runtime.last_state)[:2]
        entry_xy = tuple(self.nav.route_manager.data["nodes"]["ENTRY"])
        existing = [item["position"] for item in self.active]
        path, _ = guidance_path(self.nav)
        x, y, yaw = pick_pose(
            path,
            robot_xy,
            self.rng,
            others=existing,
            avoid=[(entry_xy, float(self.cfg.get("min_entry_distance_m", 1.2)))],
            min_ahead=float(self.cfg.get("min_ahead_m", 2.5)),
            min_distance=float(self.cfg.get("min_robot_distance_m", 2.0)),
            end_margin=float(self.cfg.get("end_margin_m", 0.6)),
            spacing=float(self.cfg.get("min_spacing_m", 1.5)),
        )
        return self.place(x, y, yaw)

    def clear(self):
        removed = len(self.active)
        self.active.clear()
        for mid in self.mocap_ids:
            if mid >= 0:
                self.runtime.data.mocap_pos[mid] = [0.0, 0.0, -10.0]
                self.runtime.data.mocap_quat[mid] = [1.0, 0.0, 0.0, 0.0]
        mujoco.mj_kinematics(self.runtime.model, self.runtime.data)
        self.nav.refresh_obstacles(force=True)
        return removed


class MujocoBlockerBoxes(MujocoBlockerHumans):
    """Movable cardboard boxes dropped on the robot's path (objects, not people)."""
    body_prefix = "blocker_box"
    runtime_attr = "_mujoco_boxes"
    max_key = "max_boxes"
    noun = "thùng hàng"


class PerceptionObstacleDetector:
    """Navigation obstacles from the simulated MID-360 lidar + D435i camera only.

    lidar points + depth-camera points (labelled by the camera detector)
      -> LocalCostmap (perception/local_costmap.py): one rolling world grid,
         floor seen = free, obstacle points = occupied, static walls from the scan
      -> occupied cells clustered/tracked into objects (ObstacleTracker)
    Navigation reads both: objects (planning, behaviour, safety) and the costmap
    snapshot (local avoidance). Test people / boxes are known once the sensors
    see them; the simulator's own positions (self.ground_truth) are evaluation only."""
    mode = "LIDAR + CAMERA"

    def __init__(self, runtime, config, pcfg):
        self.runtime = runtime
        self.config = config
        self.pcfg = pcfg
        self.floor = [[-2.0, -2.0], [24.0, 32.0]]
        self.obstacles = []
        self.detections = []
        self.timestamp = 0.0
        self.lidar = SimLidar(runtime.model, runtime.data, pcfg["lidar"])
        self.camera = None
        self.camera_thread = None
        self._retired = []
        self.tracker = None
        self.lidar_points = 0
        self.timing_ms = 0.0
        self.costmap = None
        self.costmap_snapshot = None
        self.ground_truth = MujocoObstacleDetector(runtime, config)
        self._view_wait = None     # steps until the panel camera view of the last scan is drawn
        self._scan_pose = None     # camera pose of the last scan (its detection boxes)
        self._view_smoother = PoseSmoother()   # panel view: stabilised head camera
        self._view_step = None

    def update(self, now):
        t0 = time.perf_counter()
        if self.tracker is None:
            free_space = self.runtime.scan_free_space(self.config)
            self.tracker = ObstacleTracker(self.pcfg["tracker"], free_space)
            ccfg = load_costmap_config()
            ccfg["size_m"] = ccfg.get("avoidance_size_m", ccfg["size_m"])
            ccfg.update({k: v for k, v in self.pcfg.get("costmap", {}).items() if k != "note"})
            self.costmap = LocalCostmap(ccfg, self.config, free_space)
        if self.runtime.steps == 0:
            pass  # runtime still being built: lidar only, camera opens in the loop's thread
        elif self.camera is None or self.camera_thread != threading.get_ident():
            # An OpenGL context is bound to the thread that made it: the first
            # scan runs while the runtime is built, the loop may run elsewhere.
            if self.camera is not None:
                self._retired.append(self.camera)  # never closed from a foreign thread
            self.camera = SimRgbdCamera(self.runtime.model, self.runtime.data, self.pcfg["camera"])
            self.camera_thread = threading.get_ident()
        _, points = self.lidar.scan()
        self.lidar_points = len(points)
        rgb = None
        clouds = [(points, np.full(len(points), -1, dtype=np.int16), np.zeros(len(points), dtype=np.float32))]
        if self.camera is not None:
            # The colour image is only for the panel's camera view: drawn by publish_view()
            # on the next step, so this step stays short (YOLO needs it here).
            rgb, depth, seg, cam_pose = self.camera.capture(rgb=False)
            self._scan_pose = cam_pose
            self.detections = self.camera.detect(rgb, depth, seg, cam_pose)
            clouds.append(depth_points(self.camera, depth, seg, cam_pose, self.detections))
        robot_xy = tuple(self.runtime.last_state["base_position_m"][:2])
        world = np.concatenate([c[0] for c in clouds]) if len(points) or len(clouds) > 1 else np.zeros((0, 3))
        cls = np.concatenate([c[1] for c in clouds]); conf = np.concatenate([c[2] for c in clouds])
        z0, z1 = self.pcfg["tracker"]["height_band_m"]
        floor = world[:, 2] < 0.06
        obstacle = (world[:, 2] >= z0) & (world[:, 2] <= z1) & ~self.tracker._explained(world[:, :2])
        self.costmap_snapshot = self.costmap.update(
            {"world": world, "obstacle": obstacle, "floor": floor, "class_id": cls, "confidence": conf}, robot_xy, now)
        snap = self.costmap_snapshot
        cells = np.argwhere(snap["state"] == 2)  # OCCUPIED
        res = snap["resolution_m"]
        centres = np.c_[(snap["origin_cell"][0] + cells[:, 0] + 0.5) * res, (snap["origin_cell"][1] + cells[:, 1] + 0.5) * res,
                        np.full(len(cells), 0.5)]
        self.obstacles = self.tracker.update(now, centres, self.detections, robot_xy)
        # Costmap layer for local avoidance: occupied cells that are not part of a
        # moving track (those are checked at their predicted position instead),
        # people with extra clearance.
        occupied = snap["state"] == 2
        ox, oy = snap["origin_cell"]
        gx = (ox + np.arange(occupied.shape[0]) + 0.5) * res
        gy = (oy + np.arange(occupied.shape[1]) + 0.5) * res
        for o in self.obstacles:
            if o.get("dynamic"):
                (x0, y0), (x1, y1) = o["bounds"]
                occupied[np.ix_((gx >= x0 - .2) & (gx <= x1 + .2), (gy >= y0 - .2) & (gy <= y1 + .2))] = False
        human = occupied & (snap["class_id"] == 0)
        dist = ndimage.distance_transform_edt(~occupied) * res if occupied.any() else np.full(occupied.shape, np.inf)
        if human.any():
            extra = float(self.pcfg.get("local_avoidance", {}).get("human_extra_m", 0.3))
            dist = np.minimum(dist, np.maximum(ndimage.distance_transform_edt(~human) * res - extra, 0.0))
        snap["avoid_distance_m"] = dist
        self.timestamp = now
        self.ground_truth.update(now)
        self.timing_ms = (time.perf_counter() - t0) * 1000.0
        if rgb is not None:
            self.runtime.publish_perception_frame(rgb, self.detections, self.timing_ms)
        elif self.camera is not None:
            self._view_wait = 1

    def publish_view(self):
        """Call every control step. Panel camera view of the last scan: colour image (only
        while the view is open) + its detections, drawn one control step after the scan.
        The image is stabilised like a gimbal (camera_smoothing.py): walking turned the head
        camera ±2-4° and rolled it ±1.5° between frames. Display only: navigation used the
        real camera, and the detection boxes are moved into the stabilised view."""
        if self.camera is None:
            return
        view = self._stabilised_view()
        if self._view_wait is None:
            return
        if self._view_wait > 0:
            self._view_wait -= 1
            return
        self._view_wait = None
        rgb, detections = None, self.detections
        if self.runtime.camera_view_open:
            rgb = self.camera.capture_rgb(view)
            detections = self._boxes_in_view(view)
        self.runtime.publish_perception_frame(rgb, detections, self.timing_ms)

    def _stabilised_view(self):
        """(position, R) of the head camera with smoothed heading / pitch, no roll."""
        position, R = self.camera.pose()
        forward = -R[:, 2]
        steps = self.runtime.steps
        dt = 0.0 if self._view_step is None else (steps - self._view_step) * self.runtime.control_dt
        self._view_step = steps
        angles = (math.atan2(forward[1], forward[0]), math.asin(float(np.clip(forward[2], -1.0, 1.0))))
        position, (yaw, pitch) = self._view_smoother.update(position, angles, dt)
        return position, level_camera_axes(yaw, pitch)

    def _boxes_in_view(self, view):
        """The last scan's detections with their boxes re-projected into `view`."""
        cam = self.camera
        out = []
        for det in self.detections:
            x0, y0, x1, y1 = det["bbox_xyxy"]
            corners = [cam.to_world(u, v, det["depth_m"], self._scan_pose) for u, v in ((x0, y0), (x1, y0), (x0, y1), (x1, y1))]
            uv = cam.project(np.array(corners), view)
            if np.isnan(uv).any():
                continue
            u0, v0 = np.clip(uv.min(axis=0), 0, [cam.width - 1, cam.height - 1])
            u1, v1 = np.clip(uv.max(axis=0), 0, [cam.width - 1, cam.height - 1])
            if u1 - u0 >= 2 and v1 - v0 >= 2:
                out.append(dict(det, bbox_xyxy=[int(round(u0)), int(round(v0)), int(round(u1)), int(round(v1))]))
        return out

    def reset(self):
        """Forget every observation (robot relocalised / reset)."""
        self._view_wait = None
        self._view_smoother.reset()
        self._view_step = None
        if self.costmap is not None:
            self.costmap.reset()
        if self.tracker is not None:
            self.tracker.tracks = []
        self.obstacles = []

    def close(self):
        if self.camera is not None:
            self.camera.close()


class MujocoRuntime:
    """Complete MuJoCo simulation runtime compatible with MultiRouteController, Perception, and Agent Bridge."""
    def __init__(
        self,
        agent_bridge=True,
        bridge_host="127.0.0.1",
        bridge_port=8765,
        rebuild_scene=False,
        enable_perception=False,
        hands=None,
    ):
        # Robot hands: "inspire" (Inspire RH56DFTP, real robot) or "rubber" (original model).
        # None = the saved setting (configs/robot_hands.json, changed from the control panel).
        self.hands = hands if hands is not None else load_hands_setting()
        if self.hands not in HAND_OPTIONS:
            raise ValueError(f"Unknown hands {self.hands!r}")
        self.restart_requested = False         # set when the hands are changed: the launcher restarts
        self.factory_cfg = json.loads((ROOT / "configs/factory_v2.json").read_text(encoding="utf-8-sig"))
        self.loco_cfg = json.loads((ROOT / self.factory_cfg["locomotion_config"]).read_text(encoding="utf-8-sig"))
        self.stage = None
        self.timeline = _SimpleTimeline()
        self.keys = _ManualDriveKeys()
        self.fault = None
        self.steps = 0
        self.fps = 50.0
        self.last_inference_ms = 0.0
        self.gpu_samples = []
        self.camera_mode = "free"
        self._follow_smoother = PoseSmoother()   # viewer follow camera
        self._follow_step = None
        self._overview_pending = False
        self.status_message = "Ready (Camera: FREE — Space=Khóa/Bỏ khóa camera | WASD/Mũi tên=Lái)"
        self.ui_actions = queue.Queue()
        self._stop_event = threading.Event()
        self._headless = True
        self.directory = ROOT / "logs/mujoco_runs" / datetime.now().strftime("%Y%m%d_%H%M%S")
        self.directory.mkdir(parents=True, exist_ok=True)
        self._mujoco_blockers = None

        # Perception state (Head Camera + YOLO ONNX)
        self.enable_perception = enable_perception
        self._renderer = None
        self._yolo_worker = None
        self._last_cam_step = -999
        self.latest_head_rgb = None
        self.camera_view_open = False     # set by the panel's camera window: draw colour images
        self.latest_detections = []
        self.perception_status = "OFF"
        self._frame_lock = threading.Lock()
        self.perception_cfg = json.loads((ROOT / "configs/perception.json").read_text(encoding="utf-8"))

        scene_path = scene_xml(self.hands)
        if rebuild_scene or not scene_path.is_file():
            scene_path = build_office_scene(hands=self.hands)
        # Objects to pick up (water bottle) only when manipulation is enabled (configs/manipulation.json).
        self.scene_objects = enabled_objects()
        self._placed = {}                      # object id -> (x, y, z) where the control panel put it
        self._given = set()                    # ids of the objects handed over to a person (hidden)
        self._seen = {}                        # object id -> base (x, y, z) where the robot last saw / put it
        self._locator = None                   # head-camera object locator (perception/object_locator.py)
        self.model = load_scene_model(scene_path, self.scene_objects)
        if mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "blocker_box_0") < 0:
            # Scene generated before movable test boxes existed: rebuild once.
            self.model = load_scene_model(build_office_scene(hands=self.hands), self.scene_objects)
        # object id -> {geom: its own group}: what a handed-over (hidden) object gets back.
        self._object_groups = {}
        for obj in self.scene_objects:
            bid = self.model.body(body_name(obj)).id
            self._object_groups[obj["id"]] = {int(g): int(self.model.geom_group[g])
                                              for g in np.flatnonzero(self.model.geom_bodyid == bid)}
        self.data = mujoco.MjData(self.model)
        self.physics_dt = float(self.model.opt.timestep)
        self.control_hz = int(self.loco_cfg["control_hz"])
        self.control_dt = 1.0 / self.control_hz
        self.decimation = max(1, int(round(self.control_dt / self.physics_dt)))

        self.articulation = MujocoArticulation(self.model, self.data, self.loco_cfg["policy_joint_names"])
        # RL Locomotion or SONIC, chosen in the control panel (controllers/locomotion_switch.py).
        self.policy = LocomotionSwitch(self, G1MjlabLocomotion(self.articulation, self.loco_cfg))
        self.reset_robot()

        self.patrol = MultiRouteController(self)
        self.greeting = ArrivalGreeting(self)
        # Picking up the water bottle: one per controller, the active one is self.grasp.
        self.grasps = {"rl": RlBottleGrasp(self), "sonic": SonicBottleGrasp(self)}
        self.fetch = FetchTask(self)            # ... and bringing it to another desk
        # Desks an object can be put on from the control panel: [(location_id, display name, area)].
        self._object_desks = [(loc, self.fetch._location(loc)[2], area)
                              for loc, area in desk_areas(self.model, self.data).items()]
        self._desk_names = {loc: name for loc, name, _ in self._object_desks}
        self.agent_session = AgentSession(self.patrol, bridge_host, bridge_port) if agent_bridge else None
        if self.agent_session:
            self.agent_session.publish()
        if self.enable_perception:
            self._init_perception()

    def _init_perception(self):
        if self.perception_cfg.get("navigation_source") == "perception":
            # The navigation camera (PerceptionObstacleDetector) feeds the panel.
            self.perception_status = "Lidar+Camera (navigation)"
            return
        try:
            self._renderer = mujoco.Renderer(self.model, height=180, width=320)
            self.perception_status = "Head Camera ON"
        except Exception as exc:
            logging.warning("Head camera renderer unavailable: %s", exc)
            self.perception_status = f"Camera error: {exc}"
            return
        try:
            from perception.yolo_config import load_config as load_yolo_config
            from perception.yolo_detector import YoloOnnx, YoloWorker
            ycfg = load_yolo_config()
            ycfg["provider"] = "cpu"
            detector = YoloOnnx(ycfg)
            self._yolo_worker = YoloWorker(detector, target_hz=4.0)
            self.perception_status = f"Head Camera + YOLO ({detector.provider})"
        except Exception as exc:
            logging.warning("YOLO detector unavailable: %s", exc)
            self.perception_status = f"Head Camera ON (YOLO off: {exc})"

    def _update_perception(self):
        if isinstance(getattr(getattr(self, "patrol", None), "detector", None), PerceptionObstacleDetector):
            return  # the navigation camera already publishes the panel frame
        if self._renderer is None or (self.steps - self._last_cam_step) < 5:
            return
        self._last_cam_step = self.steps
        try:
            self._renderer.update_scene(self.data, camera="head_camera")
            rgb = self._renderer.render().copy()
            detections = []
            footer = "Head Camera 320x180"
            if self._yolo_worker is not None:
                self._yolo_worker.submit(rgb, {"sim_time": self.steps * self.control_dt})
                res = self._yolo_worker.result
                if res is not None:
                    detections = list(res.get("detections") or [])
                    ms = res.get("timing", {}).get("inference_ms", 0.0)
                    footer = f"YOLO: {len(detections)} obj ({ms:.0f}ms)"
            if detections:
                annotated = annotate(rgb, detections, footer=footer)
            else:
                annotated = rgb
            with self._frame_lock:
                self.latest_head_rgb = annotated
                self.latest_detections = detections
        except Exception as exc:
            self.perception_status = f"Render err: {exc}"

    def get_perception_view(self):
        """Detached data for the camera window: costmap snapshot, tracked
        obstacles, robot pose and sensor stats (read-only references)."""
        det = getattr(getattr(self, "patrol", None), "detector", None)
        x, y, yaw = pose(self.last_state)
        return {
            "costmap": getattr(det, "costmap_snapshot", None),
            "obstacles": list(getattr(det, "obstacles", []) or []),
            "robot": (x, y, yaw),
            "lidar_points": getattr(det, "lidar_points", 0),
            "timing_ms": getattr(det, "timing_ms", 0.0),
            "source": getattr(det, "mode", ""),
        }

    def get_head_frame(self):
        with self._frame_lock:
            return self.latest_head_rgb, list(self.latest_detections)

    def scan_free_space(self, map_config):
        """One-off 'scan' of the static office geometry into a free-floor map
        (stands in for a lidar/SLAM map on the real robot). Cached per run."""
        if getattr(self, "_free_space", None) is None:
            from navigation.free_space import FreeSpace
            mujoco.mj_forward(self.model, self.data)
            z = map_config.get("obstacle_height_range_m", [0.06, 1.9])
            self._free_space = FreeSpace.from_mujoco(self.model, self.data, z_range=tuple(z))
        return self._free_space

    def make_detector(self, map_config):
        if self.perception_cfg.get("navigation_source") == "perception":
            return PerceptionObstacleDetector(self, map_config, self.perception_cfg)
        return MujocoObstacleDetector(self, map_config)

    def make_blockers(self, nav):
        return MujocoBlockerHumans(self, nav)

    def make_boxes(self, nav):
        return MujocoBlockerBoxes(self, nav)

    def publish_perception_frame(self, rgb, detections, timing_ms):
        """Panel view of what the navigation camera saw (boxes + distance). Without an
        image (camera view closed) only the detections are updated."""
        ids = {"person": 0, "chair": 1, "table": 2, "box": 3}
        rows = [{"class_id": ids.get(d["label"], 0), "class_name": f"{d['label']} {d['depth_m']:.1f}m",
                 "confidence": d["confidence"], "bbox_xyxy": d["bbox_xyxy"]} for d in detections]
        frame = None
        if rgb is not None:
            frame = annotate(rgb, rows, footer=f"Camera+Lidar: {len(detections)} obj ({timing_ms:.0f} ms)") if rows else rgb
        with self._frame_lock:
            if frame is not None:
                self.latest_head_rgb = frame
            self.latest_detections = rows
        self.perception_status = f"Lidar+Camera ON ({timing_ms:.0f} ms)"

    def reset_robot(self):
        mujoco.mj_resetData(self.model, self.data)
        spawn = self.factory_cfg["robot_spawn"]
        sx, sy, _ = spawn["position_from_marker_m"]
        yaw = math.radians(spawn["heading_deg"])
        self.data.qpos[0:3] = [sx, sy, 0.80]
        self.data.qpos[3:7] = [math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]
        self.data.qpos[self.articulation.qpos_adr] = self.policy.default
        self.data.qvel[:] = 0.0
        self.data.ctrl[self.articulation.act_ids] = self.policy.default
        apply_hand_pose(self.model, self.data)              # Inspire fingers: relaxed hand
        for obj in self.scene_objects:
            self._unhide_object(obj)                        # an object handed over is back on its desk ...
            if obj["id"] in self._placed:                   # ... or where the panel put it
                self._set_object_pose(obj, *self._placed[obj["id"]], forward=False)
                self._seen.pop(obj["id"], None)
        mujoco.mj_forward(self.model, self.data)
        self.policy.reset()
        self.fault = None
        for _ in range(12):
            self.policy.step([0.0, 0.0, 0.0])
            for _ in range(self.decimation):
                mujoco.mj_step(self.model, self.data)
        self.last_state = self.policy.feedback.read_feedback()
        if hasattr(self, "patrol") and self.patrol is not None:
            self.patrol.on_robot_reset()
        if hasattr(self, "greeting") and self.greeting is not None:
            self.greeting.cancel()
        if getattr(self, "grasps", None) is not None:
            self.fetch.cancel("reset")
            for grasp in self.grasps.values():
                grasp.cancel()

    @property
    def grasp(self):
        """The bottle grasp of the active controller (RlBottleGrasp / SonicBottleGrasp). Switching controllers is
        refused while the hand holds or handles something (LocomotionSwitch.switch_blocker)."""
        return self.grasps[self.policy.active_name]

    def select_controller(self, name):
        """Switch between RL Locomotion and SONIC (simulation thread only)."""
        try:
            self.status_message = self.policy.select(name)
        except ValueError as exc:
            self.status_message = str(exc)
        return self.policy.active_name

    def _check_fall(self, state):
        z = state["base_position_m"][2]
        if not math.isfinite(z) or z < 0.42:
            self.fault = f"Robot fell or base height invalid (z={z:.2f}m)"

    def post_action(self, fn):
        """Queue a callable(runtime) to run safely on the simulation thread."""
        self.ui_actions.put(fn)

    def manual_speeds(self):
        """Return (fwd, back, strafe, yaw) scaled to the user's current speed setting and clamped to policy limits."""
        v = float(self.patrol.config["local"]["max_speed_m_s"])
        fwd = min(float(self.policy.command_high[0]), max(0.12, v))
        back = min(abs(float(self.policy.command_low[0])), max(0.12, v * 0.7))
        strafe = min(float(self.policy.command_high[1]), max(0.12, v * 0.6))
        yaw = min(float(self.policy.command_high[2]), max(0.45, v * 0.85))
        return fwd, back, strafe, yaw

    def handle_key(self, key_name: str):
        """Handle manual driving & shortcut keys from either GLFW viewer or Tkinter panel."""
        k = key_name.upper()
        drive_dirs = {
            "W": (1, 0, 0),
            "UP": (1, 0, 0),
            "S": (-1, 0, 0),
            "DOWN": (-1, 0, 0),
            "A": (0, 0, 1),
            "LEFT": (0, 0, 1),
            "D": (0, 0, -1),
            "RIGHT": (0, 0, -1),
            "Q": (0, 1, 0),
            "E": (0, -1, 0),
        }
        if k in drive_dirs:
            dx, dy, dyaw = drive_dirs[k]
            def _drive(rt):
                if rt.patrol.mode != "MANUAL":
                    rt.patrol.stop("Manual key override")
                    rt.patrol.selector.select("MANUAL")
                rt.greeting.cancel()
                fwd, back, strafe, yaw = rt.manual_speeds()
                vx = fwd if dx > 0 else (-back if dx < 0 else 0.0)
                vy = strafe * dy
                vyaw = yaw * dyaw
                rt.keys.pulse(vx, vy, vyaw, f"Key {k}")
                rt.status_message = f"MANUAL ({k}): vx={vx:+.2f}, vy={vy:+.2f}, yaw={vyaw:+.2f}"
            self.post_action(_drive)
        elif k == "SPACE":
            def _toggle_cam(rt):
                if rt.camera_mode == "follow":
                    rt.camera_mode = "free"
                    rt.status_message = "Camera: FREE (đã bỏ khóa — xoay chuột tự do)"
                else:
                    rt.camera_mode = "follow"
                    rt.status_message = "Camera: FOLLOW (đã khóa bám theo robot)"
            self.post_action(_toggle_cam)
        elif k == "P":
            def _toggle_play(rt):
                if rt.timeline.is_playing():
                    rt.timeline.pause()
                    rt.status_message = "Simulation PAUSED"
                else:
                    rt.timeline.play()
                    rt.status_message = "Simulation RUNNING"
            self.post_action(_toggle_play)
        elif k == "X":
            def _stop(rt):
                rt.keys.stop("Key X stop")
                rt.patrol.stop("Key X stop")
                rt.greeting.cancel()
                rt.status_message = "STOPPED (X)"
            self.post_action(_stop)
        elif k == "R":
            def _reset(rt):
                rt.keys.clear("Reset")
                rt.patrol.stop("Reset")
                rt.patrol.selector.select("MANUAL")
                rt.reset_robot()
                rt.status_message = "Robot reset to ENTRY (Thang máy)"
            self.post_action(_reset)
        elif k == "F":
            def _toggle_f(rt):
                rt.camera_mode = "free" if rt.camera_mode == "follow" else "follow"
                rt.status_message = f"Camera: {rt.camera_mode.upper()}"
            self.post_action(_toggle_f)

    def _drain_ui_actions(self):
        while True:
            try:
                fn = self.ui_actions.get_nowait()
            except queue.Empty:
                break
            try:
                fn(self)
            except Exception as exc:
                self.status_message = f"Lỗi: {exc}"

    def _update_viewer_camera(self, viewer):
        if self.camera_mode == "follow":
            # Aimed from the smoothed pelvis pose: the raw one weaves with every step
            # (camera_smoothing.py), which swung the whole view.
            _, _, yaw = pose(self.last_state)
            dt = 0.0 if self._follow_step is None else (self.steps - self._follow_step) * self.control_dt
            self._follow_step = self.steps
            (x, y, z), (yaw,) = self._follow_smoother.update(self.last_state["base_position_m"], (yaw,), dt)
            viewer.cam.lookat[0] = x
            viewer.cam.lookat[1] = y
            viewer.cam.lookat[2] = max(0.75, z)
            viewer.cam.distance = 3.8
            viewer.cam.elevation = -22.0
            viewer.cam.azimuth = math.degrees(yaw) + 180.0
        elif self.camera_mode == "overview" and self._overview_pending:
            viewer.cam.lookat[:] = [10.0, 17.5, 0.5]
            viewer.cam.distance = 32.0
            viewer.cam.elevation = -65.0
            viewer.cam.azimuth = 90.0
            self._overview_pending = False
            self.camera_mode = "free"

    def step_once(self):
        self._drain_ui_actions()
        # Real-time Windows key polling (prevents GLFW from swallowing Arrow/WASD holds)
        live_key = _poll_windows_drive_keys(*self.manual_speeds()) if not self._headless else None
        if live_key is not None:
            if self.patrol.mode != "MANUAL":
                self.patrol.stop("Manual key override")
                self.patrol.selector.select("MANUAL")
            self.greeting.cancel()
            self.fetch.cancel("lái tay bằng bàn phím")
            self.grasp.abort("lái tay bằng bàn phím")
            self.keys.pulse(*live_key, "Live keyboard")
        running = self.timeline.is_playing()
        self.patrol.before_tick(running)
        if self.agent_session:
            self.agent_session.before()
        if running:
            if self.patrol.mode == "AUTO PATROL":
                cmd = self.patrol.command(self.control_dt)
            else:
                cmd = self.keys.current()
                guard = getattr(self.patrol, "manual_guard", None)
                if guard is not None:
                    cmd, braked = guard(list(cmd))
                    if braked and not getattr(self, "_manual_braked", False):
                        self.status_message = "MANUAL: tự phanh — phía trước có tường / vật cản / người"
                    self._manual_braked = braked
            self.greeting.observe_navigation()
            greet_cmd, greet_weight = self.greeting.step(self.control_dt)
            if greet_cmd is not None:
                cmd = greet_cmd
            fetch_cmd = self.fetch.step(self.control_dt)
            if fetch_cmd is not None:
                cmd = fetch_cmd                    # walking to / away from a desk
            grasp_cmd = self.grasp.step(self.control_dt)
            if grasp_cmd is not None:
                cmd = grasp_cmd                    # stand still while the hand works
            cmd = self.grasp.stand_command(cmd, self.control_dt)   # RL, the hand busy: held where it stands
            if self.fault:
                cmd = [0.0, 0.0, 0.0]
            t0 = time.perf_counter()
            arm_mask = arm_gesture = None
            if self.policy.uses_gesture_mask:
                arm_mask = self.grasp.arm_mask(self.policy.default)   # RL: the arm that holds / works hidden
                if arm_mask is not None:
                    self.articulation.set_gesture_mask(arm_mask)
                else:
                    self.greeting.update_policy_mask(self.articulation, self.policy.default, greet_weight)
            else:
                arm_gesture = self.grasp.arm_gesture()     # SONIC: the arm's IK / carry targets as a gesture
                if arm_gesture is not None:
                    self.policy.set_gesture(arm_gesture[0], 0.0 if self.fault else arm_gesture[1])
                else:
                    self.policy.set_gesture(self.greeting.gesture_targets(), 0.0 if self.fault else greet_weight)
            self.policy.step(cmd)
            self.articulation.set_gesture_mask(None)
            if (arm_mask is not None or arm_gesture is not None) and not self.fault:
                self.grasp.apply_arm(self.control_dt)
            elif greet_weight > 0.0 and not self.fault and self.policy.uses_gesture_mask:
                self.greeting.apply_upper_body_targets(self.articulation, self.data, greet_weight)
            self.last_inference_ms = (time.perf_counter() - t0) * 1000.0
            for _ in range(self.decimation):
                mujoco.mj_step(self.model, self.data)
            self.steps += 1
            for group in (self._mujoco_blockers, getattr(self, "_mujoco_boxes", None)):
                if group is not None:
                    group.advance(self.control_dt)
            self.last_state = self.policy.feedback.read_feedback()
            self._check_fall(self.last_state)
            if self.patrol.mode != "AUTO PATROL":
                # Keep lidar/camera (and the panel camera view) live while driving by hand.
                try:
                    self.patrol.refresh_obstacles()
                except Exception as exc:
                    self.perception_status = f"Perception error: {exc}"
            detector = self.patrol.detector
            if isinstance(detector, PerceptionObstacleDetector):
                detector.publish_view()
            if self.enable_perception:
                self._update_perception()
        if self.agent_session:
            self.agent_session.publish()

    def ui_snapshot(self):
        pos = self.last_state["base_position_m"]
        vel = self.last_state["base_linear_velocity_world_m_s"]
        _, _, yaw = pose(self.last_state)
        return {
            "x": pos[0],
            "y": pos[1],
            "z": pos[2],
            "speed": math.hypot(vel[0], vel[1]),
            "yaw_deg": math.degrees(yaw),
            "mode": self.patrol.mode,
            "controller": self.policy.active_label,
            "controller_id": self.policy.active_name,
            "state": self.patrol.scheduler.state,
            "route": self.patrol.active_route or self.patrol.selected_route(),
            "destination": self.patrol.destination or "—",
            "blockers": getattr(self.patrol.blockers, "count", 0),
            "obstacles": len(self.patrol.detector.obstacles),
            "fault": self.fault or "",
            "reason": self.patrol.reason,
            "status_message": self.status_message,
            "camera_mode": self.camera_mode,
            "playing": self.timeline.is_playing(),
            "perception_status": self.perception_status,
            "fps": self.fps,
            "inference_ms": self.last_inference_ms,
            "speed_setting": self.patrol.config["local"]["max_speed_m_s"],
            "speed_limit": getattr(self.patrol, "speed_limit", 0.22),
            "verified_speed": getattr(self.patrol, "verified_speed", 0.22),
            "behavior": getattr(self.patrol, "behavior", {}).get("state"),
            "avoidance": getattr(self.patrol, "avoid_mode", ""),
            "objects": self.object_info(),
            "fetch": {"step": self.fetch.phase_label or ("Đưa chai cho người nhận" if self.grasp.giving else None),
                      "result": self.fetch.result,
                      "carry_pose": self.grasp.carry_pose_name if self.grasp.holding is not None else None},
        }

    def request_hands(self, kind):
        """Switch Inspire <-> rubber hands: saves the choice and stops this run; the launcher
        (scripts/run_mujoco_sim.py) starts the simulation again with the new robot model."""
        if kind not in HAND_OPTIONS:
            raise ValueError(f"Loại tay không hợp lệ: {kind!r}")
        if kind == self.hands:
            self.status_message = f"Robot đang dùng {HAND_OPTIONS[kind]}"
            return False
        save_hands_setting(kind)
        return self._restart(f"Đổi sang {HAND_OPTIONS[kind]}: đang khởi động lại mô phỏng…")

    def request_manipulation(self, enabled):
        """Water bottle in the simulation on / off (control panel): saves configs/manipulation.json and stops
        this run like a hands switch; the launcher starts again (the object is compiled into the model)."""
        enabled = bool(enabled)
        if enabled == bool(self.scene_objects):
            self.status_message = "Chai nước " + ("đã có trong mô phỏng" if enabled else "đang tắt")
            return False
        save_enabled(enabled)
        return self._restart(("Thêm" if enabled else "Bỏ") + " chai nước: đang khởi động lại mô phỏng…")

    def _restart(self, message):
        """Stop this run; the launcher (scripts/run_mujoco_sim.py) starts it again with the saved setting."""
        self.status_message = message
        self.restart_requested = True
        self._stop_event.set()
        return True

    def object_desks(self):
        """Desks an object can be put on: [(location_id, display name, area)], area as desk_areas gives it."""
        return list(self._object_desks)

    def object_info(self):
        """Live state of each object for the control panel: [{id, name, x, y, z, tilt_deg, where, given}]; where =
        the desk it stands on, "trong tay robot", "dưới sàn", "đã đưa cho người nhận", or "" (anywhere else)."""
        out = []
        for obj in self.scene_objects:
            base, tilt = self.grasp.object_pose(obj)
            given = obj["id"] in self._given
            if given:
                where = "đã đưa cho người nhận"
            elif self.grasp.holding is obj:
                where = "trong tay robot"
            elif base[2] < 0.3:
                where = "dưới sàn"
            else:
                where = self._desk_names.get(self.object_location(obj), "")
            out.append(dict(id=obj["id"], name=display_name(obj), x=float(base[0]),
                            y=float(base[1]), z=float(base[2]), tilt_deg=float(tilt), where=where, given=given))
        return out

    def on_object_given(self, obj):
        """BottleGrasp.hand_over: the person took the object from the opened hand. In the simulation it leaves
        the office (GIVEN_PARK_XY, HIDDEN_GROUP) until the control panel stands it on a desk again."""
        self._hide_object(obj)
        self.fetch.result = (True, f"Đã đưa {display_name(obj)} cho người nhận.")

    def object_handed_over(self, obj):
        """True after the object was handed over to a person (until it is put on a desk again)."""
        return obj["id"] in self._given

    def _hide_object(self, obj):
        self._given.add(obj["id"])
        for g in self._object_groups[obj["id"]]:
            self.model.geom_group[g] = HIDDEN_GROUP
        self._set_object_pose(obj, *GIVEN_PARK_XY, 0.0)

    def _unhide_object(self, obj):
        if obj["id"] in self._given:
            self._given.discard(obj["id"])
            for g, group in self._object_groups[obj["id"]].items():
                self.model.geom_group[g] = group

    def _desk_at(self, x, y, z=None):
        """location_id of the desk whose top is under (x, y) (and at height z, when given), or None."""
        return next((loc for loc, _, a in self._object_desks
                     if a["desk"][0] <= x <= a["desk"][1] and a["desk"][2] <= y <= a["desk"][3]
                     and (z is None or abs(z - a["z"]) < 0.05)), None)

    def object_belief(self, obj):
        """(location_id, base position) where the robot believes the object stands: where it last saw it (head
        camera) or put it down, else its own place (object_home). The fetch task walks there and looks."""
        if obj["id"] not in self._seen:
            return self.object_home(obj)
        base = self._seen[obj["id"]].copy()
        return self._desk_at(base[0], base[1]) or obj["location_id"], base

    def remember_object(self, obj, base):
        self._seen[obj["id"]] = np.asarray(base, dtype=float).copy()

    def locate_object(self, obj, expect=None):
        """One head-camera frame: where obj stands (perception/object_locator.py locate()), or None."""
        if self._locator is None:
            from perception.object_locator import ObjectLocator
            self._locator = ObjectLocator(self.model, self.data, self.perception_cfg["camera"])
        return self._locator.locate(obj, expect)

    def object_location(self, obj):
        """location_id of the desk the object stands on now (simulation ground truth: its base on that desk
        top, not in the hand), or None. The fetch task picks it up there."""
        if self.grasp.holding is obj or obj["id"] in self._given:
            return None
        base, _ = self.grasp.object_pose(obj)
        return self._desk_at(*base)

    def object_home(self, obj):
        """(location_id, base position) of the object's own place ("chỗ cũ"): where the control panel last put
        it, else where configs/manipulation.json has it. Fetching it RETURN_HOME brings it back there."""
        if obj["id"] in self._placed:
            x, y, z = self._placed[obj["id"]]
        else:
            (x, y), z = obj["position_m"], float(obj["surface_z_m"])
        return self._desk_at(x, y) or obj["location_id"], np.array([x, y, z], dtype=float)

    def place_object(self, obj_id, x, y, location_id=None):
        """Stand an object upright at (x, y) on a desk top (control panel, simulation thread): on the desk
        location_id, or any desk. Returns the status message; raises ValueError (the reason) when refused."""
        obj = next((o for o in self.scene_objects if o["id"] == obj_id), None)
        if obj is None:
            raise ValueError('chưa có chai nước trong mô phỏng: tích "Có chai nước trong mô phỏng" trước.')
        if self.fetch.active or self.grasp.busy:
            raise ValueError("robot đang gắp / cầm / mang chai: đợi xong hoặc bấm STOP rồi mới đặt lại.")
        x, y = float(x), float(y)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("toạ độ không hợp lệ.")
        desks = [d for d in self._object_desks if location_id is None or d[0] == location_id]
        if not desks:
            raise ValueError(f"không có bàn {location_id}.")
        eps = 1e-6
        hit = next((d for d in desks if d[2]["x"][0] - eps <= x <= d[2]["x"][1] + eps
                    and d[2]["y"][0] - eps <= y <= d[2]["y"][1] + eps), None)
        if hit is None:
            ranges = "; ".join(f"{name}: X {a['x'][0]:.2f} … {a['x'][1]:.2f}, Y {a['y'][0]:.2f} … {a['y'][1]:.2f}"
                               for _, name, a in desks)
            raise ValueError(f"({x:.2f}, {y:.2f}) không nằm trên phần mặt bàn robot với tới được ({ranges}).")
        loc, name, area = hit
        self._placed[obj["id"]] = (x, y, area["z"])
        self._seen.pop(obj["id"], None)                     # the operator says where it is now
        self._unhide_object(obj)                            # handed over before: back in the office
        self._set_object_pose(obj, x, y, area["z"])
        self.status_message = (f"Đã đặt {display_name(obj)} lên {name} "
                               f"tại X {x:.2f}, Y {y:.2f}, Z {area['z']:.3f} m.")
        return self.status_message

    def _set_object_pose(self, obj, x, y, z, forward=True):
        """Object standing upright, at rest, its base at (x, y, z)."""
        j = int(self.model.body(body_name(obj)).jntadr[0])
        qa, da = int(self.model.jnt_qposadr[j]), int(self.model.jnt_dofadr[j])
        self.data.qpos[qa:qa + 7] = [x, y, z, 1.0, 0.0, 0.0, 0.0]
        self.data.qvel[da:da + 6] = 0.0
        if forward:
            mujoco.mj_forward(self.model, self.data)

    def operator_settings(self):
        """Operator choices carried over a restart (hands switch): speed setting, controller, where each object
        stands upright on a desk (put there from the panel or brought by the robot) and its own place."""
        objects = {}
        for obj in self.scene_objects:
            base, tilt = self.grasp.object_pose(obj)
            if tilt < 10.0 and self.object_location(obj) is not None:
                objects[obj["id"]] = tuple(float(v) for v in base)
        return {"speed": float(self.patrol.config["local"]["max_speed_m_s"]),
                "controller": self.policy.active_name, "objects": objects, "homes": dict(self._placed),
                "given": sorted(self._given)}

    def restore_operator_settings(self, settings):
        """Re-apply operator_settings() of the previous run (before run(), robot standing at spawn).
        Without this the restart silently fell back to 0.22 m/s and RL Locomotion."""
        settings, notes = settings or {}, []
        speed = settings.get("speed")
        if speed is not None:
            try:
                self.patrol.set_speed(float(speed))
            except ValueError as exc:
                notes.append(str(exc))
        name = settings.get("controller")
        if name and name != self.policy.active_name:
            try:
                self.policy.select(name)
            except ValueError as exc:
                notes.append(str(exc))
        placed = settings.get("objects") or {}
        homes = settings.get("homes") or {}
        given = set(settings.get("given") or ())
        for obj in self.scene_objects:                      # the water bottle stays on the desk it was on
            if obj["id"] in homes:
                self._placed[obj["id"]] = tuple(homes[obj["id"]])
            if obj["id"] in placed:
                self._set_object_pose(obj, *placed[obj["id"]])
            elif obj["id"] in given:                        # ... or with the person it was handed to
                self._hide_object(obj)
        speed_now = float(self.patrol.config["local"]["max_speed_m_s"])
        self.status_message = (f"Giữ thiết lập cũ: tốc độ {speed_now:.2f} m/s, {self.policy.active_label}"
                               + (" — " + "; ".join(notes) if notes else ""))
        return not notes

    def close(self):
        self._stop_event.set()
        if self._yolo_worker is not None:
            self._yolo_worker.running = False
            self._yolo_worker.wake.set()
        if self._renderer is not None:
            try:
                self._renderer.close()
            except Exception:
                pass
        if self.agent_session:
            self.agent_session.close()
        if hasattr(self.patrol.detector, "close"):
            self.patrol.detector.close()
        if self._locator is not None:
            self._locator.close()
        if hasattr(self.patrol, "log") and self.patrol.log:
            try:
                self.patrol.log.close()
            except Exception:
                pass

    def run(self, headless=False, duration_s=0.0, with_panel=False):
        self._headless = bool(headless)
        start_wall = time.perf_counter()
        panel_thread = None
        if with_panel and not headless:
            from controllers.mujoco_panel import launch_panel_thread
            panel_thread = launch_panel_thread(self)
        try:
            if headless:
                while not self._stop_event.is_set():
                    self.step_once()
                    if duration_s > 0 and (self.steps * self.control_dt) >= duration_s:
                        break
            else:
                def on_key(keycode):
                    key_lookup = {
                        GLFW_KEY_UP: "UP",
                        GLFW_KEY_DOWN: "DOWN",
                        GLFW_KEY_LEFT: "LEFT",
                        GLFW_KEY_RIGHT: "RIGHT",
                        ord(" "): "SPACE",
                    }
                    name = key_lookup.get(keycode)
                    if name is None and 32 <= keycode < 127:
                        name = chr(keycode).upper()
                    if name:
                        self.handle_key(name)

                fps_t0 = time.perf_counter()
                fps_steps0 = self.steps
                with mujoco.viewer.launch_passive(
                    self.model,
                    self.data,
                    key_callback=on_key,
                    show_left_ui=False,
                    show_right_ui=False,
                ) as viewer:
                    sx, sy, _ = self.factory_cfg["robot_spawn"]["position_from_marker_m"]
                    viewer.cam.lookat[:] = [sx + 0.8, sy + 0.5, 0.9]
                    viewer.cam.distance = 4.6
                    viewer.cam.elevation = -24.0
                    viewer.cam.azimuth = 35.0
                    pacer = RealtimePacer(self.control_dt)
                    pacer.reset()
                    last_sync = -1.0
                    while viewer.is_running() and not self._stop_event.is_set():
                        self.step_once()
                        now = time.perf_counter()
                        if pacer.slack() > 0.0 or now - last_sync >= VIEWER_MAX_GAP_S:
                            last_sync = now
                            self._update_viewer_camera(viewer)
                            viewer.sync()
                            now = time.perf_counter()
                        if now - fps_t0 >= 1.0:
                            self.fps = (self.steps - fps_steps0) / (now - fps_t0)
                            fps_t0 = now
                            fps_steps0 = self.steps
                        if duration_s > 0 and (now - start_wall) >= duration_s:
                            break
                        pacer.wait()
        finally:
            self.close()
            if panel_thread is not None:
                panel_thread.join(timeout=1.0)
