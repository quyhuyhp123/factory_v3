"""Fetch an object and bring it to a desk, e.g. the water bottle from anh Phong's desk to anh Vũ's: SONIC only.

Phases, each bounded by a timeout. Anything wrong ends the task with a reason. A bottle already in
the hand stays held: BottleGrasp keeps it at the carrying pose, and place() can still put it down.
  GO_PICK         navigation (free planning) to PRE_STANCE_M straight behind the pick stance, facing the
                  desk. The stance: the zone's arrival heading for the object's desk (location_id in
                  configs/manipulation.json), the object ahead of the right shoulder, mid reach window
  APPROACH_PICK   the short walk forward onto the stance, then standing still SETTLE_S. The stance is
                  inside the desk's inflated costmap, out of the path planner's reach: a slow pose
                  controller walks it, and meanwhile navigation monitors only the robot's own state (at_desk)
  PICK            BottleGrasp.pick
  BACK_OFF        straight back BACK_OFF_M, out of the desk's costmap
  GO_PLACE        navigation to behind the place stance at CARRY_SPEED_M_S, turning at CARRY_YAW_RATE_RAD_S
                  (the arm held by the carry gesture); the place spot is the destination's in
                  configs/manipulation.json place_spots
  APPROACH_PLACE  onto the place stance
  PLACE           BottleGrasp.place
  LEAVE           straight back BACK_OFF_M, done
"""
import math

import numpy as np

from controllers.bottle_grasp import REACH_FWD_M, REACH_RIGHT_M
from controllers.manipulation_objects import load_config

STANCE_FWD_M = sum(REACH_FWD_M) / 2.0        # the object this far ahead of the pelvis at the stance ...
STANCE_RIGHT_M = sum(REACH_RIGHT_M) / 2.0    # ... and this far to its right
PRE_STANCE_M = 0.40                          # navigation brings the robot here: straight behind the stance,
                                             # facing the desk, so the approach is a short walk forward. SONIC
                                             # takes slow sideways steps badly: from 20 cm to the side it
                                             # stalled 8 cm off, stepping in place until the bottle fell
TOL = (0.03, 0.05, math.radians(3.0))        # walk until this close (along / across the heading, yaw) ...
ACCEPT = (0.05, 0.07, math.radians(6.0))     # ... and, standing still, accept this: inside the reach window
LOOSE = (0.06, 0.08, math.radians(6.0))      # backing off, back to the pre-stance
APPROACH_SPEED_M_S = (0.10, 0.20)            # min / max: SONIC takes no step below ~0.1 m/s
APPROACH_GAIN = 0.8                          # 1/s
TURN_GAIN, TURN_MAX = 1.2, 0.4               # rad/s per rad, rad/s
TURN_FIRST_RAD = math.radians(20.0)          # heading further off than this: turn in place first
STALL_S = 3.0                                # no progress this long: stop and judge where it stands
VEL_TAU_S = 0.4                              # low-pass of the measured walking velocity (gait sway) for the
                                             # stop lead: SONIC walks on after a stop command, so the pose
                                             # controller judges where the robot will come to rest (it
                                             # overshot the stance 5-8 cm at 0.15 m/s and retried) ...
STOP_LEAD_FRACTION = 0.5                     # ... at this fraction of the policy's stop_lead_s: at approach
                                             # speeds it coasts 0-6 cm, about half the walking-speed figure
SETTLE_S = 1.0
QUIET_SPEED_M_S = 0.04
APPROACH_RETRIES = 2                         # not accepted: back to the pre-stance and in again
APPROACH_TIMEOUT_S = 45.0
BACK_OFF_M = 0.35
CARRY_SPEED_M_S = 0.35                       # navigation speed while carrying (MuJoCo trials at 0.35 m/s)
CARRY_YAW_RATE_RAD_S = 0.5                   # free-trip turn rate while carrying (navigation.json: 0.9): SONIC
                                             # overshot a 90 deg turn by 30 deg both ways at 0.9 and walked on
                                             # skewed into anh Phong's desk, stuck within 5 cm of it
NAV_START_S = 10.0                           # a trip that has not started by then failed
TRIP_TIMEOUT_S = 240.0
HAND_TIMEOUT_S = 90.0
NAV_IDLE = ("IDLE", "STOPPED", "ARRIVED", "FAULT")
AT_DESK = ("APPROACH_PICK", "PICK", "BACK_OFF", "APPROACH_PLACE", "PLACE", "LEAVE")


def _wrap(a):
    return math.remainder(a, math.tau)


def place_spots(cfg=None):
    """Destination location_id -> world position of the object's base there (x, y, desk top z)."""
    cfg = load_config() if cfg is None else cfg
    return {k: np.array([*v["position_m"], v["surface_z_m"]], dtype=float) for k, v in cfg.get("place_spots", {}).items()}


class FetchTask:
    """State machine stepped by the runtime each control step, before BottleGrasp."""

    def __init__(self, runtime):
        self.runtime = runtime
        self.phase = None
        self.result = None            # last finished task: (ok, message)
        self.obj = None
        self.dest = None
        self.t = 0.0
        self._speed = None
        self._yaw_rate = None
        self._v = np.zeros(2)         # low-passed walking velocity (world), see VEL_TAU_S

    @property
    def active(self):
        return self.phase is not None

    @property
    def at_desk(self):
        """Standing at / stepping to or from a desk: inside its inflated footprint on purpose (the
        navigation monitor then checks only the robot's own state)."""
        return self.phase in AT_DESK

    # ------------------------------------------------------------------ commands
    def can_start(self):
        """None if a fetch may start now, else the reason (Vietnamese, for the operator)."""
        if self.active:
            return "Robot đang mang đồ."
        grasp = self.runtime.grasp
        if grasp.active:
            return "Robot đang cầm/đặt đồ."
        reason = grasp.can_start()
        if reason:
            return reason
        if getattr(self.runtime, "patrol", None) is None:
            return "Không có bộ điều hướng."
        return None

    def start(self, object_id, destination, position=None):
        """Bring object_id to the destination (semantic location_id). position: world (x, y, z) of the
        object's base there; default the destination's place spot. Returns None or the refusal."""
        reason = self.can_start()
        if reason:
            return reason
        rt = self.runtime
        obj = next((o for o in getattr(rt, "scene_objects", []) if o["id"] == object_id), None)
        if obj is None:
            return f"Không có đồ vật '{object_id}' (cầm nắm đang tắt trong configs/manipulation.json?)."
        spot = np.asarray(position, dtype=float) if position is not None else place_spots().get(destination)
        if spot is None:
            return f"Chưa có chỗ đặt đồ ở {destination} (configs/manipulation.json place_spots)."
        holding = rt.grasp.holding
        if holding is not None and holding["id"] != object_id:
            return f"Tay đang cầm {holding.get('display_name', holding['id'])}."
        self.obj, self.dest, self.spot = obj, destination, spot
        self.dest_name = self._location(destination)[2]
        self.result = None
        self._stop_gen = getattr(rt.keys, "stop_generation", 0)
        self._enter("GO_PLACE" if holding is not None else "GO_PICK")
        return None

    def cancel(self, reason):
        """Stop where the robot is (a bottle in the hand stays held)."""
        if not self.active:
            return
        rt = self.runtime
        if self.phase in ("GO_PICK", "GO_PLACE") and rt.patrol.scheduler.state not in NAV_IDLE:
            rt.patrol.stop(reason)
        if rt.grasp.active:
            rt.grasp.abort(reason)
        self._finish(False, f"Dừng mang đồ: {reason}")

    # ------------------------------------------------------------------ phases
    def _location(self, location_id):
        """(goal, arrival heading or None, display name) of a semantic location."""
        try:
            goal, yaw, name, _ = self.runtime.patrol.resolve_semantic_goal(location_id)
            return goal, yaw, name
        except Exception:                                       # noqa: BLE001 - unknown id: the trip reports it
            return None, None, location_id

    def _stance(self, base, location_id):
        """Pelvis pose (x, y, yaw) with `base` ahead of the right shoulder, facing the desk."""
        _, yaw, _ = self._location(location_id)
        if yaw is None:
            x, y, _ = self._pose()
            yaw = math.atan2(base[1] - y, base[0] - x)
        c, s = math.cos(yaw), math.sin(yaw)
        fwd, left = np.array([c, s]), np.array([-s, c])
        xy = np.asarray(base[:2], float) - STANCE_FWD_M * fwd + STANCE_RIGHT_M * left
        return float(xy[0]), float(xy[1]), float(yaw)

    def _pose(self):
        from navigation.local_planner import pose
        return pose(self.runtime.last_state)

    def _enter(self, phase):
        self.phase, self.t = phase, 0.0
        self._v = np.zeros(2)
        rt, grasp = self.runtime, self.runtime.grasp
        name = self.obj.get("display_name", self.obj["id"])
        if phase in ("GO_PICK", "GO_PLACE"):
            if phase == "GO_PICK":
                loc, self.stance = self.obj["location_id"], self._stance(grasp.object_pose(self.obj)[0], self.obj["location_id"])
            else:
                loc, self.stance = self.dest, self._stance(self.spot, self.dest)
                self._speed = rt.patrol.config["local"]["max_speed_m_s"]
                rt.patrol.config["local"]["max_speed_m_s"] = min(self._speed, CARRY_SPEED_M_S)
                turning = rt.patrol.config.get("turning")
                if isinstance(turning, dict) and "yaw_rate_rad_s" in turning:
                    self._yaw_rate = turning["yaw_rate_rad_s"]
                    turning["yaw_rate_rad_s"] = min(self._yaw_rate, CARRY_YAW_RATE_RAD_S)
            self._nav_loc, self._nav_seen = loc, False
            try:
                if getattr(rt.patrol, "free_planning", False):
                    rt.patrol.navigate_to_point(*self._behind(self.stance, PRE_STANCE_M), label=loc)
                else:
                    rt.patrol.navigate_to_location(loc)
            except ValueError as exc:
                self._finish(False, f"Không đi tới {loc} được: {exc}")
                return
            rt.status_message = (f"Đang tới chỗ lấy {name}..." if phase == "GO_PICK"
                                 else f"Đang mang {name} tới {self.dest_name}...")
        elif phase in ("APPROACH_PICK", "APPROACH_PLACE"):
            if phase == "APPROACH_PICK":
                self.stance = self._stance(grasp.object_pose(self.obj)[0], self.obj["location_id"])
            else:
                self._restore_speed()
            self.goal = self.stance
            self._sub, self._sub_t, self._tries = "MOVE", 0.0, 0
            self._best, self._best_t = float("inf"), 0.0
            rt.status_message = "Đang vào chỗ đứng trước bàn..."
        elif phase == "PICK":
            reason = grasp.pick(self.obj)
            if reason:
                self._finish(False, reason)
        elif phase == "PLACE":
            reason = grasp.place(self.spot)
            if reason:
                self._finish(False, reason)
        elif phase in ("BACK_OFF", "LEAVE"):
            self.goal = self._behind(self._pose(), BACK_OFF_M)
            self._sub, self._sub_t = "MOVE", 0.0

    def _restore_speed(self):
        if self._speed is not None:
            self.runtime.patrol.config["local"]["max_speed_m_s"] = self._speed
            self._speed = None
        if self._yaw_rate is not None:
            self.runtime.patrol.config["turning"]["yaw_rate_rad_s"] = self._yaw_rate
            self._yaw_rate = None

    def _finish(self, ok, message):
        self._restore_speed()
        self.phase = None
        self.result = (ok, message)
        self.runtime.status_message = message

    @staticmethod
    def _behind(pose, dist):
        x, y, yaw = pose
        return x - dist * math.cos(yaw), y - dist * math.sin(yaw), yaw

    def _errors(self, goal):
        x, y, yaw = self._pose()
        gx, gy, gyaw = goal
        c, s = math.cos(yaw), math.sin(yaw)
        return c * (gx - x) + s * (gy - y), -s * (gx - x) + c * (gy - y), _wrap(gyaw - yaw)

    def _drive(self, goal, tol):
        """Pose controller toward goal (x, y, yaw): (body command, arrived within tol), judged from where the
        robot comes to rest when told to stop now (stop_lead_s x walking velocity ahead)."""
        ex, ey, eyaw = self._errors(goal)
        lead = STOP_LEAD_FRACTION * float(getattr(self.runtime.policy, "stop_lead_s", 0.0) or 0.0)
        if lead:
            yaw = self._pose()[2]
            c, s = math.cos(yaw), math.sin(yaw)
            ex -= lead * (c * self._v[0] + s * self._v[1])
            ey -= lead * (-s * self._v[0] + c * self._v[1])
        if abs(ex) <= tol[0] and abs(ey) <= tol[1] and abs(eyaw) <= tol[2]:
            return [0.0, 0.0, 0.0], True
        wz = 0.0 if abs(eyaw) <= tol[2] else max(-TURN_MAX, min(TURN_MAX, TURN_GAIN * eyaw))
        if abs(eyaw) > TURN_FIRST_RAD or (abs(ex) <= tol[0] and abs(ey) <= tol[1]):
            return [0.0, 0.0, wz], False
        dist = math.hypot(ex, ey)
        speed = min(APPROACH_SPEED_M_S[1], max(APPROACH_SPEED_M_S[0], APPROACH_GAIN * dist))
        return [speed * ex / dist, speed * ey / dist, wz], False

    def _approach(self, dt):
        """Walk onto self.stance and stand still there: (body command, done)."""
        if self._sub == "RETRY":                                  # back to the pre-stance, then in again
            cmd, there = self._drive(self._behind(self.stance, PRE_STANCE_M), LOOSE)
            if there:
                self._sub, self._best, self._best_t = "MOVE", float("inf"), 0.0
            return cmd, False
        if self._sub == "MOVE":
            cmd, there = self._drive(self.stance, TOL)
            ex, ey, _ = self._errors(self.stance)
            dist = math.hypot(ex, ey)
            self._best_t += dt
            if dist < self._best - 0.01:
                self._best, self._best_t = dist, 0.0
            if not there and self._best_t < STALL_S:
                return cmd, False
            self._sub, self._sub_t = "SETTLE", 0.0                # there, or no progress: judge standing still
        self._sub_t += dt
        v = self.runtime.last_state["base_linear_velocity_world_m_s"]
        if self._sub_t < SETTLE_S or (math.hypot(v[0], v[1]) > QUIET_SPEED_M_S and self._sub_t < 3.0 * SETTLE_S):
            return [0.0, 0.0, 0.0], False
        ex, ey, eyaw = self._errors(self.stance)
        if abs(ex) <= ACCEPT[0] and abs(ey) <= ACCEPT[1] and abs(eyaw) <= ACCEPT[2]:
            return [0.0, 0.0, 0.0], True
        self._tries += 1
        if self._tries > APPROACH_RETRIES:
            self._finish(False, f"Không vào được chỗ đứng trước bàn (lệch {ex * 100:.0f} cm trước/sau, "
                                f"{ey * 100:.0f} cm ngang, {math.degrees(eyaw):.0f} độ).")
        else:
            self._sub = "RETRY"
        return [0.0, 0.0, 0.0], False

    def step(self, dt):
        """Advance one control step; returns the body velocity command, or None (navigation drives)."""
        if not self.active:
            return None
        rt, grasp = self.runtime, self.runtime.grasp
        if rt.fault:
            self.cancel(f"robot lỗi ({rt.fault})")
            return None
        if getattr(rt.keys, "stop_generation", 0) != self._stop_gen:
            self.cancel("lệnh STOP")
            return [0.0, 0.0, 0.0]
        self.t += dt
        phase = self.phase
        if phase in ("GO_PLACE", "APPROACH_PLACE", "BACK_OFF") and grasp.holding is None and not grasp.active:
            self.cancel(grasp.result[1] if grasp.result else "chai không còn trong tay")
            return None
        if phase in ("GO_PICK", "GO_PLACE"):
            nav = rt.patrol
            state = nav.scheduler.state
            if state not in NAV_IDLE:
                self._nav_seen = True
            if state == "ARRIVED" and nav.destination == self._nav_loc and (self._nav_seen or self.t > 1.0):
                self._enter("APPROACH_PICK" if phase == "GO_PICK" else "APPROACH_PLACE")
            elif self._nav_seen and state in NAV_IDLE and state != "ARRIVED":
                self._finish(False, f"Dừng giữa đường: {nav.reason}")
            elif not self._nav_seen and self.t > NAV_START_S:
                self._finish(False, f"Không bắt đầu đi tới {self._nav_loc} được: {nav.reason}")
            elif self.t > TRIP_TIMEOUT_S:
                nav.stop("Quá thời gian")
                self._finish(False, f"Quá thời gian đi tới {self._nav_loc}.")
            return None
        if phase in ("APPROACH_PICK", "APPROACH_PLACE", "BACK_OFF", "LEAVE"):
            approach = phase.startswith("APPROACH")
            v = rt.last_state["base_linear_velocity_world_m_s"]
            self._v += (np.asarray(v[:2], float) - self._v) * min(1.0, dt / VEL_TAU_S)
            if approach and self.t > APPROACH_TIMEOUT_S:
                self._finish(False, "Quá thời gian vào chỗ đứng trước bàn.")
                return [0.0, 0.0, 0.0]
            if approach:
                cmd, done = self._approach(dt)
            else:
                cmd, done = self._drive(self.goal, LOOSE)
                done = done or self.t > APPROACH_TIMEOUT_S        # backed off as far as it goes
                if done:                                          # stand still before navigation takes over
                    self._sub_t = getattr(self, "_sub_t", 0.0) if self._sub == "SETTLE" else 0.0
                    self._sub = "SETTLE"
                    self._sub_t += dt
                    v = rt.last_state["base_linear_velocity_world_m_s"]
                    cmd = [0.0, 0.0, 0.0]
                    done = self._sub_t >= 3.0 * SETTLE_S or (self._sub_t >= 0.5 * SETTLE_S
                                                             and math.hypot(v[0], v[1]) < QUIET_SPEED_M_S)
            if done and self.active:
                nxt = {"APPROACH_PICK": "PICK", "APPROACH_PLACE": "PLACE", "BACK_OFF": "GO_PLACE"}.get(phase)
                if nxt is None:
                    name = self.obj.get("display_name", self.obj["id"])
                    self._finish(True, f"Đã mang {name} tới {self.dest_name}.")
                else:
                    self._enter(nxt)
            return cmd
        if phase in ("PICK", "PLACE"):
            if grasp.active:
                if self.t > HAND_TIMEOUT_S:
                    grasp.abort("quá thời gian")
                return None                                       # BottleGrasp commands the body
            ok = grasp.result is not None and grasp.result[0]
            if phase == "PICK" and ok and grasp.holding is not None:
                self._enter("BACK_OFF")
            elif phase == "PLACE" and ok and grasp.holding is None:
                self._enter("LEAVE")
            else:
                self._finish(False, grasp.result[1] if grasp.result else "Gắp/đặt không xong.")
            return [0.0, 0.0, 0.0]
        return None
