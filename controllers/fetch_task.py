"""Fetch an object and bring it to a desk, e.g. the water bottle from anh Phong's desk to anh Vũ's: on RL or SONIC,
each with its own grasp (controllers/rl_bottle_grasp.py, controllers/sonic_bottle_grasp.py).

Phases, each bounded by a timeout. Anything wrong ends the task with a reason. A bottle already in
the hand stays held: BottleGrasp keeps it at the carrying pose, and place() can still put it down.
  GO_PICK         navigation (free planning) to LOOK_M straight behind the pick stance, facing the desk.
                  The stance: the zone's arrival heading for the object's desk (location_id in
                  configs/manipulation.json), the object ahead of the right shoulder, mid reach window; the
                  object where the robot believes it stands (MujocoRuntime.object_belief: where it last saw it
                  or put it down, else its own place)
  LOOK            the short walk onto that look pose (navigation stops within its own tolerance), standing
                  still SETTLE_S, then the head camera finds the object (RGB-D + YOLO:
                  perception/object_locator.py), the median of LOOK_FRAMES frames. The stance from there on is
                  the one for where it was seen, and the hand picks it up there; its look pose further than
                  RENAV_M away: GO_PICK again (once), then LOOK again
  APPROACH_PICK   the short walk forward onto the stance, then standing still SETTLE_S. The stance is
                  inside the desk's inflated costmap, out of the path planner's reach: a slow pose
                  controller walks it, and meanwhile navigation monitors only the robot's own state (at_desk)
  PICK            BottleGrasp.pick
  BACK_OFF        straight back BACK_OFF_M, out of the desk's costmap (the arm in the high "desk" pose)
  LOWER_ARM       standing, the arm glides to the relaxed "walk" pose (BottleGrasp.set_carry_pose); skipped
                  when the place stance is right here (put back where it was picked up)
  GO_PLACE        navigation to behind the place stance at CARRY_SPEED_M_S, turning at CARRY_YAW_RATE_RAD_S
                  (the arm held by the carry gesture); the place spot is the destination's in
                  configs/manipulation.json place_spots, or the object's own place (RETURN_HOME)
  RAISE_ARM       standing, the arm back to the "desk" pose: the bottle clears the desk top stepping up
  APPROACH_PLACE  onto the place stance
  PLACE           BottleGrasp.place
  LEAVE           straight back BACK_OFF_M, done
Delivering to a person instead (start(deliver=...): any semantic location or map point, nothing put down):
  ... BACK_OFF, LOWER_ARM, then
  GO_DELIVER      navigation to the location (or point) at the carrying speed and turn rate
  OFFER           standing, the arm holds the object out (BottleGrasp "offer" pose); done, still holding it:
                  BottleGrasp.hand_over() gives it, a new fetch / delivery carries it on
Started with the object already in the hand, the arm first goes back to the "walk" pose (LOWER_ARM).
"""
import math

import numpy as np

from controllers.bottle_grasp import REACH_FWD_M, REACH_RIGHT_M
from controllers.manipulation_objects import DELIVER_HERE, RETURN_HOME, display_name, load_config

STANCE_FWD_M = sum(REACH_FWD_M) / 2.0        # the object this far ahead of the pelvis at the stance ...
STANCE_RIGHT_M = sum(REACH_RIGHT_M) / 2.0    # ... and this far to its right
PRE_STANCE_M = 0.40                          # placing, navigation brings the robot here: straight behind the stance,
                                             # facing the desk, so the approach is a short walk forward. SONIC
                                             # takes slow sideways steps badly: from 20 cm to the side it
                                             # stalled 8 cm off, stepping in place until the bottle fell
TOL = (0.03, 0.05, math.radians(3.0))        # walk until this close (along / across the heading, yaw) ...
ACCEPT = (0.05, 0.07, math.radians(6.0))     # ... and, standing still, accept this: inside the reach window
REACH_MARGIN_M = 0.03                        # coarse-stance controllers (RL): the target this far inside the reach window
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
LOOK_M = 0.60                                # the robot looks for the object from this far behind the stance
                                             # (it ~1.0 m ahead): YOLO's bottle confidence 0.63-0.86 there, RL and
                                             # SONIC, anh Phong's / anh Vũ's desk. From the pre-stance (0.8 m) the
                                             # image's lower edge cuts the bottle's base: 0.4-0.7, once not seen
LOOK_MOVE_S = 15.0                           # onto the look pose by then, else it looks from where it stands
LOOK_FRAMES = 3                              # camera frames for the object's position (median) ...
LOOK_EVERY_S = 0.2                           # ... this far apart, after standing still SETTLE_S
LOOK_TIMEOUT_S = 5.0                         # not seen by then: the task fails
RENAV_M = 0.15                               # look pose for where it was seen further than this: navigate there
QUIET_SPEED_M_S = 0.04
APPROACH_RETRIES = 3                         # not accepted: back to the pre-stance and in again (SONIC stopped
                                             # 5-7 cm off three times running, once in 8 fetches)
APPROACH_TIMEOUT_S = 45.0
BACK_OFF_M = 0.35
CARRY_SPEED_M_S = 0.35                       # navigation speed while carrying (MuJoCo trials at 0.35 m/s)
CARRY_YAW_RATE_RAD_S = 0.5                   # free-trip turn rate while carrying (navigation.json: 0.9): SONIC
                                             # overshot a 90 deg turn by 30 deg both ways at 0.9 and walked on
                                             # skewed into anh Phong's desk, stuck within 5 cm of it
NAV_START_S = 10.0                           # a trip that has not started by then failed
TRIP_TIMEOUT_S = 600.0                       # backstop only (navigation reports a stop / fault itself): at the default
                                             # 0.22 m/s anh Phong's desk -> Phòng họp 1 (36 m) took 186 s
HAND_TIMEOUT_S = 90.0
ARM_TIMEOUT_S = 8.0                          # LOWER_ARM / RAISE_ARM: the arm there by then
HERE_LABEL = "Cho nhan lenh"                 # navigation label of a delivery back where the order was given
SAME_STANCE_M = 0.5                          # place pre-stance this close after backing off: no trip, no LOWER_ARM
NAV_IDLE = ("IDLE", "STOPPED", "ARRIVED", "FAULT")
AT_DESK = ("APPROACH_PICK", "PICK", "BACK_OFF", "LOWER_ARM", "RAISE_ARM", "APPROACH_PLACE", "PLACE", "LEAVE")
CARRYING = ("BACK_OFF", "LOWER_ARM", "GO_PLACE", "RAISE_ARM", "APPROACH_PLACE", "GO_DELIVER", "OFFER")
NAV_PHASES = ("GO_PICK", "GO_PLACE", "GO_DELIVER")
PHASE_LABELS = {"GO_PICK": "Đi tới chỗ chai", "LOOK": "Tìm chai bằng camera", "APPROACH_PICK": "Vào chỗ đứng trước bàn", "PICK": "Cầm chai",
                "BACK_OFF": "Lùi ra khỏi bàn", "LOWER_ARM": "Hạ tay về tư thế cầm khi đi",
                "GO_PLACE": "Mang chai đi", "RAISE_ARM": "Nâng tay lên để đặt",
                "APPROACH_PLACE": "Vào chỗ đứng trước bàn đích", "PLACE": "Đặt chai", "LEAVE": "Lùi ra",
                "GO_DELIVER": "Mang chai tới chỗ người nhận", "OFFER": "Đưa tay ra cho người nhận"}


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
        self.spot = None
        self.deliver = None           # delivering (start(deliver=...)): ("point", x, y) or ("location", id, placement)
        self.deliver_yaw = None       # ... the heading to arrive with at a point (back where the order came)
        self.reply = None             # what the robot says on accepting the task (agent/runtime_session.py)
        self.seen = None              # the object's base as the head camera saw it (LOOK), picked up there
        self.t = 0.0
        self._speed = None
        self._yaw_rate = None
        self._v = np.zeros(2)         # low-passed walking velocity (world), see VEL_TAU_S

    @property
    def active(self):
        return self.phase is not None

    @property
    def _trip(self):
        """The trip phase: GO_DELIVER (hold it out to a person) or GO_PLACE (put it down on a desk)."""
        return "GO_PLACE" if self.deliver is None else "GO_DELIVER"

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

    def start(self, object_id, destination=None, position=None, source=None, deliver=None):
        """Bring object_id to the destination (semantic location_id, or RETURN_HOME: back to its own place) and
        put it down there. position: world (x, y, z) of the object's base there; default the destination's
        place spot. source: the desk the operator expects it on (refused if it is not there).
        RETURN_HOME: where the control panel last put the object, else where configs/manipulation.json has it
        (MujocoRuntime.object_home); already there, it is picked up and put back.
        deliver: instead of a desk, carry it to a person and keep holding it out there:
        {"location_id": any semantic location, "placement": optional; a room: outside its door unless "inside"},
        {"location_id": DELIVER_HERE}: back here, facing this way (where the order was given), or {"point": (x, y)}.
        Returns None or the refusal; on acceptance self.reply says what the robot will do."""
        reason = self.can_start()
        if reason:
            return reason
        rt = self.runtime
        obj = next((o for o in getattr(rt, "scene_objects", []) if o["id"] == object_id), None)
        if obj is None:
            return f"Không có đồ vật '{object_id}' (cầm nắm đang tắt trong configs/manipulation.json?)."
        name = display_name(obj)
        if rt.object_handed_over(obj):
            return (f"{name} đã đưa cho người nhận: đặt lại chai lên bàn ở bảng điều khiển "
                    f"(Chai nước → Đặt chai) rồi mới lấy tiếp.")
        spot = goal = yaw = None
        if deliver is not None:
            try:
                destination, dest_name, goal, yaw = self._deliver_target(deliver)
            except ValueError as exc:
                return str(exc)
        else:
            if destination == RETURN_HOME:
                destination, position = rt.object_home(obj)
            spot = np.asarray(position, dtype=float) if position is not None else place_spots().get(destination)
            if spot is None:
                return (f"Chưa có chỗ đặt đồ ở {destination} (configs/manipulation.json place_spots): muốn mang tới "
                        f"đó cho người nhận thì dùng lệnh mang tới (deliver), robot cầm chai chờ ở đó.")
            dest_name = self._location(destination)[2]
        holding = rt.grasp.holding
        if holding is not None and holding["id"] != object_id:
            return f"Tay đang cầm {display_name(holding)}."
        back_here = destination == HERE_LABEL
        if holding is not None and back_here:
            return f"Robot đang cầm {name} ở ngay đây rồi: bảo đưa chai để người nhận cầm."
        if holding is None:
            here = rt.object_location(obj)
            if here is None:
                return f"{name} không đứng trên bàn nào (bị rơi?): đặt lại chai ở bảng điều khiển (Chai nước)."
            if source is not None and source != here:
                return f"{name} đang ở {self._location(here)[2]}, không ở {self._location(source)[2]}."
            if deliver is None and position is None and here == destination:
                return (f"{name} đã ở {dest_name} rồi "
                        f"(muốn robot cầm lên rồi đặt lại chỗ cũ thì chọn đích 'về chỗ cũ').")
        if holding is not None:               # already in the hand: straight there
            self.reply = f"OK, tôi sẽ di chuyển đến {dest_name}."
        else:
            to = "lại đây" if back_here else f"tới {dest_name}"
            self.reply = f"Tôi sẽ đến {self._location(here)[2]} lấy {name} rồi mang {to}."
        self.obj, self.spot, self.deliver, self.deliver_yaw = obj, spot, goal, yaw
        self.seen, self._renav = None, 0
        self.dest, self.dest_name = destination, dest_name
        self.result = None
        self._stop_gen = getattr(rt.keys, "stop_generation", 0)
        if holding is None:
            self._enter("GO_PICK")
        else:                                  # carried on from where it is: the arm to the walk pose first
            self._enter(self._trip if rt.grasp.carry_pose_name == "walk" else "LOWER_ARM")
        return None

    def _deliver_target(self, deliver):
        """(dest, dest_name, goal, arrival heading or None) of a delivery target, goal ("point", x, y) or
        ("location", id, placement); raises ValueError (the refusal)."""
        if deliver.get("location_id") == DELIVER_HERE:
            x, y, yaw = self._pose()
            return HERE_LABEL, "chỗ nhận lệnh", ("point", x, y), yaw
        if "point" in deliver:
            x, y = (float(v) for v in deliver["point"])
            if not (math.isfinite(x) and math.isfinite(y)):
                raise ValueError("Toạ độ không hợp lệ.")
            if not getattr(self.runtime.patrol, "free_planning", False):
                raise ValueError("Mang tới một toạ độ cần bản đồ quét (free planning).")
            return f"Diem ({x:.1f}, {y:.1f})", f"điểm ({x:.1f}, {y:.1f})", ("point", x, y), None
        loc = deliver.get("location_id")
        goal, _, display = self._location(loc)
        if goal is None:
            raise ValueError(f"Không có địa điểm '{loc}'.")
        placement = deliver.get("placement")
        zone_map = getattr(self.runtime.patrol, "zone_map", None)
        zone = getattr(zone_map, "zones", {}).get(loc) if zone_map is not None else None
        if placement is None and isinstance(zone, dict) and zone.get("kind") == "room":
            placement = "outside_door"        # a room: the person comes out to the door (inside only when asked)
        return loc, display, ("location", loc, placement), None

    def cancel(self, reason):
        """Stop where the robot is (a bottle in the hand stays held)."""
        if not self.active:
            return
        rt = self.runtime
        if self.phase in NAV_PHASES and rt.patrol.scheduler.state not in NAV_IDLE:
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

    @property
    def phase_label(self):
        """The running step for the operator (Vietnamese), or None."""
        return PHASE_LABELS.get(self.phase) if self.phase else None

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

    def _quiet(self, t):
        """Stood still t s: long enough for navigation to take over (quiet after half SETTLE_S, at most 3 x)."""
        v = self.runtime.last_state["base_linear_velocity_world_m_s"]
        return t >= 3.0 * SETTLE_S or (t >= 0.5 * SETTLE_S and math.hypot(v[0], v[1]) < QUIET_SPEED_M_S)

    def _settled(self, dt):
        """Standing still long enough (as after backing off) for navigation to take over."""
        self._quiet_t += dt
        return self._quiet(self._quiet_t)

    def _pose(self):
        from navigation.local_planner import pose
        return pose(self.runtime.last_state)

    def _enter(self, phase):
        self.phase, self.t, self._quiet_t = phase, 0.0, 0.0
        self._v = np.zeros(2)
        rt, grasp = self.runtime, self.runtime.grasp
        name = display_name(self.obj)
        if phase in ("GO_PICK", "GO_PLACE"):
            if phase == "GO_PICK":                                # where it is believed / was seen
                if self.seen is None:
                    self._pick_loc, self._expect = rt.object_belief(self.obj)
                    self.stance = self._stance(self._expect, self._pick_loc)
                loc = self._pick_loc
            else:
                loc, self.stance = self.dest, self._stance(self.spot, self.dest)
                self._carry_limits()
            self._nav_loc, self._nav_seen = loc, False
            try:
                if getattr(rt.patrol, "free_planning", False):
                    back = LOOK_M if phase == "GO_PICK" else PRE_STANCE_M
                    rt.patrol.navigate_to_point(*self._behind(self.stance, back), label=loc)
                else:
                    rt.patrol.navigate_to_location(loc)
            except ValueError as exc:
                self._finish(False, f"Không đi tới {loc} được: {exc}")
                return
            rt.status_message = (f"Đang tới chỗ lấy {name}..." if phase == "GO_PICK"
                                 else f"Đang mang {name} tới {self.dest_name}...")
        elif phase == "GO_DELIVER":
            self._carry_limits()
            self._nav_loc, self._nav_seen = self.dest, False
            kind, a, b = self.deliver
            try:
                if kind == "point":
                    heading = {} if self.deliver_yaw is None else {"yaw": self.deliver_yaw}
                    rt.patrol.navigate_to_point(a, b, label=self.dest, **heading)
                else:
                    rt.patrol.navigate_to_location(a, placement=b)
            except ValueError as exc:
                self._finish(False, f"Không đi tới {self.dest_name} được: {exc}")
                return
            rt.status_message = f"Đang mang {name} tới {self.dest_name} cho người nhận..."
        elif phase == "LOOK":
            self._looks, self._sub, self._sub_t = [], "MOVE", 0.0
            rt.status_message = f"Đang tìm {name} bằng camera..."
        elif phase == "OFFER":
            self._restore_speed()
            reason = grasp.set_carry_pose("offer")
            rt.status_message = reason or f"Đang đưa {name} ra cho người nhận..."
        elif phase in ("APPROACH_PICK", "APPROACH_PLACE"):
            if phase == "APPROACH_PLACE":
                self._restore_speed()
            self.goal = self.stance
            self._sub, self._sub_t, self._tries = "MOVE", 0.0, 0
            self._best, self._best_t = float("inf"), 0.0
            rt.status_message = "Đang vào chỗ đứng trước bàn..."
        elif phase == "PICK":
            reason = grasp.pick(self.obj, position=self.seen)
            if reason:
                self._finish(False, reason)
        elif phase == "PLACE":
            reason = grasp.place(self.spot)
            if reason:
                self._finish(False, reason)
        elif phase in ("BACK_OFF", "LEAVE"):
            self.goal = self._behind(self._pose(), BACK_OFF_M)
            self._sub, self._sub_t = "MOVE", 0.0
        elif phase in ("LOWER_ARM", "RAISE_ARM"):
            reason = grasp.set_carry_pose("walk" if phase == "LOWER_ARM" else "desk")
            if reason and phase == "RAISE_ARM":
                self._finish(False, reason)
            elif reason:                                          # carried in the desk pose instead
                rt.status_message = reason
            else:
                rt.status_message = ("Đang hạ tay về tư thế cầm khi đi..." if phase == "LOWER_ARM"
                                     else "Đang nâng tay lên để đặt chai...")

    def _after_back_off(self):
        """Backed off the pick desk: lower the arm for the trip, unless the place stance is right here."""
        if self.deliver is not None:
            self._enter("LOWER_ARM")
            return
        pre = self._behind(self._stance(self.spot, self.dest), PRE_STANCE_M)
        x, y, _ = self._pose()
        self._enter("GO_PLACE" if math.hypot(pre[0] - x, pre[1] - y) < SAME_STANCE_M else "LOWER_ARM")

    def _carry_limits(self):
        """Navigation speed and turn rate down to the carrying limits (restored by _restore_speed)."""
        patrol = self.runtime.patrol
        if self._speed is None:
            self._speed = patrol.config["local"]["max_speed_m_s"]
            patrol.config["local"]["max_speed_m_s"] = min(self._speed, CARRY_SPEED_M_S)
        turning = patrol.config.get("turning")
        if self._yaw_rate is None and isinstance(turning, dict) and "yaw_rate_rad_s" in turning:
            self._yaw_rate = turning["yaw_rate_rad_s"]
            turning["yaw_rate_rad_s"] = min(self._yaw_rate, CARRY_YAW_RATE_RAD_S)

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
        carry = getattr(self.runtime.grasp, "carry_stop_lead_s", 0.0)  # RL holding the bottle coasts on
        lead += float(carry) if isinstance(carry, (int, float)) else 0.0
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
        low = APPROACH_SPEED_M_S[0]
        if ex < 0.0:                                              # backing off: RL takes no step below its own minimum
            own = getattr(self.runtime.policy, "min_back_speed_m_s", 0.0)
            low = max(low, float(own)) if isinstance(own, (int, float)) else low
        speed = min(max(APPROACH_SPEED_M_S[1], low), max(low, APPROACH_GAIN * dist))
        return [speed * ex / dist, speed * ey / dist, wz], False

    def _look(self, dt):
        """LOOK, one control step: onto the look pose, standing still, a camera frame every LOOK_EVERY_S; then
        on to the stance."""
        rt, name = self.runtime, display_name(self.obj)
        if self._sub == "MOVE":
            v = rt.last_state["base_linear_velocity_world_m_s"]
            self._v += (np.asarray(v[:2], float) - self._v) * min(1.0, dt / VEL_TAU_S)
            cmd, there = self._drive(self._behind(self.stance, LOOK_M), LOOSE)
            if not there and self.t < LOOK_MOVE_S:
                return cmd
            self._sub, self._sub_t, self._look_next = "SEE", 0.0, SETTLE_S
        self._sub_t += dt
        if self._sub_t >= self._look_next:
            self._look_next += LOOK_EVERY_S
            est = rt.locate_object(self.obj, expect=self._expect[:2])
            if est is not None:
                self._looks.append(est)
        if len(self._looks) >= LOOK_FRAMES:
            from perception.object_locator import combine
            self.seen = np.asarray(combine(self._looks)["base"], dtype=float)
            rt.remember_object(self.obj, self.seen)
            self._expect = self.seen
            self.stance = self._stance(self.seen, self._pick_loc)
            x, y, _ = self._pose()
            look = self._behind(self.stance, LOOK_M)
            if math.hypot(look[0] - x, look[1] - y) > RENAV_M and self._renav < 1:
                self._renav += 1
                self._enter("GO_PICK")
            else:
                self._enter("APPROACH_PICK")
        elif self._sub_t > LOOK_TIMEOUT_S:
            self._finish(False, f"Camera không thấy {name} ở {self._location(self._pick_loc)[2]}.")
        return [0.0, 0.0, 0.0]

    def _target_base(self):
        """What the hand works on from the stance: the object (picking) or the spot (placing)."""
        return self.seen if self.phase == "APPROACH_PICK" else self.spot

    def _in_reach(self, margin=REACH_MARGIN_M):
        """The target inside the right hand's reach window (shrunk by margin) and the heading within ACCEPT."""
        base = self._target_base()
        fwd, left, eyaw = self._errors((base[0], base[1], self.stance[2]))
        right = -left
        return (REACH_FWD_M[0] + margin <= fwd <= REACH_FWD_M[1] - margin
                and REACH_RIGHT_M[0] + margin <= right <= REACH_RIGHT_M[1] - margin and abs(eyaw) <= ACCEPT[2])

    def _approach(self, dt):
        """Walk onto self.stance and stand still there: (body command, done)."""
        if self._sub == "RETRY":                                  # back to the pre-stance, then in again
            cmd, there = self._drive(self._behind(self.stance, PRE_STANCE_M), LOOSE)
            if there:
                self._sub, self._best, self._best_t = "MOVE", float("inf"), 0.0
            return cmd, False
        coarse = getattr(self.runtime.policy, "coarse_stance", False) is True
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
        # Inside ACCEPT and yet the target outside the reach window (SONIC, ACCEPT's corner: the place spot 0.24 m
        # to the right, refused by place()): in again instead.
        near = abs(ex) <= ACCEPT[0] and abs(ey) <= ACCEPT[1] and abs(eyaw) <= ACCEPT[2] and self._in_reach(0.0)
        if near or (coarse and self._in_reach()):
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
        if phase in CARRYING and grasp.holding is None and not grasp.active:
            self.cancel(grasp.result[1] if grasp.result else "chai không còn trong tay")
            return None
        if phase in ("LOWER_ARM", "RAISE_ARM", "OFFER"):          # standing while the arm moves
            if grasp.arm_moving:
                if self.t > ARM_TIMEOUT_S:
                    self._finish(False, f"Quá thời gian {PHASE_LABELS[phase].lower()}.")
            elif phase == "OFFER":
                self._finish(True, f"Đã mang {display_name(self.obj)} tới {self.dest_name}, đang cầm chờ người nhận.")
            elif phase == "RAISE_ARM":
                self._enter("APPROACH_PLACE")
            elif self._settled(dt):                               # LOWER_ARM: the body still sways, navigation
                self._enter(self._trip)                           # refuses a start before it stands still
            return [0.0, 0.0, 0.0]
        if phase == "LOOK":
            return self._look(dt)
        if phase in NAV_PHASES:
            nav = rt.patrol
            state = nav.scheduler.state
            if state not in NAV_IDLE:
                self._nav_seen = True
            if state == "ARRIVED" and nav.destination == self._nav_loc and (self._nav_seen or self.t > 1.0):
                self._enter({"GO_PICK": "LOOK", "GO_PLACE": "RAISE_ARM", "GO_DELIVER": "OFFER"}[phase])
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
                    self._sub_t = self._sub_t if self._sub == "SETTLE" else 0.0
                    self._sub = "SETTLE"
                    self._sub_t += dt
                    cmd = [0.0, 0.0, 0.0]
                    done = self._quiet(self._sub_t)
            if done and self.active:
                nxt = {"APPROACH_PICK": "PICK", "APPROACH_PLACE": "PLACE"}.get(phase)
                if phase == "BACK_OFF":
                    self._after_back_off()
                elif nxt is None:
                    self._finish(True, f"Đã mang {display_name(self.obj)} tới {self.dest_name}.")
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
                rt.remember_object(self.obj, self.spot)
                self._enter("LEAVE")
            else:
                self._finish(False, grasp.result[1] if grasp.result else "Gắp/đặt không xong.")
            return [0.0, 0.0, 0.0]
        return None
