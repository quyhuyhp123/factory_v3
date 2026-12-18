"""Arrival greeting behavior for Unitree G1 at a meeting-room door:
1. Step sideways to 50 cm beyond the RIGHT edge of the door (as seen when facing
   into the room). The spot is computed from the doorway the SemanticZoneMap
   detected, checked against walls / people / other doors, and reached with
   closed-loop position control (no blind timed walking). If the right side is
   not usable (wall, another room's door, a person), the LEFT edge is used and
   everything below is mirrored. With no usable spot the robot bows in place.
2. Turn ~90 deg to stand sideways along the door frame, facing across the doorway.
3. Bow politely and extend the arm on the room side toward the interior.
4. Push the invitation message directly to Chat UI.
"""
import math

from navigation.local_planner import pose, wrap

# Coordinate-shifted RL waist equilibrium: instead of overriding waist_pitch_joint with a separate
# 50 Hz P-loop (which excites a 5 Hz torso resonance against the soft 28.5 N*m/rad waist actuator),
# we shift the policy's waist_pitch observation by -BOW_OBS_SHIFT_RAD*weight while keeping its velocity
# unmasked. The RL policy itself then actively holds and damps the ~14 deg polite bow with <3 cm drift.
BOW_OBS_SHIFT_RAD = 0.22
BOW_FF_SCALE = 0.40
# Controllers that track the gesture in their reference motion (SONIC) bow from the hips (~14 deg torso).
REFERENCE_BOW_PITCH_RAD = 0.28
# The ~14 deg bow (+ inviting arm) is near the RL policy's balance limit: from some arrival states (e.g. right
# after the 90 deg turn at Phong_Hop_2) a zero command let it tip into walking ~0.7 m and turning ~25 deg.
# A closed-loop hold to the pose where the bow started keeps it in place (~3 cm) without shrinking the bow.
BOW_HOLD_GAIN = 1.0           # (m/s)/m and (rad/s)/rad toward the bow-start pose
BOW_HOLD_MAX_V = 0.3          # m/s
BOW_HOLD_MAX_WZ = 0.4         # rad/s
BOW_HOLD_YAW_GAIN = 1.5


def hold_pose_command(x, y, yaw, anchor):
    """Body velocity command back onto anchor (x, y, yaw) from the pose x, y, yaw (BOW_HOLD_* gains and limits)."""
    ax, ay, ayaw = anchor
    dx, dy = ax - x, ay - y
    ex = math.cos(yaw) * dx + math.sin(yaw) * dy          # error in the body frame
    ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
    lim = BOW_HOLD_MAX_V
    return [max(-lim, min(lim, BOW_HOLD_GAIN * ex)), max(-lim, min(lim, BOW_HOLD_GAIN * ey)),
            max(-BOW_HOLD_MAX_WZ, min(BOW_HOLD_MAX_WZ, BOW_HOLD_YAW_GAIN * wrap(ayaw - yaw)))]

# Smooth upper-body targets (radians) applied during BOW_AND_INVITE, for the robot standing at the
# RIGHT door edge (room interior on its right): the right arm invites, the left arm counterbalances.
GREETING_UPPER_TARGETS = {
    "waist_yaw_joint": -0.08,            # slight torso turn toward doorway
    "right_shoulder_pitch_joint": -0.32, # lift right arm forward
    "right_shoulder_roll_joint": -0.78,  # open right arm outward toward the room doorway (compensates the
                                         # gravity of the ~0.9 kg Inspire hand: reaches ~-0.54 rad)
    "right_shoulder_yaw_joint": -0.35,   # turn forearm open toward doorway
    "right_elbow_joint": 0.42,           # graceful extended forearm
    "right_wrist_roll_joint": 0.50,      # open palm upward ("mời vào")
    "left_shoulder_pitch_joint": 0.80,   # tuck left arm back to counterbalance CoM torque (with the Inspire
                                         # hands, 0.55 let bow + invite tip RL into walking ~0.7 m forward)
    "left_shoulder_roll_joint": 0.16,
    "left_elbow_joint": 0.92,
}


# The original rubber hands are ~0.7 kg lighter each: the arm needs less counterbalance and less
# extra roll (values tuned for that model).
RUBBER_HAND_TARGETS = {**GREETING_UPPER_TARGETS, "right_shoulder_roll_joint": -0.68,
                       "left_shoulder_pitch_joint": 0.55}


# Pointing the way ("chỉ đường"), right arm: the arm opens out to the side and a little forward, nearly
# straight, about 35 deg below horizontal, pointing ~48 deg to the right of the body's facing
# (POINT_ARM_OFFSET_RAD). The robot turns its body so that this arm direction is the walking direction.
# An arm raised straight forward, or higher, moves the centre of mass so far that the RL policy steps
# forward 0.2-0.5 m; this pose holds within ~5 cm (measured in MuJoCo, Inspire hands).
POINT_UPPER_TARGETS = {
    "right_shoulder_pitch_joint": -0.35,
    "right_shoulder_roll_joint": -1.25,   # out to the side (gravity of the hand sags it to ~-0.93)
    "right_shoulder_yaw_joint": 0.0,
    "right_elbow_joint": 0.10,            # nearly straight
    "right_wrist_roll_joint": 0.0,
    "left_shoulder_pitch_joint": 0.30,    # left arm slightly back and out: counterbalance
    "left_shoulder_roll_joint": 0.35,
    "left_elbow_joint": 0.92,
}
POINT_ARM_OFFSET_RAD = math.radians(48.0)   # arm direction = body heading - offset (right arm)
# Inspire hand while pointing: index finger straight, the other fingers and the thumb curled.
POINT_FINGERS = {"thumb_1": 0.90, "thumb_2": 0.45, "index_1": 0.0, "middle_1": 1.35,
                 "ring_1": 1.35, "little_1": 1.35}


def greeting_targets(hands="inspire"):
    """Inviting-arm targets (robot at the RIGHT door edge) for the hands the robot wears."""
    return RUBBER_HAND_TARGETS if hands == "rubber" else GREETING_UPPER_TARGETS


def mirrored_targets(targets):
    """Same gesture for the LEFT door edge: swap arms, negate roll/yaw joints."""
    out = {}
    for name, value in targets.items():
        if name.startswith("right_"): name = "left_" + name[6:]
        elif name.startswith("left_"): name = "right_" + name[5:]
        out[name] = -value if ("roll" in name or "yaw" in name) else value
    return out


ROOM_LABELS = {
    "Phong_Hop_1": "Phòng họp 1",
    "Phong_Hop_2": "Phòng họp 2",
    "Phong_Hop_3": "Phòng họp 3",
    "Phong_Hop_4": "Phòng họp 4",
    "Phong_Hop_5": "Phòng họp 5",
    "room_1": "Phòng họp 1",
    "room_2": "Phòng họp 2",
    "room_3": "Phòng họp 3",
    "room_4": "Phòng họp 4",
    "room_5": "Phòng họp 5",
}
ROOM_ZONES = {f"room_{i}": f"Phong_Hop_{i}" for i in range(1, 6)}


def _smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return 0.5 * (1.0 - math.cos(math.pi * t))


class ArrivalGreeting:
    """State machine: STEP_SIDE -> TURN_SIDEWAYS -> SETTLE -> BOW_AND_INVITE -> IDLE.
    Pointing the way (point_toward): TURN_SIDEWAYS -> SETTLE -> POINT -> TURN_BACK -> IDLE."""
    SIDE_GAPS_M = (0.5, 0.4, 0.3, 0.2)   # beyond the door edge; 0.5 m preferred, less only if 0.5 is blocked
    BACK_M = 0.10                         # small step back from the door line
    STEP_SPEED = 0.42                     # m/s sideways (policy lateral limit 0.5)
    TURN_RATE = 0.7                       # rad/s
    STEP_TIMEOUT_S = 7.0
    TURN_TIMEOUT_S = 6.0
    BLOCKED_GIVE_UP_S = 4.0
    SETTLE_S = 0.6
    # RL only: after the turn the policy can keep creeping on a zero command (up to ~6 deg/s of yaw at
    # Phong_Hop_4); a bow started then slides 0.2-0.5 m toward the inviting arm. So SETTLE also waits
    # until the body has been quiet for QUIET_HOLD_S, at most SETTLE_MAX_S. MuJoCo, 55 trips (5 meeting
    # rooms x speeds 0.55-0.65 m/s): bow drift >= 8 cm in 7 trips with the fixed 0.6 s, 1 with this.
    SETTLE_MAX_S = 4.0
    QUIET_SPEED_M_S = 0.03
    QUIET_YAW_RATE = 0.02                 # rad/s (|wz| < 0.1 still let 3/55 slide)
    QUIET_HOLD_S = 0.4
    BLEND_IN_S = 0.9
    HOLD_S = 2.2
    BLEND_OUT_S = 1.0
    POINT_HOLD_S = 3.0                    # long enough to look where the arm points
    # Arms allowed to point (the one needing the smaller turn is used). Left only: with the right arm out
    # the RL policy stepped 0.3-0.9 m toward the arm in 5 of 6 MuJoCo runs; with the mirrored left arm it
    # held within ~5 cm in every run (7/7, all directions).
    POINT_SIDES = ("left",)
    TURN_DONE_RAD = 0.06

    def __init__(self, runtime):
        self.runtime = runtime
        self.phase = "IDLE"
        self.elapsed = 0.0
        self.room_name = ""
        self.custom_message = None
        self.message_sent = False
        self._was_arrived = False
        self._last_room_key = None
        self.side = "right"
        self.upper_targets = greeting_targets(getattr(runtime, "hands", "inspire"))
        self.targets = self.upper_targets
        self.spot = None
        self.turn_yaw = None
        self.hold_yaw = None
        self.blocked = 0.0
        self.bow_anchor = None
        self.kind = "bow"          # "bow": bow (+ inviting arm); "point": point the way, no bow
        self.return_yaw = None     # pointing: heading to turn back to afterwards
        self.hold_s = self.HOLD_S
        self._fingers_set = False
        self.quiet_t = 0.0

    @property
    def active(self) -> bool:
        return self.phase != "IDLE"

    @property
    def bowing(self) -> bool:
        return self.kind == "bow"

    def cancel(self):
        self.phase = "IDLE"
        self.elapsed = 0.0
        self.quiet_t = 0.0
        self.message_sent = False
        self.bow_anchor = None
        self._set_fingers(None)
        self.kind, self.return_yaw, self.hold_s = "bow", None, self.HOLD_S
        if hasattr(self.runtime, "articulation"):
            self.runtime.articulation.set_gesture_mask(None)

    def _set_fingers(self, pose):
        """Pointing hand (self.side) of the Inspire hands: pose (joint suffix -> rad), or None to relax
        both hands to the default. No-op without Inspire hands (rubber hands have no finger actuators)."""
        if pose is None and not self._fingers_set:
            return
        model, data = getattr(self.runtime, "model", None), getattr(self.runtime, "data", None)
        if model is None or data is None:
            return
        import mujoco
        from controllers.inspire_hand import HAND_DEFAULT_POSE
        sides = (self.side,) if pose is not None else ("left", "right")
        for side in sides:
            for name, value in (pose or HAND_DEFAULT_POSE).items():
                aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{side}_{name}_joint")
                if aid >= 0:
                    data.ctrl[aid] = value
        self._fingers_set = pose is not None

    # ------------------------------------------------------------ planning
    def _door_for(self, zone_id, xy):
        zm = getattr(self.runtime.patrol, "zone_map", None)
        if zm is None: return None, None
        if zone_id is None:
            loc = zm.locate(xy)
            zone_id = loc.get("near_room")
        doors = zm.doorways.get(zone_id) or [] if zone_id else []
        doors = [d for d in doors if math.dist(xy, d["center"]) <= 2.5]
        if not doors: return zone_id, None
        return zone_id, min(doors, key=lambda d: math.dist(xy, d["center"]))

    def _spot_ok(self, target, start, zone_id):
        nav = self.runtime.patrol; zm = nav.zone_map; m = nav.grid.map
        n = max(1, math.ceil(math.dist(start, target) / .05))
        for i in range(n + 1):
            q = (start[0] + (target[0] - start[0]) * i / n, start[1] + (target[1] - start[1]) * i / n)
            if i and not m.safe(q): return False
        for zid, doors in zm.doorways.items():      # never stand in front of another room's door
            if zid == zone_id: continue
            for d in doors:
                if math.dist(target, d["center"]) < d["width_m"] / 2 + zm.radius + .45: return False
        return True

    def plan_spot(self, zone_id=None):
        """(side, target_xy, turn_yaw) or None to bow where the robot stands."""
        x, y, yaw = pose(self.runtime.last_state)
        zone_id, door = self._door_for(zone_id, (x, y))
        if door is None: return None
        zm = self.runtime.patrol.zone_map
        f = (-door["outward"][0], -door["outward"][1])          # facing into the room
        r = (f[1], -f[0])                                        # robot's right when facing in
        half = door["width_m"] / 2 + zm.radius                   # half the door opening
        cx, cy = door["center"]
        standoff = (x - cx) * -f[0] + (y - cy) * -f[1] + self.BACK_M
        heading_in = math.atan2(f[1], f[0])
        for side, sgn in (("right", 1), ("left", -1)):
            for gap in self.SIDE_GAPS_M:
                lat = sgn * (half + gap)
                t = (cx + r[0] * lat - f[0] * standoff, cy + r[1] * lat - f[1] * standoff)
                if self._spot_ok(t, (x, y), zone_id):
                    # Right edge: turn LEFT to face across the doorway; left edge: turn right.
                    return side, t, wrap(heading_in + sgn * math.pi / 2)
        return None

    # ------------------------------------------------------------- control
    def _hands_busy(self):
        """The hand holds or is handling an object (controllers/bottle_grasp.py): no bow / wave / pointing."""
        if getattr(getattr(self.runtime, "grasp", None), "busy", False) is True:
            self.runtime.status_message = "Tay đang cầm đồ: bỏ qua cúi chào / chỉ đường."
            return True
        return False

    def start(self, room_name: str, zone_id=None):
        if self._hands_busy():
            return
        self._set_fingers(None)
        self.kind, self.return_yaw, self.hold_s = "bow", None, self.HOLD_S
        self.room_name = room_name
        self.custom_message = None
        self.elapsed = 0.0
        self.quiet_t = 0.0
        self.blocked = 0.0
        self.message_sent = False
        plan = self.plan_spot(zone_id)
        x, y, yaw = pose(self.runtime.last_state)
        self.hold_yaw = yaw
        if plan is None:
            # No safe spot beside the door (or not at a door): bow where we stand.
            self.side, self.spot, self.turn_yaw = "right", None, None
            self.phase = "SETTLE"
            self.runtime.status_message = f"Đã tới {room_name}: không có chỗ trống cạnh cửa, chào tại chỗ..."
        else:
            self.side, self.spot, self.turn_yaw = plan
            self.phase = "STEP_SIDE"
            self.runtime.status_message = (f"Đã tới {room_name}: đang bước sang mép cửa "
                                           f"{'phải' if self.side == 'right' else 'trái'}...")
        self.targets = self.upper_targets if self.side == "right" else mirrored_targets(self.upper_targets)

    def bow_greet(self, message: str | None = None, arm: bool = True):
        """Standalone in-place polite bow callable anytime from LLM/UI.

        arm=True: bow and wave the right arm. arm=False: bow only (waist), arms stay with the policy."""
        if self._hands_busy():
            return
        self._set_fingers(None)
        self.kind, self.return_yaw, self.hold_s = "bow", None, self.HOLD_S
        self.room_name = ""
        self.custom_message = message or ("Xin chào các bạn!" if arm else "Xin chào bạn!")
        self.side = "right"; self.targets = self.upper_targets if arm else {}
        self.phase = "BOW_AND_INVITE"
        self.elapsed = 0.0
        self.message_sent = False
        self.bow_anchor = None
        self._emit_chat_greeting()

    def point_toward(self, heading: float, label: str = "", turn_back: bool = True):
        """Point the way in place ("chỉ đường") toward the world `heading` (rad): turn the body so the
        pointing arm lies along `heading` (right arm if that needs the smaller turn, else the left arm),
        open the arm with the index finger out, hold, lower it, then (turn_back) turn back to the
        heading the robot had before, facing the person again. No walking, no bow."""
        if self._hands_busy():
            return
        self._set_fingers(None)
        x, y, yaw = pose(self.runtime.last_state)
        heading = wrap(float(heading))
        turns = {"right": wrap(heading + POINT_ARM_OFFSET_RAD - yaw), "left": wrap(heading - POINT_ARM_OFFSET_RAD - yaw)}
        self.side = min(self.POINT_SIDES, key=lambda s: abs(turns[s]))
        turn_right_arm, turn_left_arm = turns["right"], turns["left"]
        self.kind = "point"
        self.room_name = label
        self.custom_message = None
        self.message_sent = True            # the agent's reply carries the directions
        self.spot = None
        self.targets = dict(POINT_UPPER_TARGETS) if self.side == "right" else mirrored_targets(POINT_UPPER_TARGETS)
        self.turn_yaw = wrap(yaw + (turn_right_arm if self.side == "right" else turn_left_arm))
        self.point_heading = heading
        self.return_yaw = yaw if turn_back else None
        self.hold_s = self.POINT_HOLD_S
        self.hold_yaw = yaw
        self.elapsed = 0.0
        self.quiet_t = 0.0
        self.blocked = 0.0
        self.bow_anchor = None
        turning = abs(wrap(self.turn_yaw - yaw)) >= self.TURN_DONE_RAD
        self.phase = "TURN_SIDEWAYS" if turning else "SETTLE"
        self.runtime.status_message = f"Chỉ đường tới {label}..." if label else "Đang chỉ đường..."

    def observe_navigation(self):
        """Auto-trigger ONLY when robot arrives at the door of a meeting room (Phong_Hop_1..5 / room_1..5)."""
        patrol = self.runtime.patrol
        state = patrol.scheduler.state
        dest = patrol.destination
        route = getattr(patrol, "last_arrival_route", None)
        placement = getattr(patrol, "destination_placement", "outside_door")
        arrived_semantic = (state == "ARRIVED" and dest in ROOM_LABELS and placement != "inside")
        arrived_patrol = (state == "STOPPED" and patrol.reason == "Destination reached" and route in ROOM_LABELS)
        arrived_now = arrived_semantic or arrived_patrol
        room_key = dest if arrived_semantic else (route if arrived_patrol else None)

        if arrived_now and not self._was_arrived and room_key:
            self._last_room_key = room_key
            self.start(ROOM_LABELS[room_key], ROOM_ZONES.get(room_key, room_key))
        elif not arrived_now:
            if self.active and state not in ("IDLE", "STOPPED", "ARRIVED"):
                self.cancel()
            self._last_room_key = None
        self._was_arrived = arrived_now

    def _path_clear(self, here, target):
        m = self.runtime.patrol.grid.map
        d = math.dist(here, target)
        if d < 1e-6: return True
        look = min(d, .6); n = max(1, math.ceil(look / .05))
        ux, uy = (target[0] - here[0]) / d, (target[1] - here[1]) / d
        return all(m.safe((here[0] + ux * look * i / n, here[1] + uy * look * i / n)) for i in range(1, n + 1))

    def step(self, dt: float):
        """Advance state machine; returns (velocity_cmd_or_None, blend_weight)."""
        if not self.active:
            return None, 0.0
        if self.runtime.fault:
            self.cancel()
            return None, 0.0

        self.elapsed += dt
        x, y, yaw = pose(self.runtime.last_state)
        if self.phase == "STEP_SIDE":
            dx, dy = self.spot[0] - x, self.spot[1] - y
            dist = math.hypot(dx, dy)
            # A controller that keeps walking briefly after a stop command (SONIC) stops early.
            v = self.runtime.last_state.get("base_linear_velocity_world_m_s", (0.0, 0.0))
            lead = float(getattr(self.runtime.policy, "stop_lead_s", 0.0) or 0.0) * math.hypot(v[0], v[1])
            if dist < 0.05 + lead or self.elapsed >= self.STEP_TIMEOUT_S or self.blocked >= self.BLOCKED_GIVE_UP_S:
                self.phase = "TURN_SIDEWAYS"; self.elapsed = 0.0
                self.runtime.status_message = f"Đã tới {self.room_name}: đang xoay ngang dọc mép cửa..."
                return [0.0, 0.0, 0.0], 0.0
            if not self._path_clear((x, y), self.spot):
                # Someone / something stepped into the way: wait, give up after a few seconds.
                self.blocked += dt
                return [0.0, 0.0, 0.0], 0.0
            self.blocked = 0.0
            speed = min(self.STEP_SPEED, max(0.15, 1.2 * dist))
            ex = math.cos(yaw) * dx + math.sin(yaw) * dy
            ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
            vx = max(-0.2, min(0.2, ex / dist * speed))
            vy = max(-0.45, min(0.45, ey / dist * speed))
            vyaw = max(-0.4, min(0.4, 1.5 * wrap(self.hold_yaw - yaw)))
            return [vx, vy, vyaw], 0.0

        if self.phase in ("TURN_SIDEWAYS", "TURN_BACK"):
            back = self.phase == "TURN_BACK"
            goal = self.return_yaw if back else self.turn_yaw
            err = wrap(goal - yaw) if goal is not None else 0.0
            # A half turn takes ~5 s at TURN_RATE; pointing may need up to 180 deg each way.
            timeout = self.TURN_TIMEOUT_S if self.kind == "bow" else 10.0
            if abs(err) < self.TURN_DONE_RAD or self.elapsed >= timeout:
                if back:
                    return self._finish(), 0.0
                self.phase = "SETTLE"; self.elapsed = 0.0; self.quiet_t = 0.0
                return [0.0, 0.0, 0.0], 0.0
            rate = max(-self.TURN_RATE, min(self.TURN_RATE, 1.5 * err))
            rate = math.copysign(max(abs(rate), 0.25), err)
            return [0.0, 0.0, rate], 0.0

        if self.phase == "SETTLE":
            if self._settled(dt):
                self.phase = "POINT" if self.kind == "point" else "BOW_AND_INVITE"
                self.elapsed = 0.0
                self.bow_anchor = None
                if self.kind == "point":
                    self._set_fingers(POINT_FINGERS)
                    self.runtime.status_message = (f"Mời bạn đi theo hướng tay tôi chỉ tới {self.room_name}."
                                                   if self.room_name else "Mời bạn đi theo hướng tay tôi chỉ.")
                self._emit_chat_greeting()
            return [0.0, 0.0, 0.0], 0.0

        if self.phase in ("BOW_AND_INVITE", "POINT"):
            total = self.BLEND_IN_S + self.hold_s + self.BLEND_OUT_S
            if self.elapsed < self.BLEND_IN_S:
                weight = _smoothstep(self.elapsed / self.BLEND_IN_S)
            elif self.elapsed < self.BLEND_IN_S + self.hold_s:
                weight = 1.0
            elif self.elapsed < total:
                self._set_fingers(None)                 # relax the hand as the arm comes down
                weight = 1.0 - _smoothstep((self.elapsed - self.BLEND_IN_S - self.hold_s) / self.BLEND_OUT_S)
            else:
                if self.kind == "point" and self.return_yaw is not None:
                    self.phase = "TURN_BACK"; self.elapsed = 0.0
                    self.runtime.status_message = "Đã chỉ đường · đang quay lại."
                    return [0.0, 0.0, 0.0], 0.0
                return self._finish(), 0.0
            return self._bow_hold_command(x, y, yaw), weight

        return None, 0.0

    def _settled(self, dt):
        """SETTLE is over: SETTLE_S has passed and, for the RL policy, the body has been quiet (no drift,
        no yaw creep) for QUIET_HOLD_S, or SETTLE_MAX_S has passed."""
        st = self.runtime.last_state
        v = st.get("base_linear_velocity_world_m_s", (0.0, 0.0, 0.0))
        w = st.get("base_angular_velocity_world_rad_s", (0.0, 0.0, 0.0))
        quiet = math.hypot(v[0], v[1]) < self.QUIET_SPEED_M_S and abs(w[2]) < self.QUIET_YAW_RATE
        self.quiet_t = self.quiet_t + dt if quiet else 0.0
        if self.elapsed < self.SETTLE_S:
            return False
        if not getattr(self.runtime.policy, "uses_gesture_mask", False):
            return True                       # SONIC bows from its own reference: the fixed pause is enough
        return self.quiet_t >= self.QUIET_HOLD_S or self.elapsed >= self.SETTLE_MAX_S

    def _finish(self):
        room, kind = self.room_name, self.kind
        self.cancel()
        if kind == "point":
            self.runtime.status_message = "Đã chỉ đường xong · Sẵn sàng nhận lệnh tiếp."
        else:
            self.runtime.status_message = (f"Đã mời khách vào {room} · Sẵn sàng nhận lệnh tiếp."
                                           if room else "Đã cúi chào xong · Sẵn sàng nhận lệnh tiếp.")
        return [0.0, 0.0, 0.0]

    def _bow_hold_command(self, x, y, yaw):
        """Velocity command that keeps the robot on the pose where the bow started.

        Only for policies bowing via the observation shift (RL); a reference-tracking controller (SONIC)
        bows from its own motion and would start a walking plan on any correction, so it gets zeros."""
        if not getattr(self.runtime.policy, "uses_gesture_mask", False):
            return [0.0, 0.0, 0.0]
        if self.bow_anchor is None:
            self.bow_anchor = (x, y, yaw)
            return [0.0, 0.0, 0.0]
        return hold_pose_command(x, y, yaw, self.bow_anchor)

    def gesture_targets(self):
        """Joint targets of the current gesture for reference-tracking controllers (SONIC)."""
        out = dict(self.targets)
        if self.bowing:
            out["bow_pitch"] = REFERENCE_BOW_PITCH_RAD
        return out

    def update_policy_mask(self, articulation, default_pos, weight: float):
        """Mask overridden arm joints and shift waist_pitch equilibrium so the RL policy actively damps the bow."""
        if weight <= 1e-4:
            articulation.set_gesture_mask(None)
            return
        mask = {}
        name_to_idx = {n: i for i, n in enumerate(articulation.dof_names)}
        for jname in self.targets.keys():
            idx = name_to_idx.get(jname)
            if idx is not None:
                mask[idx] = ("blend", float(default_pos[idx]), float(weight))
        w_idx = name_to_idx.get("waist_pitch_joint")
        if w_idx is not None and self.bowing:
            # Shift waist position reference while leaving waist angular velocity unmasked (vel_weight=0.0)
            mask[w_idx] = ("shift", -BOW_OBS_SHIFT_RAD * float(weight), 0.0)
        articulation.set_gesture_mask(mask)

    def apply_upper_body_targets(self, articulation, data, weight: float):
        """Smoothly apply feedforward bow trim (stabilized by RL policy) and inviting arm gesture."""
        if weight <= 1e-4:
            return
        name_to_idx = {n: i for i, n in enumerate(articulation.dof_names)}
        w_idx = name_to_idx.get("waist_pitch_joint")
        if w_idx is not None and self.bowing:
            aid = articulation.act_ids[w_idx]
            lo, hi = float(articulation._lower[w_idx]), float(articulation._upper[w_idx])
            shifted = float(data.ctrl[aid]) + BOW_FF_SCALE * BOW_OBS_SHIFT_RAD * float(weight)
            data.ctrl[aid] = max(lo, min(hi, shifted))

        for jname, target in self.targets.items():
            idx = name_to_idx.get(jname)
            if idx is None:
                continue
            aid = articulation.act_ids[idx]
            lo, hi = float(articulation._lower[idx]), float(articulation._upper[idx])
            base_target = float(data.ctrl[aid])
            blended = base_target * (1.0 - weight) + float(target) * weight
            data.ctrl[aid] = max(lo, min(hi, blended))

    def _emit_chat_greeting(self):
        if self.message_sent:
            return
        self.message_sent = True
        msg = self.custom_message or f"Đã đến {self.room_name}, mời bạn vào!"
        self.runtime.status_message = msg
        session = getattr(self.runtime, "agent_session", None)
        if session is not None:
            session.watcher.emit_event(
                "ARRIVAL_GREETING",
                session.bridge.snapshot,
                {"room_name": self.room_name, "location_id": self._last_room_key, "side": self.side},
                msg,
                source="ArrivalGreeting",
            )
