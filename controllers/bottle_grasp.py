"""Picking up and putting down the water bottle with the right Inspire hand: the part both controllers share.

BottleGraspBase is the state machine (hand geometry, finger poses, the pick / place legs, carrying, handing
over). The right arm follows the hand targets by inverse kinematics on either controller
(controllers/ik_arm_grasp.py: its joint targets written after the controller's step, with gravity compensation);
the controller keeps the legs, the gait and the balance, and is told about the arm its own way:
  controllers/sonic_bottle_grasp.py  SONIC: the arm's targets also a gesture in SONIC's walking reference
  controllers/rl_bottle_grasp.py     RL: the arm joints hidden from the RL policy
Where the bottle stands comes from the head camera (perception/object_locator.py, via controllers/fetch_task.py).
The robot stands still in front of the desk the whole time.

Hand geometry (Inspire RH56DFTP model, right wrist-yaw frame, measured from the contact boxes of
controllers/inspire_hand.py): the open fingers point along +x from x = 18 cm and curl toward +y (the
palm side); the thumb base sits in front of the upper palm, and at any rotation the thumb stays at
x <= 17.3 cm. So the bottle goes under the finger bases, its axis at AXIS_IN_WRIST: the thumb swings
round behind it without pushing it, then thumb and fingers close from behind and in front.

Pick (every leg waits until the hand has really arrived, bounded by a timeout):
  RAISE  hand high (HIGH_M above the desk) close to the body: the fingertips stay short of the desk edge
  OVER   over the desk at that height, above the side pre-grasp SIDE_M to the right of the bottle
  DOWN   down to grasp height, beside the bottle
  IN     sideways onto the bottle (the open fingers pass in front of it, the thumb behind it)
  OPPOSE thumb rotates behind the bottle, then bends against it; then the fingers close
  LIFT   LIFT_M up while the fingertips tilt up LIFT_PITCH_DEG, checking the grip (thumb + index/middle
         on the bottle, bottle risen). SONIC holds a raised hand only like that: level, the wrist stays
         6-9 cm / 20-29 deg off with the outer loop saturated; tilted, 0.6 cm / 3 deg (MuJoCo grid).
Place: MOVE above the spot, LOWER level to just above the desk, DESCEND slowly until the bottle touches
the desk (the hand is aimed with the bottle's measured place in the hand), PRESS a few mm more so it
stands on its own, OPEN the fingers (the thumb stays round behind the bottle: rotating it back there drags
the bottle over), CLEAR straight up until the thumb is above the bottle, THUMB back, OUT sideways, BACK
near the body, HOME to where the hand hung.
After LIFT the hand STOWs close to the body (CARRY_*) and the robot carries the bottle with the right arm
held where it is: its joint angles (carry_gesture(), plus an integral against the bottle's weight) stay
the arm's targets while the legs walk and balance as usual. place() drives the hand again from where it is.
That carrying pose is the "desk" pose: high, the bottle clear of a desk top while the robot steps up to or
away from a desk. For the trip itself set_carry_pose("walk") lowers the arm, standing still, to a relaxed
pose (WALK_REL: lower and close, elbow bent, forearm forward, hand level so the bottle stands upright,
like a person carrying a glass): the held joint angles glide there in joint space (ARM_MOVE_S), the
joint targets from a small inverse kinematics of the arm. set_carry_pose("desk") brings them back to the
desk pose before the robot steps up to the destination desk; place() refuses the walk pose.
Bringing it to a person instead: set_carry_pose("offer") holds it out in front (OFFER_REL),
and hand_over() lets go: the fingers open (the thumb last, the receiver holding the bottle), the object
leaves the hand (simulation: runtime.on_object_given takes it away) and the arm glides back to where it
hung before the pick, the carry gesture fading out.
Anything wrong (body stepped or drifted, a leg timed out far off, grip lost) aborts the same way back.
"""
import math

import numpy as np

from controllers.inspire_hand import ACTUATED, HAND_DEFAULT_POSE
from controllers.manipulation_objects import body_name, display_name
from controllers.sonic_locomotion import qconj, qmul, qnormalize, quat_from_rotvec, rotmat, slerp

# Where the bottle axis sits in the closed right hand, wrist-yaw frame (m): under the finger bases,
# against the proximal phalanges (their palm side is at y = 2.3 cm, the bottle radius 3.25 cm).
AXIS_IN_WRIST = np.array([0.21, 0.06, 0.0])
GRASP_HEIGHT_M = 0.09        # hand reference above the desk top: little finger 4 cm clear, thumb below the shoulder
HIGH_M = 0.20                # travel height above the desk top
RAISE_FWD_M = 0.16           # hand reference ahead of the pelvis while raising (fingertips ~0.23 m < desk edge)
SIDE_M = 0.08                # pre-grasp this far to the right of the bottle
LIFT_M = 0.16
LIFT_PITCH_DEG = -20.0       # fingertips up while raised (see LIFT above); the bottle tilts with the hand
PLACE_ABOVE_M = 0.03         # placing: LOWER ends with the bottle this far above the desk, then DESCEND ...
PLACE_BELOW_M = 0.03         # ... at most this far below the touch-down height,
PLACE_SPEED_M_S = 0.02       # ... this slowly, stopping when the bottle touches the desk,
PRESS_M = 0.008              # then this much further down: the bottle stands on the desk before letting go
CLEAR_M = 0.18               # after letting go, straight up this far: the opposed thumb (wrist z <= 5 cm)
                             # clears the bottle top (20.5 cm above its base, grasped 10 cm up), and so does
                             # the heel of the palm, ~8 cm below the hand point with the wrist pitched back.
                             # At 14 cm the palm came to rest on the cap when the hand drifted 4 cm over the
                             # bottle, and OUT dragged the bottle off the desk ...
OUT_RISE_M = 0.03            # ... OUT also rises this much, lifting off anything still touching
# Carrying: hand reference relative to the pelvis (ahead, left, up; m), fingertips up and the forearm
# turned in about the vertical (which keeps the bottle upright), close to the body: 0.30 m ahead (as SONIC's
# teleop held it) RL walking forward with the bottle never came to rest after a stop (drifted 0.4-1.4 m, MuJoCo),
# here it stops within 10-17 cm; SONIC's gait shook the bottle out of the fingers that far out (~1-2 cm / 100 s,
# dropped on 4 of 7 long deliveries, with 3x or 5x arm gains or walking at 0.25 m/s alike), here < 2.2 cm. The
# bottle's base still 16 cm above the pelvis, clear of a desk top while the robot steps up to it.
CARRY_REL = np.array([0.18, -0.18, 0.25])
CARRY_PITCH_DEG = -15.0
CARRY_YAW_DEG = 30.0
# Joints held at their measured angles while carrying (the arm that holds the bottle).
CARRY_JOINTS = tuple(f"right_{j}_joint" for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                                                  "wrist_roll", "wrist_pitch", "wrist_yaw"))
# The arm sags under the bottle when its reference is just the measured angles (~7 cm at the hand, MuJoCo):
# an integral term per joint brings it back.
CARRY_KI = 3.0               # 1/s
CARRY_BIAS_MAX = 0.6         # rad: ~0.45-0.55 needed while walking (MuJoCo)
# Walking with the bottle (set_carry_pose("walk")): hand reference relative to the pelvis (ahead, left, up; m),
# wrist level (the bottle upright), the bottle's base below a desk top's clearance, so the desk pose comes back
# before the robot steps up to a desk. RL stops within 3-14 cm after walking with it here (0.38 m ahead: see
# CARRY_REL).
WALK_REL = np.array([0.25, -0.17, 0.08])
# Holding it out to a person (set_carry_pose("offer")), wrist level: 0.45 m ahead RL standing with it walked off
# (5.5 m in 30 s, the bottle dropped); here 2.3 cm, upright.
OFFER_REL = np.array([0.35, -0.12, 0.22])
ARM_MOVE_S = 2.0             # desk <-> walk <-> offer pose, standing still
PLACE_MOVE_S = 3.5           # placing: from the carrying pose to above the spot, the hand 0.25 m further out (in 2 s
                             # RL was pushed > 8 cm: abort)
ARM_SETTLE_S = (0.5, 2.0)    # then wait at least / at most this long for the arm to arrive ...
ARM_ARRIVED_RAD = 0.08       # ... every held joint within this of its goal
IK_TOL = (0.02, math.radians(6.0))   # inverse kinematics accepted within (m, rad), else the arm stays put
CARRY_REL_POSES = {"walk": WALK_REL, "offer": OFFER_REL}
# hand_over(): fingers to RELEASE (thumb still round the bottle) in GIVE_RELEASE_S, the receiver has it then;
# the rest of the fingers open in GIVE_OPEN_S while the arm glides back; the carry gesture fades in GIVE_FADE_S.
GIVE_RELEASE_S = 0.6
GIVE_OPEN_S = 0.5
GIVE_FADE_S = 0.6
# Carried bottle no longer in the hand (no hand link touches it, or it moved this far from where it sat in
# the hand) for DROP_S: it fell. Not the grip test of the pick (thumb tip + index/middle): while the robot
# turns, the thumb contact shifts between its segments for a while with the bottle still held.
DROP_OFFSET_M = 0.08
DROP_S = 0.5
# Placing: a bottle that turned in the grip (it does, up to ~20 deg, while carried) is stood upright by turning
# the wrist against its measured tilt, at most this much; put down tilted it topples once let go (MuJoCo).
UPRIGHT_MAX_DEG = 25.0
PLACED_TILT_DEG = 10.0       # put down: standing (tilt below this) ...
PLACED_ERR_M = 0.05          # ... this close to the spot, else the place is reported failed
# Reach window of the bottle in the body frame at the start (m): ahead, to the right, desk height.
REACH_FWD_M = (0.34, 0.48)
REACH_RIGHT_M = (0.06, 0.24)
REACH_SURFACE_M = (0.68, 0.86)
MAX_DRIFT_M = 0.08           # pelvis drift that aborts (the robot stepped)
# Finger targets (rad). Squeeze: thumb fully opposed and bent, index/middle firm, ring/little light:
# four fingers at full force push the bottle back past the thumb and tilt it (MuJoCo trials).
OPEN = {n: 0.0 for n in ACTUATED}
OPPOSE = dict(OPEN, thumb_1=1.16)
THUMB_PRESS = dict(OPPOSE, thumb_2=0.59)
SQUEEZE = dict(THUMB_PRESS, index_1=1.1, middle_1=1.1, ring_1=0.8, little_1=0.8)
RELEASE = dict(OPEN, thumb_1=OPPOSE["thumb_1"])
# While carried the object's geoms join the robot's own visual group: still drawn, but outside the groups the
# lidar and the head camera see (configs/perception.json visible_groups), so navigation does not take the
# bottle in the hand for an obstacle right in front of the robot.
CARRIED_GROUP = 2
GRIP_FINGERS = {"index_1", "index_2", "middle_1", "middle_2"}
GRIP_THUMB = {"thumb_3", "thumb_4"}
# MuJoCo's soft contacts let a held object creep in the hand under its weight (~0.1 cm/s even with the stiff
# GRASP_SOLREF) and turn in it on every turn in place: over a 6 m trip the bottle slid 6-9 cm and fell in 6 of
# 10 Phong -> Vu trials. The noslip post-solver takes that slip out. It acts on every contact (the feet too),
# so it is on only while an object is in the hand: walking without one stays exactly as validated.
NOSLIP_ITERATIONS = 10


def _smoothstep(s):
    s = min(1.0, max(0.0, s))
    return s * s * (3.0 - 2.0 * s)


def _yaw_quat(yaw):
    return np.array([math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)])


def _pitch_quat(deg):
    a = math.radians(deg) / 2.0
    return np.array([math.cos(a), 0.0, math.sin(a), 0.0])


def _yaw_rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class BottleGraspBase:
    """State machine stepped by the runtime each control step (like ArrivalGreeting). A subclass drives the arm:
    _arm_on / _arm_active / _arm_off / _arm_to_carry, _drive_hand and _arm_ik (controllers/ik_arm_grasp.py)."""

    SIDE = "right"
    carry_stop_lead_s = 0.0           # carrying: extra time the robot keeps moving after a stop (fetch approach)
    CONTROLLER = None                 # policy.active_name this grasp runs on
    WRONG_CONTROLLER = ""             # refusal on any other controller

    def __init__(self, runtime):
        self.runtime = runtime
        self.legs = []
        self.leg = None
        self.t = 0.0
        self.mode = None              # "pick" | "place" | "abort"
        self.obj = None
        self.holding = None           # object config while the bottle is in the hand
        self.result = None            # last finished operation: (ok, message)
        self._geoms = None
        self.last_target = None
        self._groups = {}
        self.carry_targets = None     # right arm joint angles held while carrying
        self.carry_pose_name = None   # "desk" | "walk" | "offer" while carrying
        self._desk_targets = None     # the joint angles of the desk pose (measured when the carry began)
        self._arm_move = None         # (from, to, t): the held joints gliding to the other pose
        self._home_joints = None      # the arm's joint angles before the pick (hanging)
        self._giving = None           # hand_over() in progress: {"t", "obj", "given", ...}
        self._carry_bias = {}
        self._loose_t = 0.0

    # ------------------------------------------------------------------ state
    @property
    def active(self):
        return self.leg is not None

    @property
    def arm_moving(self):
        """The carrying arm is gliding to the other pose (set_carry_pose): stand still."""
        return self._arm_move is not None

    @property
    def giving(self):
        """hand_over() in progress: stand still."""
        return self._giving is not None

    @property
    def busy(self):
        """The hand is taken: picking / placing, holding an object or handing it over (no gestures, no trip off)."""
        return self.active or self.giving or self.holding is not None

    @property
    def carry_weight(self):
        """Blend weight of carry_gesture(): 1, fading to 0 at the end of a hand-over."""
        fade = self._giving.get("fade") if self._giving else None
        return 1.0 if fade is None else 1.0 - _smoothstep(fade / GIVE_FADE_S)

    def stand_command(self, cmd, dt):
        """The body command after a controller's own standing correction (RlBottleGrasp holds its rest pose)."""
        return cmd

    def can_start(self):
        """None if a pick/place may start now, else the reason (Vietnamese, for the operator)."""
        rt = self.runtime
        policy = getattr(rt, "policy", None)
        if getattr(policy, "active_name", None) != self.CONTROLLER:
            return self.WRONG_CONTROLLER
        if getattr(rt, "fault", None):
            return f"Robot đang lỗi: {rt.fault}"
        if getattr(rt, "hands", "inspire") != "inspire":
            return "Cần tay Inspire để cầm nắm (đang dùng tay cao su)."
        if self.active:
            return "Robot đang cầm/đặt đồ."
        if self.giving:
            return "Robot đang đưa đồ cho người nhận."
        greeting = getattr(rt, "greeting", None)
        if greeting is not None and greeting.active:
            return "Robot đang chào khách."
        return None

    # ------------------------------------------------------------------ geometry
    def _wrist(self):
        m, d = self.runtime.model, self.runtime.data
        b = m.body(f"{self.SIDE}_wrist_yaw_link").id
        return d.xpos[b].copy(), d.xmat[b].reshape(3, 3).copy(), np.asarray(d.xquat[b], dtype=float).copy()

    def hand_point(self):
        """World position of the hand reference (where the bottle axis sits when held)."""
        p, R, _ = self._wrist()
        return p + R @ AXIS_IN_WRIST

    def _pelvis(self):
        d = self.runtime.data
        q = np.asarray(d.qpos[3:7], dtype=float)
        yaw = math.atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] ** 2 + q[3] ** 2))
        return d.qpos[0:3].copy(), yaw

    def object_pose(self, obj):
        """Simulation ground truth of an object: (base position, upright tilt in degrees)."""
        m, d = self.runtime.model, self.runtime.data
        b = m.body(body_name(obj)).id
        z = d.xmat[b].reshape(3, 3)[:, 2]
        return d.xpos[b].copy(), math.degrees(math.acos(max(-1.0, min(1.0, float(z[2])))))

    def _contact_geoms(self, obj):
        if self._geoms is None or self._geoms[0] != obj["id"]:
            m = self.runtime.model
            b = m.body(body_name(obj)).id
            boxes = {}
            for g in range(m.ngeom):
                name = m.geom(g).name or ""
                if name.startswith(f"{self.SIDE}_") and "_contact_" in name:
                    boxes[g] = name[len(self.SIDE) + 1:].split("_contact_")[0]
            self._geoms = (obj["id"], boxes, {g for g in range(m.ngeom) if m.geom_bodyid[g] == b})
        return self._geoms[1], self._geoms[2]

    def contacts(self, obj):
        """(hand links touching the object, any hand box touching something else: a desk top)."""
        boxes, obj_geoms = self._contact_geoms(obj)
        d = self.runtime.data
        links, other = set(), False
        for c in d.contact[:d.ncon]:
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in boxes:
                    if b in obj_geoms:
                        links.add(boxes[a])
                    elif b not in boxes:
                        other = True
        return links, other

    def supported(self, obj):
        """The object touches something other than the hand (the desk top it is put on)."""
        boxes, obj_geoms = self._contact_geoms(obj)
        d = self.runtime.data
        for c in d.contact[:d.ncon]:
            if (c.geom1 in obj_geoms) != (c.geom2 in obj_geoms):
                other = c.geom2 if c.geom1 in obj_geoms else c.geom1
                if other not in boxes:
                    return True
        return False

    def _in_hand(self):
        """The carried object still touches the hand, near where it sat in it (see DROP_OFFSET_M)."""
        links, _ = self.contacts(self.holding)
        if not links:
            return False
        base, _ = self.object_pose(self.holding)
        p, R, _ = self._wrist()
        return float(np.linalg.norm(R.T @ (base - p) - self.base_in_wrist)) < DROP_OFFSET_M

    def gripped(self, obj):
        links, _ = self.contacts(obj)
        return bool(links & GRIP_THUMB) and bool(links & GRIP_FINGERS)

    # ------------------------------------------------------------------ commands
    def pick(self, obj, position=None):
        """Start picking up obj (a configs/manipulation.json object). position: its base on the desk
        (world, m); default the simulation's own pose of the object. Returns None or the refusal."""
        reason = self.can_start()
        if reason:
            return reason
        if self.holding is not None:
            return f"Tay đang cầm {display_name(self.holding)}."
        base = np.asarray(position if position is not None else self.object_pose(obj)[0], dtype=float)
        pelvis, yaw = self._pelvis()
        R = _yaw_rot(yaw)
        rel = R.T @ (base - pelvis)
        surface = float(base[2])
        if not (REACH_FWD_M[0] <= rel[0] <= REACH_FWD_M[1] and REACH_RIGHT_M[0] <= -rel[1] <= REACH_RIGHT_M[1]
                and REACH_SURFACE_M[0] <= surface <= REACH_SURFACE_M[1]):
            return (f"Chai ngoài tầm tay phải ({rel[0]:.2f} m phía trước, {-rel[1]:.2f} m bên phải, "
                    f"mặt bàn {surface:.2f} m): đứng trước bàn, chai ở trước vai phải.")
        self._home_joints = self._joint_angles(CARRY_JOINTS)   # where the arm hangs: hand_over() returns it there
        self._begin("pick", obj, yaw, surface)
        axis = np.array([base[0], base[1], surface + GRASP_HEIGHT_M])
        side = axis + SIDE_M * self.right
        self.axis0, self.base0 = axis, base.copy()
        home = self.hand_point()
        self.home_rel = R.T @ (home - pelvis)                # where the hand hung, robot frame
        self.q_home_rel = qmul(qconj(self.q_goal), self.q_home)
        raise_pt = self._near_body(side)
        over = side.copy(); over[2] = surface + HIGH_M
        up = axis + np.array([0.0, 0.0, LIFT_M])
        self.legs = [
            # RAISE is a via point: from the hanging arm SONIC never gets the hand that high that close to
            # the body (5-20 cm short), but it lifts the hand enough for OVER to carry it over the desk edge.
            # No waiting there for the hand to arrive (tol = max_err): a correction toward the unreachable
            # 12 cm (SONIC's teleop, before the IK arm) integrated it into its bias and the hand then overshot
            # OVER by 5 cm and stopped 3-4 cm low at DOWN.
            self._move("RAISE", home, raise_pt, self.q_home, self.q_goal, 2.5, 0.15, approach=True, max_err=0.15),
            self._move("OVER", raise_pt, over, self.q_goal, self.q_goal, 2.0, 0.025, approach=True, max_err=0.10),
            # DOWN is the pre-grasp beside the bottle: with the arm stretched that far SONIC lifts the hand
            # sluggishly, and the little finger may rest on the desk with the hand point 3-4 cm low. IN still
            # has to bring the hand to the bottle within its own limits.
            self._move("DOWN", over, side, self.q_goal, self.q_goal, 1.5, 0.015, approach=True, max_err=0.05),
            self._move("IN", side, axis, self.q_goal, self.q_goal, 1.5, 0.012),
            self._fingers("OPPOSE", OPEN, OPPOSE, 0.6),
            self._fingers("THUMB", OPPOSE, THUMB_PRESS, 0.5),
            self._fingers("CLOSE", THUMB_PRESS, SQUEEZE, 0.8, settle=0.5),
            self._move("LIFT", axis, up, self.q_goal, self.q_lift, 2.0, 0.03, check_grip=True),
            {"name": "HELD", "duration": 0.5, "check_grip": True},
            {"name": "STOW", "build": lambda: [self._to_carry("STOW", up, self.q_lift, 2.0, max_err=0.08, check_grip=True)]},
        ]
        self._start_leg()
        self.runtime.status_message = f"Đang gắp {display_name(obj)}..."
        return None

    def _measure_in_hand(self):
        """Where the bottle base sits in the wrist frame once lifted (it settles a few cm off the nominal
        AXIS_IN_WRIST while the fingers close). Simulation: the body pose; on the robot this is the head
        camera's job. place() aims the hand so that this point lands on the spot."""
        base, _ = self.object_pose(self.obj)
        p, R, _ = self._wrist()
        self.base_in_wrist = R.T @ (base - p)
        m, d = self.runtime.model, self.runtime.data
        self.axis_in_wrist = R.T @ d.xmat[m.body(body_name(self.obj)).id].reshape(3, 3)[:, 2]

    def _upright(self, quat):
        """Wrist orientation near quat that holds the bottle (as measured in the hand) vertical."""
        a = rotmat(quat) @ self.axis_in_wrist
        angle = math.acos(max(-1.0, min(1.0, float(a[2]))))
        axis = np.cross(a, [0.0, 0.0, 1.0])
        n = float(np.linalg.norm(axis))
        if angle < 1e-3 or n < 1e-9:
            return quat
        angle = min(angle, math.radians(UPRIGHT_MAX_DEG))
        return qnormalize(qmul(quat_from_rotvec(axis / n * angle), quat))

    def _hand_for_base(self, base, quat):
        """Hand reference point that puts the held bottle's base at `base` with wrist orientation quat."""
        R = rotmat(quat)
        wrist = np.asarray(base, float) - R @ self.base_in_wrist
        return wrist + R @ AXIS_IN_WRIST

    def place(self, position=None):
        """Put the held object down at position (world base on the desk; default where it was picked
        up). Returns None or the refusal."""
        if self.holding is None:
            return "Tay không cầm gì."
        if self.active:
            return "Robot đang cầm/đặt đồ."
        if self.giving:
            return "Robot đang đưa đồ cho người nhận."
        if self.arm_moving or self.carry_pose_name in ("walk", "offer"):
            return "Tay chưa ở tư thế đặt: đưa tay lên tư thế đặt (set_carry_pose('desk')) trước."
        policy = getattr(self.runtime, "policy", None)
        if getattr(policy, "active_name", None) != self.CONTROLLER:
            return self.WRONG_CONTROLLER
        if getattr(self.runtime, "fault", None):
            return f"Robot đang lỗi: {self.runtime.fault}"
        obj = self.holding
        base = np.asarray(position if position is not None else self.base0, dtype=float)
        pelvis, yaw = self._pelvis()
        rel = _yaw_rot(yaw).T @ (base - pelvis)
        if not (REACH_FWD_M[0] <= rel[0] <= REACH_FWD_M[1] and REACH_RIGHT_M[0] <= -rel[1] <= REACH_RIGHT_M[1]
                and REACH_SURFACE_M[0] <= float(base[2]) <= REACH_SURFACE_M[1]):
            return f"Chỗ đặt ngoài tầm tay phải ({rel[0]:.2f} m phía trước, {-rel[1]:.2f} m bên phải)."
        if not self._arm_active():
            self._arm_on(placing=True)                     # the hand holds where the carrying arm put it
        start = self.hand_point()
        _, _, q_start = self._wrist()
        self._measure_in_hand()                            # the bottle may have shifted in the hand while walking
        self._anchor(yaw, float(base[2]))                  # the robot may have walked since the pick
        self.spot = base.copy()
        above = self._hand_for_base(base, self.q_goal) + np.array([0.0, 0.0, LIFT_M])
        self.mode = "place"
        self.legs = [
            self._move("MOVE", start, above, q_start, self.q_lift, PLACE_MOVE_S, 0.03),
            {"name": "DOWN", "build": self._descent_legs},
            self._fingers("OPEN", SQUEEZE, RELEASE, 0.5, settle=0.3, release=True),
            {"name": "RETREAT", "build": lambda: self._retreat_legs(self.last_target, clear=True)},
        ]
        self._start_leg()
        self.runtime.status_message = f"Đang đặt {display_name(obj)} xuống..."
        return None

    def _descent_legs(self):
        """Above the spot: measure the bottle in the hand again (it may have turned during MOVE), then
        LOWER, DESCEND until it touches the desk, PRESS, with the wrist turned to stand it upright."""
        self._measure_in_hand()
        self.q_place = self._upright(self.q_goal)
        axis = self._hand_for_base(self.spot, self.q_place)
        low = axis + np.array([0.0, 0.0, PLACE_ABOVE_M])
        bottom = axis - np.array([0.0, 0.0, PLACE_BELOW_M])
        lower = self._move("LOWER", self.last_target, low, self.q_lift, self.q_place, 2.0, 0.02)
        lower["until_contact"] = True                # a bottle that slipped in the hand lands early
        descend = self._move("DESCEND", low, bottom, self.q_place, self.q_place,
                             (PLACE_ABOVE_M + PLACE_BELOW_M) / PLACE_SPEED_M_S, 1.0)
        descend["until_contact"] = True
        descend["linear"] = True
        return [lower, descend,
                {"name": "PRESS", "build": lambda: [self._move("PRESS", self.last_target, self.last_target - [0.0, 0.0, PRESS_M],
                                                               self.q_place, self.q_place, 0.7, 1.0)]}]

    def abort(self, reason):
        """Stop: back to the body by the safe path. Keeps holding a lifted object."""
        if not self.active or self.mode == "abort":
            return
        self.result = (False, reason)
        self.runtime.status_message = f"Dừng gắp: {reason}"
        here = self.hand_point()
        self.mode = "abort"
        if self.holding is not None:
            # Keep the bottle: back to the carrying pose, waiting for place().
            _, _, q_now = self._wrist()
            self.legs = [self._to_carry("BACK", here, q_now, 1.5, max_err=0.15)]
        else:
            self.legs = [self._fingers("OPEN", None, OPEN, 0.4)] + self._retreat_legs(here)
        self._start_leg()

    def cancel(self):
        """Immediate stop without a retreat (robot reset / fault): the arm handed back, fingers relaxed."""
        self._carried(False)
        self.legs, self.leg, self.mode, self.holding = [], None, None, None
        self._giving = None
        self._clear_carry()
        self._arm_off(cancel=True)

    def _carried(self, on):
        """Object geoms into CARRIED_GROUP while in the hand (on), back to their own groups (off); the
        noslip solver on while in the hand (NOSLIP_ITERATIONS)."""
        m = self.runtime.model
        m.opt.noslip_iterations = NOSLIP_ITERATIONS if on and self.obj is not None else 0
        if on and self.obj is not None:
            _, obj_geoms = self._contact_geoms(self.obj)
            self._groups = {g: int(m.geom_group[g]) for g in obj_geoms}
            for g in obj_geoms:
                m.geom_group[g] = CARRIED_GROUP
        elif not on:
            for g, group in self._groups.items():
                m.geom_group[g] = group
            self._groups = {}

    # ------------------------------------------------------------------ legs
    def _anchor(self, yaw, surface):
        """Frame of one pick or place: the robot's heading now, the desk top height."""
        self.yaw, self.surface = yaw, surface
        self.q_goal = _yaw_quat(yaw)             # wrist axes = body axes: forearm forward, palm left
        self.q_lift = qmul(self.q_goal, _pitch_quat(LIFT_PITCH_DEG))
        self.q_place = self.q_goal               # placing: q_goal turned to stand the bottle upright
        R = _yaw_rot(yaw)
        self.fwd, self.right = R[:, 0], -R[:, 1]
        pelvis, _ = self._pelvis()
        self.pelvis0 = pelvis[:2].copy()

    def _begin(self, mode, obj, yaw, surface):
        self.mode, self.obj = mode, obj
        self._anchor(yaw, surface)
        self._arm_on()
        _, _, self.q_home = self._wrist()
        self._finger_now = dict(OPEN)
        self._set_fingers(OPEN)

    def _near_body(self, point):
        pelvis, _ = self._pelvis()
        p = pelvis.copy(); p[2] = 0.0
        out = p + RAISE_FWD_M * self.fwd + float((point - p) @ self.right) * self.right
        out[2] = self.surface + HIGH_M
        return out

    def _robot_frame(self):
        """(position, yaw) the carried hand is kept in: the measured pelvis (SONIC: its reference root)."""
        return self._pelvis()

    def _carry_pose(self):
        p, yaw = self._robot_frame()
        quat = qmul(_yaw_quat(yaw + math.radians(CARRY_YAW_DEG)), _pitch_quat(CARRY_PITCH_DEG))
        return p + _yaw_rot(yaw) @ CARRY_REL, quat

    def _to_carry(self, name, a, qa, duration, max_err, check_grip=False):
        point, quat = self._carry_pose()
        return self._move(name, a, point, qa, quat, duration, 0.03, check_grip=check_grip, max_err=max_err)

    def _home_pose(self):
        """Where the hand hung before the pick, in the robot's current frame."""
        p, yaw = self._robot_frame()
        return p + _yaw_rot(yaw) @ self.home_rel, qmul(_yaw_quat(yaw), self.q_home_rel)

    def _retreat_legs(self, start, clear=False):
        """Hand back to where it hung. clear: the hand has just let go of the bottle on the desk (thumb
        still round behind it): straight up first, thumb back above the bottle, then out sideways."""
        legs = []
        if clear:
            top = start + np.array([0.0, 0.0, CLEAR_M])
            legs = [self._move("CLEAR", start, top, self.q_place, self.q_lift, 1.5, 0.03, max_err=0.10),
                    self._fingers("THUMB_BACK", RELEASE, OPEN, 0.4)]
            start, q = top, self.q_lift
            out = start + SIDE_M * self.right + np.array([0.0, 0.0, OUT_RISE_M])
            legs.append(self._move("OUT", start, out, q, q, 1.2, 0.03, max_err=0.10))
            up = out
        else:
            q = self.q_goal
            out = start + SIDE_M * self.right
            up = out.copy(); up[2] = self.surface + HIGH_M
            legs += [self._move("OUT", start, out, q, q, 1.2, 0.03),
                     self._move("UP", out, up, q, q, 1.2, 0.03)]
        back = self._near_body(up)
        home = {"name": "HOME", "build": lambda: [self._move("HOME", back, self._home_pose()[0], self.q_goal,
                                                          self._home_pose()[1], 2.0, 0.05, last=True)]}
        return legs + [
            self._move("BACK", up, back, q, self.q_goal, 1.5, 0.04, max_err=0.15),   # via point, as RAISE
            home,
        ]

    @staticmethod
    def _move(name, a, b, qa, qb, duration, tol, approach=False, check_grip=False, last=False, max_err=None):
        """Hand leg a -> b (smoothstep, duration s), orientation qa -> qb, then wait up to 2 s for the hand to
        come within tol; still off by more than max_err then aborts."""
        return {"name": name, "a": np.asarray(a, float), "b": np.asarray(b, float), "qa": qa, "qb": qb,
                "duration": duration, "tol": tol, "approach": approach, "check_grip": check_grip, "last": last,
                "max_err": max(0.04, 2.5 * tol) if max_err is None else max_err}

    @staticmethod
    def _fingers(name, a, b, duration, settle=0.0, release=False):
        return {"name": name, "fa": a, "fb": b, "duration": duration + settle, "ramp": duration, "release": release}

    def _start_leg(self):
        self.leg = self.legs.pop(0) if self.legs else None
        while self.leg is not None and "build" in self.leg:     # legs that start where the hand is now
            self.legs = self.leg["build"]() + self.legs
            self.leg = self.legs.pop(0) if self.legs else None
        self.t = 0.0
        if self.leg is not None and "fa" in self.leg and self.leg["fa"] is None:
            self.leg["fa"] = dict(self._finger_now)

    def _set_fingers(self, pose):
        import mujoco
        m, d = self.runtime.model, self.runtime.data
        for name, value in pose.items():
            aid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{self.SIDE}_{name}_joint")
            if aid >= 0:
                d.ctrl[aid] = value
        self._finger_now = dict(pose)

    def _target(self, point, quat):
        """Hand reference at point with wrist orientation quat."""
        self.last_target = np.asarray(point, dtype=float).copy()
        self._drive_hand(self.last_target, quat)

    # ------------------------------------------------------------------ the arm (per controller)
    def _arm_on(self, placing=False):
        """The arm starts following _drive_hand targets, the hand holding where it is."""
        raise NotImplementedError

    def _arm_active(self):
        raise NotImplementedError

    def _arm_off(self, cancel=False):
        """The arm back to the controller (no-op when it is not driven)."""
        raise NotImplementedError

    def _arm_to_carry(self):
        """Pick done: the arm stops following hand targets and is held by carry_gesture()."""
        self._arm_off()

    def _drive_hand(self, point, wrist_quat):
        """The hand reference to point (world) with wrist orientation wrist_quat."""
        raise NotImplementedError

    def carry_gesture(self):
        """Joint targets the arm holds while the robot carries the bottle (and while it hands it over), else
        None. Blend them at carry_weight."""
        if (self.holding is None and not self.giving) or self.active or self.carry_targets is None:
            return None
        return {n: v + self._carry_bias[n] for n, v in self.carry_targets.items()}

    def _joint_angles(self, names):
        m, d = self.runtime.model, self.runtime.data
        return {n: float(d.qpos[m.jnt_qposadr[m.joint(n).id]]) for n in names}

    def set_carry_pose(self, kind):
        """While carrying (standing still): glide the holding arm to the "walk" pose (relaxed, for
        the trip), the "offer" pose (held out to a person) or back to the "desk" pose (the bottle high, clear
        of a desk top). Returns None (arm_moving until it is there; at once if it already is) or the refusal."""
        if kind not in ("walk", "desk", "offer"):
            raise ValueError(f"unknown carry pose {kind!r}")
        if self.holding is None or self.carry_targets is None:
            return "Tay không cầm gì."
        if self.active or self.giving:
            return "Robot đang cầm/đặt đồ."
        if self._arm_move is None and kind == self.carry_pose_name:
            return None
        if kind == "desk":
            goal = dict(self._desk_targets)
        else:
            self._measure_in_hand()                # the bottle may have turned in the hand
            p, yaw = self._robot_frame()
            goal = self._arm_ik(p + _yaw_rot(yaw) @ CARRY_REL_POSES[kind], self._upright(_yaw_quat(yaw)))
            if goal is None:
                return "Không tính được tư thế tay: giữ tay ở tư thế hiện tại."
        self._arm_move = (dict(self.carry_targets), goal, 0.0)
        self.carry_pose_name = kind
        return None

    def hand_over(self):
        """Give the held object to the person in front (standing still, any carry pose; "offer" is the one for
        it): the fingers open, the receiver takes it, the arm glides back to where it hung before the pick.
        Returns None (giving until done, then result) or the refusal."""
        if self.holding is None:
            return "Tay không cầm gì."
        if self.active or self.giving:
            return "Robot đang cầm/đặt đồ."
        if self.arm_moving:
            return "Tay đang di chuyển: đợi tay dừng rồi mới đưa."
        self._giving = {"t": 0.0, "obj": self.holding, "given": False}
        self.result = None
        self.runtime.status_message = f"Đang đưa {display_name(self.holding)} cho người nhận..."
        return None

    def _step_giving(self, dt):
        """One control step of hand_over(): RELEASE, the object given, the rest of the fingers open while the
        arm glides home, the carry gesture fades out."""
        g = self._giving
        g["t"] += dt
        self._hold_arm(dt)
        name = display_name(g["obj"])
        if not g["given"]:
            s = _smoothstep(g["t"] / GIVE_RELEASE_S)
            self._set_fingers({n: (1 - s) * SQUEEZE[n] + s * RELEASE[n] for n in SQUEEZE})
            if g["t"] >= GIVE_RELEASE_S:
                self._carried(False)
                self.holding = None
                self.runtime.on_object_given(g["obj"])
                g["given"], g["t_given"] = True, g["t"]
                home = self._home_joints if self._home_joints else self.carry_targets
                self._arm_move = (dict(self.carry_targets), dict(home), 0.0)
                self.carry_pose_name = None                          # no carry pose: gliding back down
            return [0.0, 0.0, 0.0]
        s = _smoothstep((g["t"] - g["t_given"]) / GIVE_OPEN_S)
        self._set_fingers({n: (1 - s) * RELEASE[n] + s * OPEN[n] for n in OPEN})
        if self._arm_move is None:                                   # the arm is back: fade the gesture out
            g["fade"] = g.get("fade", 0.0) + dt
            if g["fade"] >= GIVE_FADE_S:
                self._giving = None
                self._clear_carry()
                self._set_fingers(HAND_DEFAULT_POSE)
                self.result = (True, f"Đã đưa {name} cho người nhận.")
                self.runtime.status_message = self.result[1]
        return [0.0, 0.0, 0.0]

    def _hold_arm(self, dt):
        """Carry gesture upkeep: advance a glide to another pose, and the integral term against the sag."""
        if self.carry_targets is None:
            return
        q = self._joint_angles(CARRY_JOINTS)
        if self._arm_move is not None:                    # gliding to the other carry pose
            start, end, t = self._arm_move
            t += dt
            s = _smoothstep(t / ARM_MOVE_S)
            self.carry_targets = {n: (1 - s) * start[n] + s * end[n] for n in end}
            arrived = all(abs(q[n] - end[n]) < ARM_ARRIVED_RAD for n in end)
            done = t >= ARM_MOVE_S + ARM_SETTLE_S[1] or (t >= ARM_MOVE_S + ARM_SETTLE_S[0] and arrived)
            self._arm_move = None if done else (start, end, t)
        for n, goal in self.carry_targets.items():
            b = self._carry_bias[n] + CARRY_KI * dt * (goal - q[n])
            self._carry_bias[n] = min(CARRY_BIAS_MAX, max(-CARRY_BIAS_MAX, b))

    def _clear_carry(self):
        """No carry gesture any more: the arm back to its controller."""
        self.carry_targets, self.carry_pose_name, self._desk_targets, self._arm_move = None, None, None, None

    def _enter_carry(self):
        """Pick done (hand at the carrying pose): hold the arm there (carry_gesture), the hand targets off."""
        self.carry_targets = self._joint_angles(CARRY_JOINTS)
        self._desk_targets = dict(self.carry_targets)
        self.carry_pose_name, self._arm_move = "desk", None
        self._carry_bias = {n: 0.0 for n in CARRY_JOINTS}
        self._loose_t = 0.0
        self._arm_to_carry()

    def step(self, dt):
        """Advance one control step; returns the body velocity command ([0,0,0]: stand) or None."""
        if not self.active:
            if self.giving:                           # handing it over: stand still
                if self.runtime.fault:
                    self.cancel()
                    return None
                return self._step_giving(dt)
            if self.holding is not None:              # carrying: the robot may walk
                if self.runtime.fault:
                    return None
                self._hold_arm(dt)
                self._loose_t = 0.0 if self._in_hand() else self._loose_t + dt
                if self._loose_t >= DROP_S:
                    name = display_name(self.holding)
                    self._carried(False)
                    self.holding = None
                    self._clear_carry()
                    self._set_fingers(HAND_DEFAULT_POSE)
                    self.result = (False, f"{name} bị rơi khỏi tay.")
                    self.runtime.status_message = self.result[1]
            return None
        rt = self.runtime
        if rt.fault:
            self.cancel()
            return None
        leg = self.leg
        self.t += dt
        pelvis, _ = self._pelvis()
        if self.mode != "abort" and np.linalg.norm(pelvis[:2] - self.pelvis0) > MAX_DRIFT_M:
            self.abort("robot bị xê dịch khi đang gắp")
            return [0.0, 0.0, 0.0]
        if "fa" in leg:
            s = _smoothstep(self.t / leg["ramp"])
            self._set_fingers({n: (1 - s) * leg["fa"][n] + s * leg["fb"][n] for n in leg["fb"]})
            if self.t >= leg["duration"]:
                if leg.get("release"):
                    self.holding = None
                    self._carried(False)
                self._next()
            return [0.0, 0.0, 0.0]
        if "a" in leg:
            s = min(1.0, self.t / leg["duration"]) if leg.get("linear") else _smoothstep(self.t / leg["duration"])
            point = (1 - s) * leg["a"] + s * leg["b"]
            quat = slerp(leg["qa"], leg["qb"], s)
            self._target(point, quat)
            if leg.get("until_contact") and self.supported(self.obj):
                self._next()                         # on the desk: the hand stays where it is
                return [0.0, 0.0, 0.0]
            if leg["approach"] and self.mode == "pick":
                links, _ = self.contacts(self.obj)
                if links:
                    self.abort("tay chạm vào chai trước khi tới chỗ gắp")
                    return [0.0, 0.0, 0.0]
        if leg.get("check_grip") and self.t > 0.5 and not self.gripped(self.obj):
            self.abort("không giữ được chai")
            return [0.0, 0.0, 0.0]
        if self.t >= leg["duration"]:
            if "b" in leg:
                err = float(np.linalg.norm(self.hand_point() - leg["b"]))
                if err > leg["tol"] and self.t < leg["duration"] + 2.0:
                    return [0.0, 0.0, 0.0]           # wait for the hand to arrive
                if err > leg["max_err"] and self.mode != "abort":
                    self.abort(f"tay không tới được điểm {leg['name']} (lệch {err * 100:.0f} cm)")
                    return [0.0, 0.0, 0.0]
            if leg["name"] == "HELD":
                base, _ = self.object_pose(self.obj)
                if base[2] - self.base0[2] < LIFT_M - 0.05:
                    self.abort("chai không được nhấc lên cùng tay")
                    return [0.0, 0.0, 0.0]
                self.holding = self.obj
                self._measure_in_hand()
                self._carried(True)
            if leg.get("last"):
                self._arm_off()
                self._set_fingers(HAND_DEFAULT_POSE)
            self._next()
        return [0.0, 0.0, 0.0]

    def _next(self):
        self._start_leg()
        if self.leg is None:
            if self.holding is not None:
                self._enter_carry()
            name = display_name(self.obj)
            if self.mode == "pick":
                self.result = (True, f"Đã cầm {name}.")
            elif self.mode == "place":
                base, tilt = self.object_pose(self.obj)
                off = float(np.linalg.norm((base - self.spot)[:2]))
                if tilt > PLACED_TILT_DEG or off > PLACED_ERR_M:
                    self.result = (False, f"{name} không đứng vững chỗ đặt (nghiêng {tilt:.0f} độ, lệch {off * 100:.0f} cm).")
                else:
                    self.result = (True, f"Đã đặt {name} xuống.")
            if self.result:
                self.runtime.status_message = self.result[1]
            self.mode = None
