"""Picking up and putting down the water bottle on RL (the shared state machine: controllers/bottle_grasp.py).

RL walks and balances on the legs; the right arm, driven by inverse kinematics (controllers/ik_arm_grasp.py: its
position targets overwritten after each policy step, with gravity compensation and raised gains while holding), is
taken from it while the hand works or holds something. Those joints are hidden in the policy's observation
(blended to their default pose, as the RL bow / pointing gestures do: MujocoArticulation.set_gesture_mask).
Feasibility (MuJoCo): RL standing with the hand 0.40 m ahead / 0.20 m right at desk height and 0.5 kg in it
drifted 1-2 cm, tilted < 4 deg, no step; walking to Khu_Vuc_Cafe with it held arrived, < 5 deg.
"""
import math

from controllers.arrival_greeting import hold_pose_command
from controllers.ik_arm_grasp import IkArmGrasp
from navigation.local_planner import pose

# Carrying (the close poses of controllers/ik_arm_grasp.py), RL coasts on after a stop: 10-17 cm (desk pose) at
# 0.16-0.32 m/s ...
RL_CARRY_STOP_LEAD_S = 0.3    # ... part of it: the fetch approach stops that much early (0.55 s, all of it: 6-7 cm
                              # short of the stance, and RL takes no step that short)
# Carrying, RL coasts a few cm on each stop: waiting at Phong_Hop_1's door it crept to 8-10 cm from the frame,
# under the 10 cm from which navigation backs out by itself, and gave up after 180 s (twice in three trips).
# SONIC's 5 cm, for the same reason.
RL_CARRY_ESCAPE_CLEARANCE_M = 0.05
# ... it got there because, the bottle in the right hand, RL drifts right: the path follower walked it 5 deg off
# its heading to hold the line, and in the 1.66 m corridor by the door (keep-right) that took it to the wall.
# A wider keep-right gap, as SONIC's sway asks for (LANE_EXTRA_M): 6 cm still stuck there, 10 cm through from 5
# starts (4 positions / headings).
RL_CARRY_LANE_EXTRA_M = 0.10
# Standing with the hand busy (picking, placing, the bottle held - out to a person or in a carry pose - or being
# handed over) and nothing telling it to walk: the arm and the bottle ahead of the body can tip RL into walking
# forward from a zero command, as the greeting's bow and inviting arm did (~0.7 m, arrival_greeting.BOW_HOLD_*).
# The same closed-loop hold (arrival_greeting.hold_pose_command), on the pose where it came to rest.
RL_STAND_QUIET_M_S = 0.04     # the rest pose: where it moves slower than this after the stop ...
RL_STAND_REST_S = 1.0         # ... or where it is this long after it, still coasting


class RlBottleGrasp(IkArmGrasp):
    CONTROLLER = "rl"
    WRONG_CONTROLLER = "Phần cầm nắm này chạy trên RL: đang dùng bộ điều khiển khác."

    def __init__(self, runtime):
        super().__init__(runtime)
        self._rest = None             # (x, y, yaw) held while standing with the hand busy (stand_command)
        self._still_t = 0.0

    @property
    def carry_stop_lead_s(self):
        return RL_CARRY_STOP_LEAD_S if self.holding is not None else 0.0

    @property
    def escape_clearance_m(self):
        return RL_CARRY_ESCAPE_CLEARANCE_M if self.holding is not None else None

    @property
    def lane_extra_m(self):
        return RL_CARRY_LANE_EXTRA_M if self.holding is not None else None

    # ------------------------------------------------------------------ applied by the runtime
    def stand_command(self, cmd, dt):
        """The body command, a zero one (stand) turned into a hold on the rest pose while the hand is busy."""
        if not self.busy or any(abs(float(c)) > 1e-9 for c in cmd):
            self._rest, self._still_t = None, 0.0
            return cmd
        state = self.runtime.last_state
        x, y, yaw = pose(state)
        if self._rest is None:
            self._still_t += dt
            v = state["base_linear_velocity_world_m_s"]
            if math.hypot(v[0], v[1]) > RL_STAND_QUIET_M_S and self._still_t < RL_STAND_REST_S:
                return cmd
            self._rest = (x, y, yaw)
        return hold_pose_command(x, y, yaw, self._rest)

    def arm_mask(self, default):
        """Observation mask for the RL policy: the held arm joints at their default pose, or None."""
        cmd = self._taken_arm()
        if cmd is None:
            return None
        return {i: ("blend", float(default[i]), float(cmd[1])) for i in self._indices()["dof"]}
