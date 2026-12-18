"""Picking up and putting down the water bottle on SONIC (the shared state machine: controllers/bottle_grasp.py).

SONIC keeps the legs, the gait and the posture; the right arm follows inverse kinematics (controllers/ik_arm_grasp.py).
As on RL its joint targets are written straight to the arm after SONIC's step, with gravity compensation; they also
go into SONIC's reference motion as a gesture (set_gesture), so that SONIC balances for the arm where it is. Left to
track the gesture itself, SONIC kept the arm 0.2-0.5 rad off (the hand 6-9 cm off the IK targets, 3 of 6 fetches
failed); carrying that way, the bottle crept 4 cm in the hand in 70 s and fell.
SONIC's own teleop mode (wrist goals into its network, commit e3830f0) was removed: the arm is solved the same
way on either controller.
"""
from controllers.bottle_grasp import CARRY_JOINTS
from controllers.ik_arm_grasp import IkArmGrasp
from controllers.sonic_locomotion import yaw_of


class SonicBottleGrasp(IkArmGrasp):
    CONTROLLER = "sonic"
    # The IK solution kept near a straight wrist: warm-started step after step it wandered off (wrist pitch -1.3
    # rad over the desk; backing away from a placed bottle it stuck 19-32 cm short of BACK, the arm where commanded).
    IK_WRIST_REST_GAIN = 0.3
    WRONG_CONTROLLER = "Phần cầm nắm này chạy trên SONIC: đang dùng bộ điều khiển khác."

    def arm_gesture(self):
        """(MuJoCo joint name -> angle, weight) for SONIC's set_gesture, or None: SONIC has the arm."""
        cmd = self._taken_arm()
        if cmd is None:
            return None
        targets, w = cmd
        return {n: float(targets[i]) for i, n in enumerate(CARRY_JOINTS)}, w

    def _robot_frame(self):
        """The measured pelvis and the heading of SONIC's reference root (steadier than the swaying pelvis while
        walking)."""
        pelvis, yaw = self._pelvis()
        so = getattr(self.runtime.policy, "active", None)
        if hasattr(so, "reference_root"):
            yaw = yaw_of(so.reference_root()[1])
        return pelvis, yaw
