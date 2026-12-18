"""The right arm driven by inverse kinematics, for either controller (RL: controllers/rl_bottle_grasp.py, SONIC:
controllers/sonic_bottle_grasp.py; the shared state machine: controllers/bottle_grasp.py).

  pick / place legs        damped least-squares inverse kinematics of the arm, warm-started every control step
                           and rate-limited (ARM_MAX_RATE), plus an integral on the joint error while the arm is
                           near rest (the hand reaches its target under the arm's sag / the controller's tracking
                           error)
  carrying / handing over  carry_gesture(): the held joint angles plus the integral against the bottle's weight
  handed back              the last command fades out over ARM_RELEASE_S
apply_arm(), after the controller's step, overwrites the arm's position targets with arm_command() on top of
gravity compensation: the arm's own weight (qfrc_bias / kp) and, from LIFT on while the bottle is off the desk,
the bottle's (its mass at the hand point, J^T m g / kp). Without that the arm took ~1 s to wind its integral up
under the lifted bottle, overshot and sank 8 cm (on RL: the bottle slipped below the HELD check). While it holds
something (and hands it over) the arm's kp / kd are raised (ARM_HOLD_GAIN). The controller keeps the legs, the
gait and the balance; how it is told about the arm is its own (RL: the arm hidden in its observation, SONIC: the
targets as a gesture in its reference motion).
"""
import math

import mujoco
import numpy as np

from controllers.bottle_grasp import AXIS_IN_WRIST, CARRY_BIAS_MAX, CARRY_JOINTS, IK_TOL, BottleGraspBase, _smoothstep
from controllers.manipulation_objects import body_name
from controllers.sonic_locomotion import rotmat

ARM_IK_ITERATIONS = 20       # per control step, warm-started from the last solution
ARM_IK_DAMPING = 0.05
_DAMPING_6 = ARM_IK_DAMPING ** 2 * np.eye(6)
_EYE_6, _EYE_ARM = np.eye(6), np.eye(len(CARRY_JOINTS))
ARM_KI = 2.0                 # 1/s, integral on the joint error while following hand targets (0.5 on RL: a place
                             # knocked the bottle over)
ARM_BIAS_MAX = 0.4           # rad
ARM_KI_QUIET_RAD_S = 0.3     # the integral runs only while the arm is near rest (|qdot| below): it takes out the
                             # static error and never pumps a swing (on RL the hanging arm swung +-0.17 rad without)
ARM_RELEASE_S = 0.5          # the arm handed back to the controller over this
ARM_MAX_RATE = 3.0           # rad/s per joint: a far target (a new wrist orientation) is approached, not jumped to
# Carrying, the arm's kp / kd (RL's: 14.3 / 0.9 Nm per rad) are raised this much (software on the real robot too:
# its per-joint kp / kd commands). With RL's own the hand shook with the gait and the bottle crept down through
# the fingers, ~0.35 cm/s, noslip on or not (30 / 100 iterations, slower walking, a tighter squeeze: no better):
# it fell 100-120 s into a walk to Khu_Vuc_Cafe / Phong_Hop / Sanh_Chinh. 3x: 0.7 cm over the same trip.
ARM_HOLD_GAIN = 3.0
PAYLOAD_LEGS_OFF = ("PRESS", "OPEN", "CLEAR", "THUMB_BACK", "OUT", "UP", "BACK", "HOME")   # placing: on the desk


class IkArmGrasp(BottleGraspBase):
    # Null-space pull of the wrist joints (roll / pitch / yaw) toward 0 per IK iteration (0: none). The arm has one
    # joint more than the hand's pose needs; warm-started step after step the solution may wander there.
    IK_WRIST_REST_GAIN = 0.0

    def __init__(self, runtime):
        super().__init__(runtime)
        self._driving = False         # following hand targets (pick / place legs)
        self._arm_q = None            # their joint targets, CARRY_JOINTS order
        self._drive_bias = np.zeros(len(CARRY_JOINTS))
        self._release = None          # (joint targets, t): fading back to the controller
        self._idx = None
        self._stiff = False           # the arm's gains raised (_hold_gains)

    def _indices(self):
        if self._idx is None:
            m, art = self.runtime.model, self.runtime.articulation
            joints = [m.joint(n).id for n in CARRY_JOINTS]
            names = list(art.dof_names)
            dof = [names.index(n) for n in CARRY_JOINTS]
            act = np.array([art.act_ids[i] for i in dof])
            self._idx = {
                "qadr": np.array([m.jnt_qposadr[j] for j in joints]),
                "dadr": np.array([m.jnt_dofadr[j] for j in joints]),
                "lo": m.jnt_range[joints, 0].copy(), "hi": m.jnt_range[joints, 1].copy(),
                "dof": dof, "act": act, "kp": m.actuator_gainprm[act, 0].copy(),
                "kd": -m.actuator_biasprm[act, 2].copy(),
                "wrist": m.body(f"{self.SIDE}_wrist_yaw_link").id,
                "scratch": mujoco.MjData(m),
            }
        return self._idx

    def _measured(self):
        return self.runtime.data.qpos[self._indices()["qadr"]].copy()

    # ------------------------------------------------------------------ the arm
    def _arm_on(self, placing=False):
        q = self._measured()
        self._drive_bias = np.zeros(len(CARRY_JOINTS))
        if placing and self.carry_targets is not None:
            # Carrying: keep the arm's command where it is (held angles + the integral against the bottle).
            held = np.array([self.carry_targets[n] + self._carry_bias.get(n, 0.0) for n in CARRY_JOINTS])
            self._drive_bias = np.clip(held - q, -ARM_BIAS_MAX, ARM_BIAS_MAX)
        self._arm_q, self._driving, self._release = q, True, None

    def _arm_active(self):
        return self._driving

    def _arm_off(self, cancel=False):
        if self._driving and not cancel:
            self._release = (self._arm_q + self._drive_bias, 0.0)
        if cancel:
            self._release = None
            self._hold_gains(False)
        self._driving = False

    def _arm_to_carry(self):
        """The carry gesture takes over with the same command: held angles = measured, the rest in its bias."""
        if self._driving:
            q = self._measured()
            command = self._arm_q + self._drive_bias
            self._carry_bias = {n: float(np.clip(command[i] - q[i], -CARRY_BIAS_MAX, CARRY_BIAS_MAX))
                                for i, n in enumerate(CARRY_JOINTS)}
        self._driving = False

    def _solve_ik(self, q0, point, quat, iterations, rest_gain=0.0):
        """Damped least squares from the arm angles q0, the rest of the robot as it stands (scratch copy of the state,
        joint limits respected): (arm angles, [position; rotation] error, goal_R @ R.T) after at most iterations
        steps. rest_gain: the wrist roll / pitch / yaw pulled toward 0 in the null space."""
        ix = self._indices()
        m, d, qadr, b = self.runtime.model, ix["scratch"], ix["qadr"], ix["wrist"]
        d.qpos[:] = self.runtime.data.qpos
        d.qpos[qadr] = q0
        goal_R, point = rotmat(quat), np.asarray(point, float)
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for i in range(iterations + 1):
            mujoco.mj_kinematics(m, d)
            R = d.xmat[b].reshape(3, 3)
            hand = d.xpos[b] + R @ AXIS_IN_WRIST
            E = goal_R @ R.T
            err = np.concatenate([point - hand, 0.5 * np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])])
            if i == iterations or (np.linalg.norm(err[:3]) < 1e-3 and np.linalg.norm(err[3:]) < 1e-3):
                break
            mujoco.mj_comPos(m, d)
            mujoco.mj_jac(m, d, jacp, jacr, hand, b)
            J = np.vstack([jacp[:, ix["dadr"]], jacr[:, ix["dadr"]]])
            q = d.qpos[qadr]
            if rest_gain:
                JJ = np.linalg.solve(J @ J.T + _DAMPING_6, _EYE_6)
                rest = np.zeros(len(CARRY_JOINTS))
                rest[4:] = -rest_gain * q[4:]                                    # wrist roll, pitch, yaw -> 0
                dq = J.T @ JJ @ err + (_EYE_ARM - J.T @ JJ @ J) @ rest
            else:
                dq = J.T @ np.linalg.solve(J @ J.T + _DAMPING_6, err)
            d.qpos[qadr] = np.clip(q + dq, ix["lo"], ix["hi"])
        return d.qpos[qadr].copy(), err, E

    def _drive_hand(self, point, wrist_quat):
        """Warm-started from the last targets, ARM_IK_ITERATIONS a step, then rate limited: the joint targets that
        put the hand reference at point."""
        q, _, _ = self._solve_ik(self._arm_q, point, wrist_quat, ARM_IK_ITERATIONS, self.IK_WRIST_REST_GAIN)
        step = ARM_MAX_RATE * self.runtime.control_dt
        self._arm_q = self._arm_q + np.clip(q - self._arm_q, -step, step)

    def _arm_ik(self, point, quat, iterations=150):
        """Joint angles of CARRY_JOINTS that put the hand reference at point (world) with wrist orientation quat,
        from where the arm is; None when it does not get within IK_TOL."""
        q, err, E = self._solve_ik(self._measured(), point, quat, iterations)
        angle = math.acos(max(-1.0, min(1.0, (float(np.trace(E)) - 1.0) / 2.0)))
        if np.linalg.norm(err[:3]) > IK_TOL[0] or angle > IK_TOL[1]:
            return None
        return {n: float(v) for n, v in zip(CARRY_JOINTS, q)}

    # ------------------------------------------------------------------ applied by the runtime
    def arm_command(self):
        """(joint targets in CARRY_JOINTS order, weight) the right arm holds now, or None: the controller has it."""
        if self._driving:
            return self._arm_q + self._drive_bias, 1.0
        carry = self.carry_gesture()
        if carry is not None:
            return np.array([carry[n] for n in CARRY_JOINTS]), self.carry_weight
        if self._release is not None:
            targets, t = self._release
            return targets, 1.0 - _smoothstep(t / ARM_RELEASE_S)
        return None

    def _taken_arm(self):
        """arm_command() for the controller's hook (arm_mask / arm_gesture); None: the arm is the controller's again,
        its own gains too."""
        cmd = self.arm_command()
        if cmd is None:
            self._hold_gains(False)
        return cmd

    def _advance_arm(self, dt):
        """One control step of the arm's own state (the integral, the release fade). Returns arm_command() for this
        step, taken before the fade moves on."""
        cmd = self.arm_command()
        if cmd is None:
            return None
        if self._driving:
            ix = self._indices()
            if float(np.linalg.norm(self.runtime.data.qvel[ix["dadr"]])) < ARM_KI_QUIET_RAD_S:
                self._drive_bias = np.clip(self._drive_bias + ARM_KI * dt * (self._arm_q - self._measured()),
                                           -ARM_BIAS_MAX, ARM_BIAS_MAX)
            cmd = (self._arm_q + self._drive_bias, 1.0)
        if self._release is not None and not self._driving:
            t = self._release[1] + dt
            self._release = None if t >= ARM_RELEASE_S else (self._release[0], t)
        return cmd

    def _payload_torque(self):
        """Arm joint torques that carry the bottle's weight at the hand point while it is lifted, else 0."""
        obj, leg = self.obj, (self.leg or {}).get("name")
        lifted = self.holding is not None or (self.mode == "pick" and leg in ("LIFT", "HELD", "STOW"))
        if obj is None or not lifted or (self.mode == "place" and leg in PAYLOAD_LEGS_OFF):
            return 0.0
        m, d, ix = self.runtime.model, self.runtime.data, self._indices()
        mass = float(m.body_subtreemass[m.body(body_name(obj)).id])
        jacp = np.zeros((3, m.nv))
        mujoco.mj_jac(m, d, jacp, None, self.hand_point(), ix["wrist"])
        tau = jacp[:, ix["dadr"]].T @ np.array([0.0, 0.0, mass * 9.81])
        if self.mode == "pick" and leg == "LIFT":                    # the desk hands the weight over during LIFT
            tau = tau * _smoothstep(self.t / max(1e-6, self.leg["duration"]))
        return tau

    def _hold_gains(self, on):
        """The arm's kp / kd at ARM_HOLD_GAIN x the controller's (on) or back to the controller's."""
        if on == self._stiff:
            return
        m, ix = self.runtime.model, self._indices()
        s = ARM_HOLD_GAIN if on else 1.0
        m.actuator_gainprm[ix["act"], 0] = s * ix["kp"]
        m.actuator_biasprm[ix["act"], 1] = -s * ix["kp"]
        m.actuator_biasprm[ix["act"], 2] = -s * ix["kd"]
        self._stiff = on

    def apply_arm(self, dt):
        """After the controller's step: overwrite the arm's position targets (gravity compensation, held gains)."""
        cmd = self._advance_arm(dt)
        if cmd is None:
            return
        ix = self._indices()
        d = self.runtime.data
        targets, w = cmd
        self._hold_gains((self.holding is not None or self.giving) and not self._driving)   # handed over: the
                                                                    # arm still out, kept stiff on its way back
        kp = self.runtime.model.actuator_gainprm[ix["act"], 0]
        target = targets + (d.qfrc_bias[ix["dadr"]] + self._payload_torque()) / kp
        d.ctrl[ix["act"]] = (1.0 - w) * d.ctrl[ix["act"]] + w * target
