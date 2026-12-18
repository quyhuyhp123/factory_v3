"""End-to-end verification of MuJoCo Unitree G1 runtime + MultiRouteController + Agent Bridge."""
import copy
import math
import os
import time
import types
import unittest
from unittest import mock
import requests

import controllers.mujoco_runtime as runtime_module
from controllers.mujoco_runtime import MujocoRuntime, RealtimePacer


class MujocoRuntimeTests(unittest.TestCase):
    def test_stand_walk_navigate_and_blockers(self):
        rt = MujocoRuntime(agent_bridge=True, bridge_port=0)
        port = rt.agent_session.bridge.port
        base = f"http://127.0.0.1:{port}"
        try:
            # 1. Stand balanced for 1.5s (75 steps @ 50Hz)
            for _ in range(75):
                rt.step_once()
            st0 = requests.get(base + "/status", timeout=3).json()
            self.assertFalse(st0["emergency_stop"], f"Fault while standing: {st0}")
            self.assertGreater(st0["position"][2], 0.65, f"Robot fell while standing: z={st0['position'][2]}")

            # 2. Send semantic navigation command via HTTP bridge (exact same API as Chat UI)
            tok = st0["motion_token"]
            r = requests.post(
                base + "/command",
                headers={"Idempotency-Key": "mj-e2e-1", "If-Motion-Token": tok},
                json={"command": "navigate_to", "params": {"location_id": "Phong_Hop_1"}},
                timeout=3,
            )
            self.assertEqual(r.status_code, 202)

            # 3. Turn 90 deg at ENTRY (~3.5s at 0.5 rad/s) and walk forward (~4.5s)
            for _ in range(500):
                rt.step_once()
                if rt.agent_session.pending:
                    time.sleep(0.002)
            st1 = requests.get(base + "/status", timeout=3).json()
            moved = math.dist(st0["position"][:2], st1["position"][:2])
            self.assertFalse(st1["emergency_stop"], f"Fault while walking: {st1}")
            self.assertGreater(st1["position"][2], 0.65, f"Robot fell while walking: z={st1['position'][2]}")
            self.assertGreater(moved, 0.15, f"Robot did not walk far enough: {moved:.3f}m")
            self.assertEqual(st1["location_id"], "Phong_Hop_1")

            # 4. Spawn and clear blocker human via HTTP bridge
            r2 = requests.post(
                base + "/command",
                headers={"Idempotency-Key": "mj-e2e-2"},
                json={"command": "spawn_blocker", "params": {}},
                timeout=3,
            )
            self.assertEqual(r2.status_code, 202)
            for _ in range(10):
                rt.step_once()
            st2 = requests.get(base + "/status", timeout=3).json()
            self.assertEqual(st2["blocking_people"], 1)

            r3 = requests.post(
                base + "/command",
                headers={"Idempotency-Key": "mj-e2e-3"},
                json={"command": "clear_blockers", "params": {}},
                timeout=3,
            )
            self.assertEqual(r3.status_code, 202)
            for _ in range(10):
                rt.step_once()
            st3 = requests.get(base + "/status", timeout=3).json()
            self.assertEqual(st3["blocking_people"], 0)
        finally:
            rt.close()

    def test_arrival_greeting_step_aside_bow_and_chat_event(self):
        rt = MujocoRuntime(agent_bridge=True, bridge_port=0)
        port = rt.agent_session.bridge.port
        base = f"http://127.0.0.1:{port}"
        try:
            # Stand at the outside-door spot of meeting room 1 facing the door (+Y).
            spawn = rt.factory_cfg["robot_spawn"]; saved = copy.deepcopy(spawn)
            spawn["position_from_marker_m"] = [16.52, 26.19, 0.0]; spawn["heading_deg"] = 90.0
            rt.reset_robot(); rt.factory_cfg["robot_spawn"] = saved
            for _ in range(50):
                rt.step_once()
            p0 = list(rt.last_state["base_position_m"])
            rt.greeting.start("Phòng họp 1", "Phong_Hop_1")
            self.assertEqual(rt.greeting.side, "right")
            # 50 cm beyond the right door edge: door half-opening + 0.5 m to the right (+X)
            door = rt.patrol.zone_map.doorways["Phong_Hop_1"][0]
            self.assertAlmostEqual(rt.greeting.spot[0] - door["center"][0],
                                   door["width_m"] / 2 + rt.patrol.zone_map.radius + 0.5, delta=0.01)
            min_z = 10.0
            max_bow = 0.0
            min_r_roll = 0.0
            max_bow_drift = 0.0
            p_bow_start = None
            p_side = None
            idx_waist = rt.articulation.dof_names.index("waist_pitch_joint")
            idx_rroll = rt.articulation.dof_names.index("right_shoulder_roll_joint")

            # Run full greeting cycle (STEP_SIDE + TURN_SIDEWAYS + SETTLE + BOW_AND_INVITE) + post-settle
            for _ in range(640):
                rt.step_once()
                st = rt.last_state
                min_z = min(min_z, st["base_position_m"][2])
                max_bow = max(max_bow, st["joint_positions_rad"][idx_waist])
                min_r_roll = min(min_r_roll, st["joint_positions_rad"][idx_rroll])
                if rt.greeting.phase == "TURN_SIDEWAYS" and p_side is None:
                    p_side = tuple(st["base_position_m"][:2])
                if rt.greeting.phase == "BOW_AND_INVITE" and p_bow_start is None:
                    p_bow_start = tuple(st["base_position_m"][:2])
                if p_bow_start is not None:
                    max_bow_drift = max(max_bow_drift, math.dist(p_bow_start, st["base_position_m"][:2]))

            p1 = rt.last_state["base_position_m"]
            stepped = math.dist(p0[:2], p1[:2])
            self.assertIsNone(rt.fault, f"Fault during greeting: {rt.fault}")
            self.assertFalse(rt.greeting.active, "Greeting should finish cleanly")
            self.assertGreater(min_z, 0.75, f"Robot balance dipped during greeting: min_z={min_z:.3f}")
            self.assertLess(max_bow_drift, 0.08, f"Robot lunged during bow: max_bow_drift={max_bow_drift:.3f}m")
            self.assertGreater(stepped, 0.8, f"Robot did not step aside: {stepped:.3f}m")
            self.assertIsNotNone(p_side, "Greeting never reached the turn")
            self.assertLess(math.dist(p_side, rt.greeting.spot), 0.08, "Robot did not reach the side spot")
            self.assertGreater(max_bow, 0.18, f"Robot did not bow enough: {max_bow:.3f} rad")
            self.assertLess(min_r_roll, -0.45, f"Right arm did not open outward: {min_r_roll:.3f} rad")

            events = requests.get(base + "/events?since=0", timeout=3).json()["events"]
            greetings = [e for e in events if e["event_type"] == "ARRIVAL_GREETING"]
            self.assertEqual(len(greetings), 1)
            self.assertEqual(greetings[0]["message"], "Đã đến Phòng họp 1, mời bạn vào!")
        finally:
            rt.close()

    def test_llm_bow_greet_tool_triggers_in_place_bow(self):
        from agent.tools import RobotTools, SCHEMAS
        self.assertIn("bow_greet", [s["function"]["name"] for s in SCHEMAS])
        rt = MujocoRuntime(agent_bridge=True, bridge_port=0)
        port = rt.agent_session.bridge.port
        base = f"http://127.0.0.1:{port}"
        try:
            tools = RobotTools({"robot_bridge_url": base, "http_timeout_seconds": 3})
            st0 = tools.read("/status")
            out = tools.call("bow_greet", {}, st0["motion_token"], "llm-bow-1")
            self.assertEqual(out["status"], "QUEUED")

            min_z = 10.0
            max_bow = 0.0
            max_bow_drift = 0.0
            p0 = tuple(rt.last_state["base_position_m"][:2])
            idx_waist = rt.articulation.dof_names.index("waist_pitch_joint")
            for _ in range(280):
                rt.step_once()
                st = rt.last_state
                min_z = min(min_z, st["base_position_m"][2])
                max_bow = max(max_bow, st["joint_positions_rad"][idx_waist])
                max_bow_drift = max(max_bow_drift, math.dist(p0, st["base_position_m"][:2]))

            self.assertIsNone(rt.fault)
            self.assertFalse(rt.greeting.active)
            self.assertGreater(min_z, 0.75)
            self.assertLess(max_bow_drift, 0.08, f"Robot lunged during in-place bow: {max_bow_drift:.3f}m")
            self.assertGreater(max_bow, 0.18)
            events = requests.get(base + "/events?since=0", timeout=3).json()["events"]
            greetings = [e for e in events if e["event_type"] == "ARRIVAL_GREETING"]
            self.assertEqual(len(greetings), 1)
            self.assertEqual(greetings[0]["message"], "Xin chào các bạn!")
        finally:
            rt.close()

    def test_bow_only_greeting_keeps_arms_still(self):
        from agent.tools import RobotTools
        rt = MujocoRuntime(agent_bridge=True, bridge_port=0)
        base = f"http://127.0.0.1:{rt.agent_session.bridge.port}"
        try:
            tools = RobotTools({"robot_bridge_url": base, "http_timeout_seconds": 3})
            out = tools.call("bow", {}, tools.read("/status")["motion_token"], "llm-bow-only-1")
            self.assertEqual(out["status"], "QUEUED")
            names = rt.articulation.dof_names
            idx_waist = names.index("waist_pitch_joint")
            arms = [names.index(n) for n in ("right_shoulder_roll_joint", "right_shoulder_pitch_joint",
                                             "left_shoulder_roll_joint", "left_shoulder_pitch_joint")]
            arm0 = [rt.last_state["joint_positions_rad"][i] for i in arms]
            p0 = tuple(rt.last_state["base_position_m"][:2])
            min_z, max_bow, max_drift, max_arm = 10.0, 0.0, 0.0, 0.0
            for _ in range(280):
                rt.step_once()
                st = rt.last_state
                min_z = min(min_z, st["base_position_m"][2])
                max_bow = max(max_bow, st["joint_positions_rad"][idx_waist])
                max_drift = max(max_drift, math.dist(p0, st["base_position_m"][:2]))
                max_arm = max(max_arm, max(abs(st["joint_positions_rad"][i] - a) for i, a in zip(arms, arm0)))
            self.assertIsNone(rt.fault)
            self.assertFalse(rt.greeting.active)
            self.assertGreater(min_z, 0.75)
            self.assertLess(max_drift, 0.08, f"Robot lunged during bow-only greeting: {max_drift:.3f}m")
            self.assertGreater(max_bow, 0.18, f"Robot did not bow enough: {max_bow:.3f} rad")
            self.assertLess(max_arm, 0.2, f"Arms moved during bow-only greeting: {max_arm:.3f} rad")
            events = requests.get(base + "/events?since=0", timeout=3).json()["events"]
            greetings = [e for e in events if e["event_type"] == "ARRIVAL_GREETING"]
            self.assertEqual([g["message"] for g in greetings], ["Xin chào bạn!"])
        finally:
            rt.close()

    def test_give_directions_points_the_way_without_walking(self):
        # "Chỉ đường": the tool waits for the planned directions; the robot turns, points with the
        # left arm, turns back and stays where it is (no trip is started).
        import threading
        from agent.tools import RobotTools
        from navigation.local_planner import pose, wrap
        rt = MujocoRuntime(agent_bridge=True, bridge_port=0)
        base = f"http://127.0.0.1:{rt.agent_session.bridge.port}"
        try:
            for _ in range(50):
                rt.step_once()
            tools = RobotTools({"robot_bridge_url": base, "http_timeout_seconds": 3})
            token = tools.read("/status")["motion_token"]
            x0, y0, yaw0 = pose(rt.last_state)
            box = {}
            worker = threading.Thread(target=lambda: box.update(out=tools.call(
                "give_directions", {"location_id": "Ban_Anh_Phong"}, token, "dir-1")), daemon=True)
            worker.start()
            phases, min_z, arm_dir = set(), 10.0, None
            for _ in range(int(25 / rt.control_dt)):
                rt.step_once()
                if rt.agent_session.directions:
                    time.sleep(0.002)
                min_z = min(min_z, rt.last_state["base_position_m"][2])
                phases.add(rt.greeting.phase)
                if rt.greeting.phase == "POINT" and rt.greeting.elapsed > 2.0 and arm_dir is None:
                    import mujoco
                    m, d, side = rt.model, rt.data, rt.greeting.side
                    sh = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{side}_shoulder_pitch_link")]
                    wr = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{side}_wrist_yaw_link")]
                    arm_dir = math.atan2(wr[1] - sh[1], wr[0] - sh[0])
                if not worker.is_alive() and len(phases) > 1 and not rt.greeting.active:
                    break
            worker.join(1)
            out = box.get("out")
            self.assertIsNotNone(out, "give_directions returned no answer")
            self.assertEqual(out["status"], "COMPLETED")
            self.assertGreaterEqual(len(out["steps"]), 2)
            self.assertIn("vào Khu Làm việc", out["summary"])
            self.assertIn("Bàn anh Phong", out["arrival"]["text"])
            self.assertIn("giơ tay", out["robot_gesture"])
            self.assertTrue({"POINT", "TURN_BACK"} <= phases, phases)
            # Points along the first leg (north up the corridor from the spawn) within 15 deg.
            self.assertIsNotNone(arm_dir)
            self.assertLess(abs(math.degrees(wrap(arm_dir - math.pi / 2))), 15.0)
            x1, y1, yaw1 = pose(rt.last_state)
            self.assertIsNone(rt.fault)
            self.assertGreater(min_z, 0.72)
            self.assertLess(math.dist((x0, y0), (x1, y1)), 0.35, "Robot walked instead of pointing")
            self.assertLess(abs(math.degrees(wrap(yaw1 - yaw0))), 8.0, "Robot did not turn back to the person")
            self.assertIsNone(rt.patrol.route_plan)
            self.assertIsNone(rt.patrol.destination)
        finally:
            rt.close()

    def test_bow_after_trip_to_meeting_room_2_holds_position(self):
        # Regression (log 20261210_140240): after stepping aside and turning at Phong_Hop_2 the RL robot
        # tipped into walking during the bow and slid ~0.7 m / turned ~25 deg. The bow now holds its pose.
        from controllers.arrival_greeting import wrap
        from navigation.local_planner import pose
        rt =MujocoRuntime(agent_bridge=False, enable_perception=True, hands="inspire")
        try:
            for _ in range(50):
                rt.step_once()
            rt.patrol.set_speed(0.6)
            rt.patrol.navigate_to_location("Phong_Hop_2")
            p_bow = yaw_bow = None
            max_drift = max_turn = 0.0
            seen = False
            for _ in range(int(120 / rt.control_dt)):
                rt.step_once()
                st = rt.last_state
                seen = seen or rt.greeting.active
                if rt.greeting.phase == "BOW_AND_INVITE":
                    x, y, yaw = pose(st)
                    if p_bow is None:
                        p_bow, yaw_bow = (x, y), yaw
                    max_drift = max(max_drift, math.dist(p_bow, (x, y)))
                    max_turn = max(max_turn, abs(wrap(yaw - yaw_bow)))
                if seen and not rt.greeting.active:
                    break
            self.assertIsNotNone(p_bow, "Greeting never reached the bow")
            self.assertIsNone(rt.fault)
            self.assertFalse(rt.greeting.active)
            self.assertLess(max_drift, 0.08, f"Robot slid during the bow: {max_drift:.3f} m")
            self.assertLess(math.degrees(max_turn), 8.0, f"Robot turned during the bow: {math.degrees(max_turn):.0f} deg")
        finally:
            rt.close()

    def test_bow_hold_command_only_for_rl(self):
        from controllers.arrival_greeting import ArrivalGreeting
        policy = types.SimpleNamespace(uses_gesture_mask=True)
        state = {"base_position_m": [1.0, 2.0, 0.78], "base_orientation_wxyz": [1.0, 0.0, 0.0, 0.0]}
        rt = types.SimpleNamespace(policy=policy, last_state=state, hands="inspire")
        g = ArrivalGreeting(rt)
        self.assertEqual(g._bow_hold_command(1.0, 2.0, 0.0), [0.0, 0.0, 0.0])     # anchors here
        vx, vy, wz = g._bow_hold_command(1.1, 2.0, 0.05)                           # slid forward, turned left
        self.assertLess(vx, 0.0)
        self.assertLess(wz, 0.0)
        vx, vy, wz = g._bow_hold_command(5.0, 2.0, 0.0)                            # far: clamped
        self.assertGreaterEqual(vx, -0.3)
        policy.uses_gesture_mask = False                                            # SONIC: never commands
        self.assertEqual(g._bow_hold_command(1.1, 2.0, 0.05), [0.0, 0.0, 0.0])
        g.cancel()
        self.assertIsNone(g.bow_anchor)

    def test_semantic_zone_outside_door_vs_inside_and_no_greet_for_debug(self):
        from agent.tools import RobotTools
        rt = MujocoRuntime(agent_bridge=True, bridge_port=0)
        port = rt.agent_session.bridge.port
        base = f"http://127.0.0.1:{port}"
        try:
            # Verify auto-discovered doors for all 5 meeting rooms + Debug + Cafe + Work
            zm = rt.patrol.zone_map
            for i in range(1, 6):
                self.assertTrue(zm.doorways.get(f"Phong_Hop_{i}"), f"Missing auto door for Phong_Hop_{i}")
            out_dbg = zm.resolve_goal("Phong_Debug", "outside_door", (10.6, 1.4))
            ins_dbg = zm.resolve_goal("Phong_Debug", "inside", (10.6, 1.4))
            self.assertGreater(out_dbg["position"][0], 10.0)   # Outside in green corridor (yellow circle!)
            self.assertLess(ins_dbg["position"][0], 9.2)       # Inside Debug room
            self.assertFalse(out_dbg["greet_on_arrival"])

            # Send LLM tool call: stand OUTSIDE Debug door -> must walk to outside door (~10.65, 3.52) and NOT greet/bow
            tools = RobotTools({"robot_bridge_url": base, "http_timeout_seconds": 3})
            st0 = tools.read("/status")
            r = tools.call("navigate_to_location", {"location_id": "Phong_Debug", "placement": "outside_door"}, st0["motion_token"], "zone-dbg-1")
            self.assertEqual(r["status"], "QUEUED")
            for _ in range(150):
                rt.step_once()
                if rt.agent_session.pending:
                    time.sleep(0.002)
            # Target goal must be outside Debug (x > 10.0), NOT inside Debug!
            self.assertIsNotNone(rt.patrol.route_plan)
            goal_xy = rt.patrol.route_plan["path"][-1]
            self.assertGreater(goal_xy[0], 10.0, f"Expected outside_door goal x>10.0, got {goal_xy}")
            self.assertFalse(rt.greeting.active)
        finally:
            rt.close()


class RealtimePacerTest(unittest.TestCase):
    """The viewer loop keeps real time on average: a slow step (lidar + camera scan, ~0.1 s) is
    made up by the next steps. Sleeping "20 ms minus this step" ran the simulation at ~0.8x."""

    def run_steps(self, costs, max_lag_s=0.25):
        clock = [0.0]
        pacer = RealtimePacer(0.02, max_lag_s=max_lag_s, clock=lambda: clock[0],
                              sleep=lambda s: clock.__setitem__(0, clock[0] + s))
        pacer.reset()
        for cost in costs:
            clock[0] += cost               # the step itself
            pacer.wait()
        return clock[0]

    def test_slow_steps_are_made_up(self):
        costs = ([0.1] + [0.004] * 10) * 20           # scan every 11 steps, cheap steps between
        self.assertAlmostEqual(self.run_steps(costs), 0.02 * len(costs), places=6)

    def test_fast_steps_wait_for_real_time(self):
        self.assertAlmostEqual(self.run_steps([0.001] * 50), 1.0, places=6)

    def test_slack_tells_the_viewer_loop_whether_it_is_on_time(self):
        clock = [0.0]
        pacer = RealtimePacer(0.02, clock=lambda: clock[0], sleep=lambda s: clock.__setitem__(0, clock[0] + s))
        pacer.reset()
        clock[0] += 0.004                                  # a cheap step: time left to refresh the viewer
        self.assertAlmostEqual(pacer.slack(), 0.016)
        pacer.wait()
        clock[0] += 0.06                                   # a scan step: behind, skip the refresh
        self.assertLess(pacer.slack(), 0.0)

    def test_too_far_behind_is_dropped_not_raced(self):
        wall = self.run_steps([1.0] + [0.001] * 10)    # e.g. a debugger pause
        self.assertAlmostEqual(wall, 1.0 + 0.02 * 10, places=6)    # then back to 20 ms steps


@unittest.skipUnless(os.name == "nt", "Windows key polling")
class WindowsKeyPollTest(unittest.TestCase):
    """The live key poll reads the foreground title with InternalGetWindowText. GetWindowTextW
    sends WM_GETTEXT to our own MuJoCo viewer window and waited ~150 ms per control step for its
    render thread: with the viewer focused the simulation ran at ~0.1x real time."""

    def poll(self, title, held=()):
        def internal_text(hwnd, buf, size):
            buf.value = title
            return len(title)

        def blocking_text(*_):
            raise AssertionError("GetWindowTextW blocks on our own viewer window")

        user32 = types.SimpleNamespace(
            GetForegroundWindow=lambda: 42,
            InternalGetWindowText=internal_text,
            GetWindowTextW=blocking_text,
            GetAsyncKeyState=lambda vk: 0x8000 if vk in held else 0,
        )
        with mock.patch.object(runtime_module.ctypes, "windll", types.SimpleNamespace(user32=user32)):
            return runtime_module._poll_windows_drive_keys(0.35, 0.25, 0.2, 0.45)

    def test_viewer_focused_keys_drive_without_get_window_text(self):
        self.assertEqual(self.poll("MuJoCo : g1_office", held=(0x57,)), (0.35, 0.0, 0.0))   # W
        self.assertEqual(self.poll("MuJoCo : g1_office", held=(0x25,)), (0.0, 0.0, 0.45))   # Left
        self.assertIsNone(self.poll("MuJoCo : g1_office"))

    def test_other_window_focused_is_ignored(self):
        self.assertIsNone(self.poll("Visual Studio Code", held=(0x57,)))


if __name__ == "__main__":
    unittest.main()
