"""End-to-end verification of MuJoCo Unitree G1 runtime + MultiRouteController + Agent Bridge."""
import copy
import math
import time
import unittest
import requests

from controllers.mujoco_runtime import MujocoRuntime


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


if __name__ == "__main__":
    unittest.main()
