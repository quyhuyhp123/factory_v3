"""Bringing the water bottle to another desk (controllers/fetch_task.py) and the fetch_object agent tool.

Fast checks: the refusals (RL, unknown object / destination), STOP ends a fetch, the place spots stand on the
desk tops and the stances put them inside the reach window, the navigation monitor at a desk, the approach
stopping early by SONIC's walking lead, the carry gesture, drop detection and the noslip solver only while
carrying, no bow / wave / pointing with a busy hand, the agent tool (offered only with manipulation enabled,
bridge schema, dispatch, result, stop).
Closed loop (needs the SONIC ONNX models): from the aisle, fetch the bottle from anh Phong's desk to anh Vũ's.
"""
import json
import math
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

import mujoco
import numpy as np

from agent import tools as agent_tools
from agent.event_watcher import EventWatcher
from agent.robot_bridge import RobotBridge
from controllers import bottle_grasp as G
from controllers import fetch_task as F
from controllers import mujoco_runtime as runtime_module
from controllers import sonic_locomotion as S
from controllers.manipulation_objects import load_config
from controllers.mujoco_runtime import MujocoRuntime
from navigation.safety_supervisor import SafetySupervisor

CFG = load_config()
BOTTLE = next(o for o in CFG["objects"] if o["kind"] == "bottle")
MODELS = all((S.MODEL_DIR / n).exists() for n in ("model_encoder.onnx", "model_decoder.onnx", "planner_sonic.onnx"))


def bottle_runtime(**kwargs):
    with mock.patch.object(runtime_module, "enabled_objects", lambda: list(CFG["objects"])):
        return MujocoRuntime(agent_bridge=False, hands="inspire", **kwargs)


class FetchRefusalTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rt = bottle_runtime()

    @classmethod
    def tearDownClass(cls):
        cls.rt.close()

    def setUp(self):
        self.rt.reset_robot()

    def test_rl_never_fetches(self):
        self.assertEqual(self.rt.policy.active_name, "rl")
        self.assertIn("SONIC", self.rt.fetch.start(BOTTLE["id"], "Ban_Anh_Vu"))
        self.assertFalse(self.rt.fetch.active)

    def test_unknown_object_or_destination(self):
        with mock.patch.object(self.rt.grasp, "can_start", return_value=None):
            self.assertIn("Không có đồ vật", self.rt.fetch.start("ly_ca_phe", "Ban_Anh_Vu"))
            self.assertIn("Chưa có chỗ đặt đồ", self.rt.fetch.start(BOTTLE["id"], "Phong_Hop_1"))
        self.assertFalse(self.rt.fetch.active)

    def test_stop_ends_a_fetch(self):
        for _ in range(50):
            self.rt.step_once()
        with mock.patch.object(self.rt.grasp, "can_start", return_value=None):
            self.assertIsNone(self.rt.fetch.start(BOTTLE["id"], "Ban_Anh_Vu"))
        self.assertEqual(self.rt.fetch.phase, "GO_PICK")
        self.assertIn("mang đồ", self.rt.policy.switch_blocker())
        self.rt.keys.stop("test")
        self.rt.fetch.step(self.rt.control_dt)
        self.assertFalse(self.rt.fetch.active)
        ok, message = self.rt.fetch.result
        self.assertFalse(ok)
        self.assertIn("STOP", message)


class PlaceSpotTest(unittest.TestCase):
    def test_spots_stand_on_desk_tops_clear_of_the_monitors(self):
        rt = bottle_runtime()
        try:
            m, d = rt.model, rt.data
            mujoco.mj_forward(m, d)
            tops = [g for g in range(m.ngeom) if m.geom_contype[g] == 2 and m.geom_bodyid[g] == 0]
            spots = F.place_spots()
            self.assertEqual(set(spots), {"Ban_Anh_Phong", "Ban_Anh_Vu", "Ban_Anh_Khoi"})
            r = BOTTLE["radius_m"]
            for name, spot in spots.items():
                on = []
                for g in tops:
                    local = d.geom_xmat[g].reshape(3, 3).T @ (spot - d.geom_xpos[g])
                    h = m.geom_size[g]
                    if abs(local[0]) <= h[0] - r and abs(local[1]) <= h[1] - r:
                        on.append(d.geom_xpos[g][2] + h[2])
                self.assertEqual(len(on), 1, name)
                self.assertAlmostEqual(on[0], spot[2], delta=0.002, msg=name)
                for g in range(m.ngeom):                  # the monitor above the desk (box, z ~1.08)
                    if m.geom_bodyid[g] == 0 and 1.0 < d.geom_xpos[g][2] < 1.2 and np.linalg.norm(d.geom_xpos[g][:2] - spot[:2]) < 0.6:
                        local = d.geom_xmat[g].reshape(3, 3).T @ (spot - d.geom_xpos[g])
                        gap = max(abs(local[0]) - m.geom_size[g][0], abs(local[1]) - m.geom_size[g][1])
                        self.assertGreater(gap, r + 0.04, name)
            self.assertTrue(np.allclose(spots["Ban_Anh_Phong"][:2], BOTTLE["position_m"]))
        finally:
            rt.close()

    def test_stance_puts_the_object_mid_reach(self):
        rt = mock.Mock()
        rt.patrol.resolve_semantic_goal.return_value = ((-8.2, 12.46), math.pi, "Bàn anh Vũ", "outside_door")
        task = F.FetchTask(rt)
        spot = F.place_spots()["Ban_Anh_Vu"]
        x, y, yaw = task._stance(spot, "Ban_Anh_Vu")
        self.assertAlmostEqual(yaw, math.pi)
        c, s = math.cos(yaw), math.sin(yaw)
        fwd = c * (spot[0] - x) + s * (spot[1] - y)
        left = -s * (spot[0] - x) + c * (spot[1] - y)
        self.assertAlmostEqual(fwd, F.STANCE_FWD_M)
        self.assertAlmostEqual(-left, F.STANCE_RIGHT_M)
        self.assertTrue(G.REACH_FWD_M[0] + F.ACCEPT[0] <= fwd <= G.REACH_FWD_M[1] - F.ACCEPT[0])
        self.assertTrue(G.REACH_RIGHT_M[0] + F.ACCEPT[1] <= -left <= G.REACH_RIGHT_M[1] - F.ACCEPT[1] + 0.02)
        px, py, pyaw = task._behind((x, y, yaw), F.PRE_STANCE_M)
        self.assertAlmostEqual(math.hypot(px - x, py - y), F.PRE_STANCE_M)
        self.assertGreater(px, x)                         # behind = away from the desk (it faces -x)


class DeskMonitorTest(unittest.TestCase):
    def test_vitals_only_the_robot_itself(self):
        sup = SafetySupervisor({"max_obstacle_age_seconds": 1.0, "max_tilt_deg": 30.0}, {"validated": True})
        state = dict(base_position_m=[-8.6, 16.8, 0.78], base_orientation_wxyz=[1.0, 0.0, 0.0, 0.0],
                     base_linear_velocity_world_m_s=[0.0, 0.0, 0.0], base_angular_velocity_world_rad_s=[0.0, 0.0, 0.0])
        self.assertEqual(sup.vitals(state, 0.1), (None, ""))
        self.assertEqual(sup.vitals(dict(state, base_position_m=[-8.6, 16.8, 0.3]), 0.1)[1], "Robot unstable/fallen")
        self.assertEqual(sup.vitals(state, 5.0)[0], "FAULT")

    def test_at_desk_only_while_working_there(self):
        task = F.FetchTask(mock.Mock())
        self.assertFalse(task.at_desk)
        for phase in ("GO_PICK", "GO_PLACE"):
            task.phase = phase
            self.assertFalse(task.at_desk)
        for phase in F.AT_DESK:
            task.phase = phase
            self.assertTrue(task.at_desk)


class ApproachTest(unittest.TestCase):
    def test_stops_early_by_the_walking_lead(self):
        rt = mock.Mock()
        task = F.FetchTask(rt)
        goal = (0.06, 0.0, 0.0)                           # 6 cm ahead: outside TOL standing still
        with mock.patch.object(task, "_pose", return_value=(0.0, 0.0, 0.0)):
            rt.policy.stop_lead_s = 0.4
            self.assertFalse(task._drive(goal, F.TOL)[1])
            task._v = np.array([0.20, 0.0])               # walking at 0.2 m/s it coasts the rest
            self.assertEqual(task._drive(goal, F.TOL), ([0.0, 0.0, 0.0], True))
            rt.policy.stop_lead_s = 0.0                   # a policy that stops at once (RL): walk on
            self.assertFalse(task._drive(goal, F.TOL)[1])

    def test_carrying_walks_and_turns_slower_until_done(self):
        rt = mock.Mock()
        rt.patrol.config = {"local": {"max_speed_m_s": 0.6}, "turning": {"yaw_rate_rad_s": 0.9}}
        rt.patrol.free_planning = True
        rt.patrol.resolve_semantic_goal.return_value = ((-8.2, 12.8), math.pi, "Bàn anh Vũ", None)
        task = F.FetchTask(rt)
        task.obj, task.dest, task.dest_name = BOTTLE, "Ban_Anh_Vu", "Bàn anh Vũ"
        task.spot = F.place_spots()["Ban_Anh_Vu"]
        task._enter("GO_PLACE")
        self.assertEqual(rt.patrol.config["local"]["max_speed_m_s"], F.CARRY_SPEED_M_S)
        self.assertEqual(rt.patrol.config["turning"]["yaw_rate_rad_s"], F.CARRY_YAW_RATE_RAD_S)
        rt.patrol.navigate_to_point.assert_called_once()
        task._finish(False, "test")
        self.assertEqual(rt.patrol.config, {"local": {"max_speed_m_s": 0.6}, "turning": {"yaw_rate_rad_s": 0.9}})


class CarryTest(unittest.TestCase):
    def grasp(self):
        rt = mock.Mock()
        rt.fault = None
        g = G.BottleGrasp(rt)
        g.holding, g.obj = BOTTLE, BOTTLE
        return g

    def test_carry_gesture_holds_the_arm_with_its_bias(self):
        g = self.grasp()
        g.carry_targets = {"right_elbow_joint": 0.5, "right_shoulder_pitch_joint": -0.4}
        g._carry_bias = {"right_elbow_joint": 0.1, "right_shoulder_pitch_joint": -0.2}
        self.assertEqual(g.carry_gesture(), {"right_elbow_joint": 0.6, "right_shoulder_pitch_joint": -0.6000000000000001})
        g.leg = {"name": "MOVE"}                         # placing: the arm is in teleop again
        self.assertIsNone(g.carry_gesture())
        g.leg, g.holding = None, None
        self.assertIsNone(g.carry_gesture())

    def test_a_dropped_bottle_is_noticed(self):
        g = self.grasp()
        with mock.patch.object(g, "_in_hand", return_value=False), mock.patch.object(g, "_set_fingers"):
            for _ in range(int(G.DROP_S / 0.02) - 2):
                self.assertIsNone(g.step(0.02))
            self.assertIs(g.holding, BOTTLE)
            for _ in range(3):
                g.step(0.02)
        self.assertIsNone(g.holding)
        self.assertFalse(g.result[0])
        self.assertIn("rơi", g.result[1])

    def test_noslip_only_while_in_the_hand(self):
        g = self.grasp()
        g.runtime.model.opt.noslip_iterations = 0
        with mock.patch.object(g, "_contact_geoms", return_value=([], [])):
            g._carried(True)
            self.assertEqual(g.runtime.model.opt.noslip_iterations, G.NOSLIP_ITERATIONS)
            g._carried(False)
            self.assertEqual(g.runtime.model.opt.noslip_iterations, 0)
            g._carried(True)
            g.cancel()
            self.assertEqual(g.runtime.model.opt.noslip_iterations, 0)

    def test_no_gestures_with_a_busy_hand(self):
        from controllers.arrival_greeting import ArrivalGreeting
        rt = mock.Mock()
        rt.grasp.active = False
        rt.grasp.holding = BOTTLE
        greeting = ArrivalGreeting(rt)
        greeting.start("Phòng họp 1")
        greeting.bow_greet()
        greeting.point_toward(0.0, "Thang máy")
        self.assertFalse(greeting.active)
        self.assertIn("cầm đồ", rt.status_message)


class AgentToolTest(unittest.TestCase):
    def test_tool_offered_only_with_manipulation_enabled(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = dict(CFG, enabled=True)
            (Path(tmp) / "manipulation.json").write_text(json.dumps(cfg), encoding="utf-8")
            with mock.patch.object(agent_tools, "CONFIGS", Path(tmp)):
                self.assertEqual(agent_tools.manipulation(), ([BOTTLE["id"]], list(CFG["place_spots"])))
                cfg["enabled"] = False
                (Path(tmp) / "manipulation.json").write_text(json.dumps(cfg), encoding="utf-8")
                self.assertEqual(agent_tools.manipulation(), ([], []))
        self.assertEqual("fetch_object" in agent_tools.FIELDS, bool(CFG.get("enabled")))
        self.assertIn("fetch_object", agent_tools.MOTION_TOOLS)

    def test_bridge_schema(self):
        bridge = RobotBridge(EventWatcher(), {"Ban_Anh_Vu": {"available": True}}, 0.22, port=0, capacity=4)
        try:
            ok = bridge.submit(dict(command="fetch_object", params={"object_id": "chai_nuoc", "location_id": "Ban_Anh_Vu"}))
            self.assertEqual(ok["status"], "QUEUED")
            for params in ({"object_id": "chai_nuoc"}, {"object_id": 3, "location_id": "Ban_Anh_Vu"},
                           {"object_id": "chai_nuoc", "location_id": "Ban_Anh_Khoi"}):
                with self.assertRaises(ValueError):
                    bridge.submit(dict(command="fetch_object", params=params))
        finally:
            bridge.close()


class FakeFetch:
    def __init__(self):
        self.active, self.result, self.calls = False, None, []

    def start(self, object_id, destination):
        self.calls.append(("start", object_id, destination))
        self.active = True
        return None

    def cancel(self, reason):
        self.calls.append(("cancel", reason))
        self.active, self.result = False, (False, f"Dừng mang đồ: {reason}")


class FetchDispatchTest(unittest.TestCase):
    """The agent session runs fetch_object through runtime.fetch and reports its end."""

    def setUp(self):
        try:
            import test_semantic_navigation as semantic        # discover -s tests
        except ImportError:
            from tests import test_semantic_navigation as semantic
        from agent.runtime_session import AgentSession
        semantic.SemanticNavigationTests.setUpClass()
        n = semantic.SemanticNavigationTests().controller()
        n.speed_limit = .22
        n.runtime.last_state = n.state
        n.reason = "Ready"
        n.runtime.fetch = self.fetch = FakeFetch()
        self.n = n
        self.session = AgentSession(n, "127.0.0.1", 0)
        self.addCleanup(self.session.close)

    def send(self, kind, **params):
        return self.session.bridge.submit(dict(command=kind, params=params))["command_id"]

    def pump(self):
        for _ in range(20):
            self.session.before()
            self.session.publish()
            time.sleep(.002)

    def statuses(self, cid):
        return [e["metadata"]["status"] for e in self.session.watcher.get_events_since(0)["events"]
                if e["metadata"].get("command_id") == cid]

    def test_fetch_runs_and_reports_its_end(self):
        cid = self.send("fetch_object", object_id="chai_nuoc", location_id="Ban_Anh_Vu")
        self.pump()
        self.assertEqual(self.fetch.calls, [("start", "chai_nuoc", "Ban_Anh_Vu")])
        self.assertEqual(self.statuses(cid), ["EXECUTING"])
        busy = self.send("navigate_to", location_id="Phong_Hop_1")      # no other motion meanwhile
        self.pump()
        self.assertIn("REJECTED", self.statuses(busy))
        self.fetch.active, self.fetch.result = False, (True, "Đã mang Chai nước tới Bàn anh Vũ.")
        self.pump()
        self.assertEqual(self.statuses(cid), ["EXECUTING", "COMPLETED"])

    def test_stop_cancels_the_fetch(self):
        cid = self.send("fetch_object", object_id="chai_nuoc", location_id="Ban_Anh_Vu")
        self.pump()
        self.send("stop")
        self.pump()
        self.assertEqual(self.fetch.calls[-1], ("cancel", "Agent stop"))
        self.assertEqual(self.statuses(cid), ["EXECUTING", "CANCELLED"])


@unittest.skipUnless(MODELS, "SONIC ONNX models not downloaded")
class FetchChainTest(unittest.TestCase):
    def test_bottle_from_phong_to_vu(self):
        rt = bottle_runtime(enable_perception=True)
        m, d = rt.model, rt.data
        try:
            d.qpos[0:2] = [-7.7, 14.6]
            d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
            mujoco.mj_forward(m, d)
            rt.policy.reset()
            for _ in range(100):
                rt.step_once()
            rt.policy.sonic_options = {"synchronous": True, "latency_frames": 4}
            rt.select_controller("sonic")
            for _ in range(150):
                rt.step_once()
            spot = F.place_spots()["Ban_Anh_Vu"]
            self.assertIsNone(rt.fetch.start(BOTTLE["id"], "Ban_Anh_Vu"))
            phases = []
            for _ in range(int(300 / rt.control_dt)):
                rt.step_once()
                self.assertIsNone(rt.fault)
                if rt.fetch.phase and (not phases or phases[-1] != rt.fetch.phase):
                    phases.append(rt.fetch.phase)
                if not rt.fetch.active:
                    break
            for _ in range(100):
                rt.step_once()
            self.assertEqual(rt.fetch.result, (True, "Đã mang Chai nước tới Bàn anh Vũ."), phases)
            self.assertEqual(phases, ["GO_PICK", "APPROACH_PICK", "PICK", "BACK_OFF", "GO_PLACE", "APPROACH_PLACE",
                                      "PLACE", "LEAVE"])
            base, tilt = rt.grasp.object_pose(BOTTLE)
            self.assertLess(tilt, 5.0)
            self.assertLess(float(np.linalg.norm(base[:2] - spot[:2])), 0.05)
            self.assertAlmostEqual(float(base[2]), float(spot[2]), delta=0.01)
            self.assertIsNone(rt.grasp.holding)
            self.assertFalse(rt.policy.teleop_active)
        finally:
            rt.close()
