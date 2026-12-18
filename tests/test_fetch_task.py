"""Bringing the water bottle to another desk (controllers/fetch_task.py) and the fetch_object agent tool.

Fast checks: the refusals (RL, unknown object / destination), STOP ends a fetch, the place spots stand on the
desk tops and the stances put them inside the reach window, the navigation monitor at a desk, the approach
stopping early by SONIC's walking lead, the carry gesture, drop detection and the noslip solver only while
carrying, no bow / wave / pointing with a busy hand, the agent tool (offered only with manipulation enabled,
bridge schema, dispatch, result, stop); delivering to a person (deliver_object / deliver_object_to_point: any
location or map point, the arm held out there, nothing put down), handover_object, and the simulation taking a
handed-over bottle out of the office until the control panel puts it on a desk again.
Closed loop (needs the SONIC ONNX models): from the aisle, fetch the bottle from anh Phong's desk to anh Vũ's.
"""
import contextlib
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
from controllers.manipulation_objects import DELIVER_HERE
from controllers import bottle_grasp as G
from controllers.sonic_bottle_grasp import SonicBottleGrasp
from controllers import fetch_task as F
from controllers import mujoco_runtime as runtime_module
from controllers import sonic_locomotion as S
from controllers.manipulation_objects import load_config
from controllers.mujoco_runtime import MujocoRuntime
from navigation.safety_supervisor import SafetySupervisor

CFG = load_config()
BOTTLE = next(o for o in CFG["objects"] if o["kind"] == "bottle")


@contextlib.contextmanager
def manipulation_config(enabled):
    """agent.tools reads configs/manipulation.json from a temporary folder (yields write(flag) to switch the
    water bottle); afterwards the tools follow the real file again."""
    try:
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(agent_tools, "CONFIGS", Path(tmp)):
            path = Path(tmp) / "manipulation.json"

            def write(flag):
                path.write_text(json.dumps(dict(CFG, enabled=flag)), encoding="utf-8")
            write(enabled)
            yield write
    finally:
        agent_tools.refresh_manipulation()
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

    def test_fetch_uses_the_active_controllers_grasp(self):
        for _ in range(50):
            self.rt.step_once()
        self.assertEqual(self.rt.policy.active_name, "rl")
        self.assertIs(self.rt.grasp, self.rt.grasps["rl"])
        with mock.patch.object(self.rt.grasps["sonic"], "can_start", return_value="not this one"):
            self.assertIsNone(self.rt.fetch.start(BOTTLE["id"], "Ban_Anh_Vu"))
        self.assertEqual(self.rt.fetch.phase, "GO_PICK")
        self.rt.fetch.cancel("test")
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

    def test_picks_up_where_the_bottle_stands_now(self):
        # Put on anh Vũ's desk from the control panel (or brought there by an earlier fetch): fetching goes there,
        # and fetching it to that same desk is refused.
        for _ in range(50):
            self.rt.step_once()
        try:
            self.rt.place_object(BOTTLE["id"], *CFG["place_spots"]["Ban_Anh_Vu"]["position_m"])
            self.assertEqual(self.rt.object_location(BOTTLE), "Ban_Anh_Vu")
            with mock.patch.object(self.rt.grasp, "can_start", return_value=None):
                self.assertIn("đã ở", self.rt.fetch.start(BOTTLE["id"], "Ban_Anh_Vu"))
                self.assertFalse(self.rt.fetch.active)
                self.assertIsNone(self.rt.fetch.start(BOTTLE["id"], "Ban_Anh_Phong"))
            self.assertEqual((self.rt.fetch.phase, self.rt.fetch._nav_loc), ("GO_PICK", "Ban_Anh_Vu"))
            self.rt.fetch.cancel("test")
            self.assertFalse(self.rt.fetch.active)
        finally:
            self.rt._placed.clear()
        self.rt.reset_robot()
        self.assertEqual(self.rt.object_location(BOTTLE), BOTTLE["location_id"])
        with mock.patch.object(self.rt.grasp, "can_start", return_value=None):
            self.assertIn("đã ở", self.rt.fetch.start(BOTTLE["id"], "Ban_Anh_Phong"))

    def test_back_home_the_desk_it_is_expected_on_and_a_fallen_bottle(self):
        rt, fetch = self.rt, self.rt.fetch
        for _ in range(50):
            rt.step_once()
        home = (BOTTLE["location_id"], np.array([*BOTTLE["position_m"], BOTTLE["surface_z_m"]]))
        loc, pos = rt.object_home(BOTTLE)
        self.assertEqual(loc, home[0])
        np.testing.assert_allclose(pos, home[1])
        try:
            with mock.patch.object(rt.grasp, "can_start", return_value=None):
                # Already at home: picked up and put back right there.
                self.assertIsNone(fetch.start(BOTTLE["id"], F.RETURN_HOME))
                self.assertEqual((fetch.dest, fetch.phase), (home[0], "GO_PICK"))
                np.testing.assert_allclose(fetch.spot, home[1])
                fetch.cancel("test")
                # Expected on another desk than the one it stands on.
                reason = fetch.start(BOTTLE["id"], "Ban_Anh_Vu", source="Ban_Anh_Khoi")
                self.assertIn("đang ở Bàn anh Phong", reason)
                self.assertIn("không ở Bàn anh Khôi", reason)
                self.assertIsNone(fetch.start(BOTTLE["id"], "Ban_Anh_Vu", source="Ban_Anh_Phong"))
                fetch.cancel("test")
                # Put elsewhere from the control panel: that is its own place now.
                rt.place_object(BOTTLE["id"], *CFG["place_spots"]["Ban_Anh_Khoi"]["position_m"])
                self.assertEqual(rt.object_home(BOTTLE)[0], "Ban_Anh_Khoi")
                rt._set_object_pose(BOTTLE, -5.0, 5.0, 0.0)                  # on the floor
                self.assertIn("không đứng trên bàn nào", fetch.start(BOTTLE["id"], F.RETURN_HOME))
            self.assertFalse(fetch.active)
        finally:
            rt._placed.clear()
            rt.reset_robot()

    def test_arm_lowered_for_the_trip_and_raised_at_the_desk(self):
        # Phase order around the trip, the arm steps standing still (BottleGrasp mocked).
        rt = mock.Mock()
        rt.fault = None
        rt.keys.stop_generation = 0
        rt.patrol.free_planning = True
        rt.patrol.config = {"local": {"max_speed_m_s": 0.6}}
        rt.patrol.resolve_semantic_goal.return_value = ((-8.2, 12.8), math.pi, "Bàn anh Vũ", None)
        rt.grasp.holding, rt.grasp.active, rt.grasp.arm_moving = BOTTLE, False, False
        rt.grasp.set_carry_pose.return_value = None
        task = F.FetchTask(rt)
        task.obj, task.dest, task.dest_name, task._stop_gen = BOTTLE, "Ban_Anh_Vu", "Bàn anh Vũ", 0
        task.spot = F.place_spots()["Ban_Anh_Vu"]
        far, near = (-8.4, 16.98, math.pi), task._behind(task._stance(task.spot, "Ban_Anh_Vu"), F.PRE_STANCE_M)
        with mock.patch.object(task, "_pose", return_value=far):
            task._after_back_off()
        self.assertEqual(task.phase, "LOWER_ARM")
        rt.grasp.set_carry_pose.assert_called_with("walk")
        rt.grasp.arm_moving = True
        self.assertEqual(task.step(0.02), [0.0, 0.0, 0.0])                  # stands while the arm moves
        self.assertEqual(task.phase, "LOWER_ARM")
        rt.grasp.arm_moving = False
        rt.last_state = {"base_linear_velocity_world_m_s": (0.0, 0.0, 0.0)}
        for _ in range(int(F.SETTLE_S / 0.02) + 2):                         # settles, then navigation
            if task.phase != "LOWER_ARM":
                break
            task.step(0.02)
        self.assertEqual(task.phase, "GO_PLACE")
        rt.patrol.scheduler.state, rt.patrol.destination = "ARRIVED", "Ban_Anh_Vu"
        task.t = 2.0
        task.step(0.02)
        self.assertEqual(task.phase, "RAISE_ARM")
        rt.grasp.set_carry_pose.assert_called_with("desk")
        self.assertEqual(task.phase_label, "Nâng tay lên để đặt")
        rt.grasp.arm_moving = True
        task.t = F.ARM_TIMEOUT_S + 0.1
        task.step(0.02)
        self.assertFalse(task.active)
        self.assertIn("Quá thời gian nâng tay", task.result[1])
        # Putting it back where it was picked up: no trip, the arm stays up.
        with mock.patch.object(task, "_pose", return_value=near):
            task._after_back_off()
        self.assertEqual(task.phase, "GO_PLACE")
        task._finish(False, "test")
        # The arm cannot come back up: the fetch ends there (it never steps up to the desk with it low).
        rt.grasp.set_carry_pose.return_value = "Tay không cầm gì."
        task._enter("RAISE_ARM")
        self.assertEqual(task.result, (False, "Tay không cầm gì."))

    def test_delivery_targets(self):
        rt, fetch = self.rt, self.rt.fetch
        for _ in range(50):
            rt.step_once()
        with mock.patch.object(rt.grasp, "can_start", return_value=None):
            self.assertIn("Không có địa điểm", fetch.start(BOTTLE["id"], deliver={"location_id": "Cho_Khac"}))
            self.assertIn("deliver", fetch.start(BOTTLE["id"], "Khu_Vuc_Cafe"))   # no desk: the hint
            self.assertFalse(fetch.active)
            # Any semantic location, the bottle on anh Phong's desk: picked up there first.
            self.assertIsNone(fetch.start(BOTTLE["id"], deliver={"location_id": "Khu_Vuc_Cafe", "placement": "inside"}))
            self.assertEqual((fetch.phase, fetch._nav_loc, fetch.dest, fetch._trip),
                             ("GO_PICK", BOTTLE["location_id"], "Khu_Vuc_Cafe", "GO_DELIVER"))
            self.assertEqual(fetch.deliver, ("location", "Khu_Vuc_Cafe", "inside"))
            self.assertEqual(fetch.dest_name, fetch._location("Khu_Vuc_Cafe")[2])
            fetch.cancel("test")
            # A map point.
            self.assertTrue(rt.patrol.free_planning)
            self.assertIsNone(fetch.start(BOTTLE["id"], deliver={"point": (2.0, 3.25)}))
            self.assertEqual((fetch.dest, fetch.dest_name, fetch.deliver),
                             ("Diem (2.0, 3.2)", "điểm (2.0, 3.2)", ("point", 2.0, 3.25)))
            fetch.cancel("test")
            self.assertIn("không hợp lệ", fetch.start(BOTTLE["id"], deliver={"point": (float("nan"), 1.0)}))
        self.assertFalse(fetch.active)

    def test_a_handed_over_bottle_is_gone_until_put_back(self):
        rt, fetch = self.rt, self.rt.fetch
        for _ in range(20):
            rt.step_once()
        try:
            rt.on_object_given(BOTTLE)
            self.assertEqual(fetch.result, (True, "Đã đưa Chai nước cho người nhận."))
            self.assertTrue(rt.object_handed_over(BOTTLE))
            self.assertIsNone(rt.object_location(BOTTLE))
            info = rt.object_info()[0]
            self.assertEqual((info["where"], info["given"]), ("đã đưa cho người nhận", True))
            with mock.patch.object(rt.grasp, "can_start", return_value=None):
                for kwargs in ({"destination": "Ban_Anh_Vu"}, {"deliver": {"location_id": "Thang_May"}}):
                    self.assertIn("đã đưa cho người nhận", fetch.start(BOTTLE["id"], **kwargs))
            self.assertEqual(rt.operator_settings()["given"], [BOTTLE["id"]])
            for _ in range(20):                                    # parked: stays out there
                rt.step_once()
            self.assertLess(float(np.linalg.norm(rt.grasp.object_pose(BOTTLE)[0][:2] - runtime_module.GIVEN_PARK_XY)), 0.05)
            # Put on a desk from the control panel: back in the office, fetched as before.
            rt.place_object(BOTTLE["id"], *CFG["place_spots"]["Ban_Anh_Vu"]["position_m"])
            self.assertFalse(rt.object_handed_over(BOTTLE))
            self.assertEqual(rt.object_location(BOTTLE), "Ban_Anh_Vu")
            self.assertEqual(rt.object_info()[0]["given"], False)
            # Handed over again, then the robot reset: back on its desk too.
            rt.on_object_given(BOTTLE)
            rt._placed.clear()
            rt.reset_robot()
            self.assertFalse(rt.object_handed_over(BOTTLE))
            self.assertEqual(rt.object_location(BOTTLE), BOTTLE["location_id"])
            groups = {int(rt.model.geom_group[g]) for g in range(rt.model.ngeom)}
            self.assertNotIn(runtime_module.HIDDEN_GROUP, groups)
        finally:
            rt._placed.clear()
            rt.reset_robot()

    def test_deliver_holds_it_out_at_the_destination(self):
        # Phase order of a delivery, BottleGrasp mocked: no desk at the end, the arm held out, done still holding.
        rt = mock.Mock()
        rt.fault = None
        rt.keys.stop_generation = 0
        rt.scene_objects = [BOTTLE]
        rt.object_handed_over.return_value = False
        rt.object_location.return_value = BOTTLE["location_id"]
        rt.patrol.free_planning = True
        rt.patrol.config = {"local": {"max_speed_m_s": 0.6}, "turning": {"yaw_rate_rad_s": 0.9}}
        rt.patrol.resolve_semantic_goal.return_value = ((3.0, 20.0), 0.0, "Khu Cafe", None)
        rt.grasp.holding, rt.grasp.active, rt.grasp.arm_moving = None, False, False
        rt.grasp.can_start.return_value = None
        rt.grasp.set_carry_pose.return_value = None
        task = F.FetchTask(rt)
        with mock.patch.object(task, "_enter") as enter:
            self.assertIsNone(task.start(BOTTLE["id"], deliver={"location_id": "Khu_Vuc_Cafe"}))
        enter.assert_called_once_with("GO_PICK")
        self.assertEqual((task.dest, task.dest_name, task._trip), ("Khu_Vuc_Cafe", "Khu Cafe", "GO_DELIVER"))
        rt.grasp.holding = BOTTLE
        task._stop_gen = 0
        with mock.patch.object(task, "_pose", return_value=(3.0, 20.0, 0.0)):          # wherever it backed off to
            task._after_back_off()
        self.assertEqual(task.phase, "LOWER_ARM")
        rt.grasp.set_carry_pose.assert_called_with("walk")
        rt.last_state = {"base_linear_velocity_world_m_s": (0.0, 0.0, 0.0)}
        for _ in range(int(F.SETTLE_S / 0.02) + 2):
            if task.phase != "LOWER_ARM":
                break
            task.step(0.02)
        self.assertEqual(task.phase, "GO_DELIVER")
        self.assertEqual(task.phase_label, "Mang chai tới chỗ người nhận")
        rt.patrol.navigate_to_location.assert_called_with("Khu_Vuc_Cafe", placement=None)
        self.assertEqual(rt.patrol.config["local"]["max_speed_m_s"], F.CARRY_SPEED_M_S)
        self.assertEqual(rt.patrol.config["turning"]["yaw_rate_rad_s"], F.CARRY_YAW_RATE_RAD_S)
        rt.patrol.scheduler.state, rt.patrol.destination = "MOVING_SEGMENT", "Khu_Vuc_Cafe"
        self.assertIsNone(task.step(0.02))                                            # navigation drives
        rt.patrol.scheduler.state = "ARRIVED"
        task.step(0.02)
        self.assertEqual(task.phase, "OFFER")
        rt.grasp.set_carry_pose.assert_called_with("offer")
        self.assertEqual(rt.patrol.config["local"]["max_speed_m_s"], 0.6)              # restored
        self.assertEqual(rt.patrol.config["turning"]["yaw_rate_rad_s"], 0.9)
        rt.grasp.arm_moving = True
        self.assertEqual(task.step(0.02), [0.0, 0.0, 0.0])
        rt.grasp.arm_moving = False
        task.step(0.02)
        self.assertFalse(task.active)
        self.assertEqual(task.result, (True, "Đã mang Chai nước tới Khu Cafe, đang cầm chờ người nhận."))
        # Held out there, carried on to a map point: the arm back to the walk pose first, then the trip.
        rt.grasp.carry_pose_name = "offer"
        with mock.patch.object(task, "_enter") as enter:
            self.assertIsNone(task.start(BOTTLE["id"], deliver={"point": (-2.0, 8.0)}))
        enter.assert_called_once_with("LOWER_ARM")
        task._enter("GO_DELIVER")
        rt.patrol.navigate_to_point.assert_called_with(-2.0, 8.0, label="Diem (-2.0, 8.0)")
        self.assertEqual(task._nav_loc, "Diem (-2.0, 8.0)")
        # The bottle slips out on the way: the delivery ends.
        rt.grasp.holding, rt.grasp.result = None, (False, "Chai rơi khỏi tay.")
        rt.patrol.scheduler.state = "MOVING_SEGMENT"
        task.step(0.02)
        self.assertEqual(task.result, (False, "Dừng mang đồ: Chai rơi khỏi tay."))
        rt.patrol.stop.assert_called()
        # A placement goes along to navigation.
        task.deliver = ("location", "Phong_Hop_2", "inside")
        task._enter("GO_DELIVER")
        rt.patrol.navigate_to_location.assert_called_with("Phong_Hop_2", placement="inside")
        task._finish(False, "test")

    def test_deliver_reply_and_here_target(self):
        rt, fetch = self.rt, self.rt.fetch
        for _ in range(50):
            rt.step_once()
        with mock.patch.object(rt.grasp, "can_start", return_value=None):
            # Not holding: a room's door (inside only when asked), and what the robot says it will do.
            self.assertIsNone(fetch.start(BOTTLE["id"], deliver={"location_id": "Khu_Vuc_Cafe"}))
            self.assertEqual(fetch.deliver, ("location", "Khu_Vuc_Cafe", "outside_door"))
            self.assertEqual(fetch.reply, "Tôi sẽ đến Bàn anh Phong lấy Chai nước rồi mang tới Khu vực Cafe.")
            fetch.cancel("test")
            self.assertIsNone(fetch.start(BOTTLE["id"], deliver={"location_id": "Khu_Vuc_Cafe", "placement": "inside"}))
            self.assertEqual(fetch.deliver, ("location", "Khu_Vuc_Cafe", "inside"))
            fetch.cancel("test")
            # "Mang lại đây": back to where it stands now, facing this way.
            x, y, yaw = fetch._pose()
            self.assertIsNone(fetch.start(BOTTLE["id"], deliver={"location_id": DELIVER_HERE}))
            self.assertEqual((fetch.dest, fetch.dest_name, fetch.deliver, fetch.deliver_yaw),
                             (F.HERE_LABEL, "chỗ nhận lệnh", ("point", x, y), yaw))
            self.assertEqual(fetch.reply, "Tôi sẽ đến Bàn anh Phong lấy Chai nước rồi mang lại đây.")
            fetch.cancel("test")
            # Holding: straight there; "here" it already is.
            try:
                rt.grasp.holding = BOTTLE
                with mock.patch.object(rt.grasp, "set_carry_pose", return_value=None):
                    self.assertIsNone(fetch.start(BOTTLE["id"], deliver={"location_id": "Khu_Vuc_Cafe"}))
                    self.assertEqual(fetch.reply, "OK, tôi sẽ di chuyển đến Khu vực Cafe.")
                    fetch.cancel("test")
                    self.assertIn("ở ngay đây", fetch.start(BOTTLE["id"], deliver={"location_id": DELIVER_HERE}))
                    self.assertFalse(fetch.active)
            finally:
                rt.grasp.holding = None
        # GO_DELIVER arrives at a point "here" with the heading it had.
        m_rt = mock.Mock()
        m_rt.patrol.config = {"local": {"max_speed_m_s": 0.6}, "turning": {"yaw_rate_rad_s": 0.9}}
        task = F.FetchTask(m_rt)
        task.obj, task.dest, task.dest_name = BOTTLE, F.HERE_LABEL, "chỗ nhận lệnh"
        task.deliver, task.deliver_yaw = ("point", 2.0, 3.25), 1.2
        task._enter("GO_DELIVER")
        m_rt.patrol.navigate_to_point.assert_called_with(2.0, 3.25, label=F.HERE_LABEL, yaw=1.2)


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


class LookTest(unittest.TestCase):
    """GO_PICK walks to where the bottle is believed to be, LOOK finds it with the head camera: the stance and
    the pick are for where it was seen (runtime and navigation mocked)."""

    def _task(self, believed, seen):
        rt = mock.Mock()
        rt.fault = None
        rt.keys.stop_generation = 0
        rt.patrol.free_planning = True
        rt.patrol.resolve_semantic_goal.return_value = ((-8.5, 16.8), math.pi, "Bàn anh Phong", None)
        rt.policy.stop_lead_s = 0.0
        rt.last_state = {"base_linear_velocity_world_m_s": (0.0, 0.0, 0.0)}
        rt.object_belief.return_value = (BOTTLE["location_id"], np.array(believed, dtype=float))
        rt.grasp.pick.return_value = None
        rt.locate_object.side_effect = lambda obj, expect=None: (
            None if seen is None else {"base": np.array(seen, dtype=float), "confidence": 0.8, "top_z": seen[2] + 0.205})
        task = F.FetchTask(rt)
        task.obj, task.seen, task._renav, task._stop_gen = BOTTLE, None, 0, 0
        return rt, task

    def _look(self, task, pose):
        with mock.patch.object(task, "_pose", return_value=pose):
            for _ in range(int((F.SETTLE_S + F.LOOK_TIMEOUT_S) / 0.02) + 2):
                if task.phase != "LOOK":
                    break
                task.step(0.02)

    def test_the_stance_and_the_pick_are_for_where_the_camera_saw_it(self):
        believed, seen = (-9.0, 16.98, 0.775), (-9.0, 17.06, 0.777)   # nudged 8 cm since
        rt, task = self._task(believed, seen)
        task._enter("GO_PICK")
        self.assertEqual(task.stance, task._stance(believed, BOTTLE["location_id"]))
        rt.patrol.navigate_to_point.assert_called_once_with(*task._behind(task.stance, F.LOOK_M),
                                                            label=BOTTLE["location_id"])
        rt.patrol.scheduler.state, rt.patrol.destination = "ARRIVED", BOTTLE["location_id"]
        task._nav_seen = True
        task.step(0.02)
        self.assertEqual(task.phase, "LOOK")
        self.assertEqual(task.phase_label, "Tìm chai bằng camera")
        look = task._behind(task.stance, F.LOOK_M)
        with mock.patch.object(task, "_pose", return_value=(look[0] + 0.3, look[1], look[2])):
            self.assertGreater(task.step(0.02)[0], 0.0)                   # navigation stopped short: walks on
        with mock.patch.object(task, "_pose", return_value=look):
            self.assertEqual(task.step(0.02), [0.0, 0.0, 0.0])            # there: standing still while it looks
        rt.locate_object.assert_not_called()                              # not before SETTLE_S
        self._look(task, look)
        self.assertEqual(rt.locate_object.call_count, F.LOOK_FRAMES)
        self.assertEqual(task.phase, "APPROACH_PICK")                     # 8 cm: walked in from here
        np.testing.assert_allclose(task.seen, seen)
        rt.remember_object.assert_called_once()
        self.assertEqual(task.stance, task._stance(seen, BOTTLE["location_id"]))
        np.testing.assert_allclose(task._target_base(), seen)
        task._enter("PICK")
        rt.grasp.pick.assert_called_once()
        np.testing.assert_allclose(rt.grasp.pick.call_args.kwargs["position"], seen)
        task._finish(False, "test")

    def test_seen_far_from_where_it_was_believed_it_walks_there_and_looks_again(self):
        believed, seen = (-9.0, 16.98, 0.775), (-9.0, 17.30, 0.775)   # 32 cm along the desk
        rt, task = self._task(believed, seen)
        task._enter("GO_PICK")
        first = task._behind(task.stance, F.LOOK_M)
        task._enter("LOOK")
        self._look(task, first)
        self.assertEqual(task.phase, "GO_PICK")
        self.assertEqual(task.stance, task._stance(seen, BOTTLE["location_id"]))
        rt.patrol.navigate_to_point.assert_called_with(*task._behind(task.stance, F.LOOK_M),
                                                       label=BOTTLE["location_id"])
        task._enter("LOOK")
        self._look(task, task._behind(task.stance, F.LOOK_M))            # seen there: in from here
        self.assertEqual(task.phase, "APPROACH_PICK")
        task._finish(False, "test")

    def test_not_seen_it_gives_up(self):
        rt, task = self._task((-9.0, 16.98, 0.775), None)
        task._enter("GO_PICK")
        task._enter("LOOK")
        self._look(task, task._behind(task.stance, F.LOOK_M))
        self.assertFalse(task.active)
        self.assertEqual(task.result, (False, "Camera không thấy Chai nước ở Bàn anh Phong."))
        rt.grasp.pick.assert_not_called()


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
        g = SonicBottleGrasp(rt)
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
        rt.grasp.active, rt.grasp.holding, rt.grasp.busy = False, BOTTLE, True
        greeting = ArrivalGreeting(rt)
        greeting.start("Phòng họp 1")
        greeting.bow_greet()
        greeting.point_toward(0.0, "Thang máy")
        self.assertFalse(greeting.active)
        self.assertIn("cầm đồ", rt.status_message)


class AgentToolTest(unittest.TestCase):
    def test_tool_offered_only_with_manipulation_enabled(self):
        with manipulation_config(True) as write:
            self.assertEqual(agent_tools.manipulation(), ([BOTTLE["id"]], list(CFG["place_spots"])))
            write(False)
            self.assertEqual(agent_tools.manipulation(), ([], []))
        self.assertEqual("fetch_object" in agent_tools.FIELDS, bool(CFG.get("enabled")))
        self.assertIn("fetch_object", agent_tools.MOTION_TOOLS)

    def test_tool_follows_the_panel_switch_without_a_restart(self):
        # The water bottle switched on in the control panel: the next chat turn offers fetch_object (the chat
        # used to keep the tool list of its start and answered that the robot cannot hold things).
        from agent import llm_agent, providers
        self.assertIs(providers.SCHEMAS, agent_tools.SCHEMAS)                    # updated in place
        names = lambda: [s["function"]["name"] for s in agent_tools.SCHEMAS]
        with manipulation_config(True) as write:
            for flag in (True, False, True):
                write(flag)
                self.assertEqual(bool(agent_tools.refresh_manipulation()), flag)
                self.assertEqual("fetch_object" in agent_tools.FIELDS, flag)
                self.assertEqual("fetch_object" in names(), flag)
                self.assertEqual(llm_agent.FETCH_HINT in llm_agent.system_prompt(), flag)
            self.assertEqual(agent_tools.FIELDS["fetch_object"][1],
                             {"object_id": [BOTTLE["id"]], "location_id": [*CFG["place_spots"], "Cho_Cu"]})
            self.assertEqual(agent_tools.RETURN_HOME, F.RETURN_HOME)
            schema = next(s for s in agent_tools.SCHEMAS if s["function"]["name"] == "fetch_object")
            props = schema["function"]["parameters"]["properties"]
            self.assertEqual(props["from_location_id"]["enum"], list(CFG["place_spots"]))   # optional
            self.assertEqual(schema["function"]["parameters"]["required"], ["object_id", "location_id"])
            tools = agent_tools.RobotTools({"robot_bridge_url": "http://127.0.0.1:1", "http_timeout_seconds": 1})
            with mock.patch.object(agent_tools, "request", return_value={"command_id": "cmd-1"}) as req, \
                    mock.patch.object(tools, "read", return_value={"latest_event_id": 0}), \
                    mock.patch.object(tools, "wait_status", return_value=("EXECUTING", {})):
                tools.call("fetch_object", {"object_id": BOTTLE["id"], "location_id": "Cho_Cu",
                                            "from_location_id": "Ban_Anh_Phong"}, "tok", "k")
            self.assertEqual(req.call_args.kwargs["json"]["params"]["from_location_id"], "Ban_Anh_Phong")
            with self.assertRaises(ValueError):
                tools.call("fetch_object", {"object_id": BOTTLE["id"], "location_id": "Ban_Anh_Vu",
                                            "from_location_id": "Cho_Cu"}, "tok", "k")
        self.assertEqual("fetch_object" in agent_tools.OPTIONAL_TOOL_FIELDS, bool(CFG.get("enabled")))
        self.assertEqual("fetch_object" in names(), bool(CFG.get("enabled")))

    def test_switching_the_bottle_forgets_the_old_answers(self):
        import threading
        from agent.chat_workers import settings
        from agent.llm_agent import LLMAgent
        agent = LLMAgent(settings(), mock.Mock())
        seen = []

        def reply(messages):
            seen.append([m["role"] for m in messages])
            return {"content": "Vâng."}, "m"
        provider = mock.Mock(model="m")
        provider.name = "ollama"
        provider.reply.side_effect = reply
        try:
            with tempfile.TemporaryDirectory() as tmp, mock.patch("agent.llm_agent.ROOT", Path(tmp)):
                cfg_dir = Path(tmp) / "configs"
                cfg_dir.mkdir()
                with mock.patch.object(agent_tools, "CONFIGS", cfg_dir):
                    on = bool(agent.manipulation_offered)
                    # (bottle switch, earlier turns sent along): the turn after a switch starts afresh
                    for flag, earlier in ((on, 0), (on, 1), (not on, 0), (not on, 1)):
                        (cfg_dir / "manipulation.json").write_text(json.dumps(dict(CFG, enabled=flag)), encoding="utf-8")
                        self.assertTrue(agent.chat("mang chai nước sang bàn anh Vũ", provider, "r", "t",
                                                   threading.Event())["success"])
                        self.assertEqual(seen[-1].count("assistant"), earlier, flag)
        finally:
            agent_tools.refresh_manipulation()

    def test_bridge_schema(self):
        bridge = RobotBridge(EventWatcher(), {"Ban_Anh_Vu": {"available": True}}, 0.22, port=0, capacity=16)
        try:
            ok = bridge.submit(dict(command="fetch_object", params={"object_id": "chai_nuoc", "location_id": "Ban_Anh_Vu"}))
            self.assertEqual(ok["status"], "QUEUED")
            for params in ({"object_id": "chai_nuoc"}, {"object_id": 3, "location_id": "Ban_Anh_Vu"},
                           {"object_id": "chai_nuoc", "location_id": "Ban_Anh_Khoi"}):
                with self.assertRaises(ValueError):
                    bridge.submit(dict(command="fetch_object", params=params))
            for kind, params in (("deliver_object", {"object_id": "chai_nuoc", "location_id": "Ban_Anh_Vu"}),
                                 ("deliver_object", {"object_id": "chai_nuoc", "location_id": "Ban_Anh_Vu",
                                                     "placement": "inside"}),
                                 ("deliver_object_to_point", {"object_id": "chai_nuoc", "x": 2, "y": -3.5}),
                                 ("handover_object", {})):
                self.assertEqual(bridge.submit(dict(command=kind, params=params))["status"], "QUEUED", kind)
            for kind, params in (("deliver_object", {"object_id": "chai_nuoc", "location_id": "Cho_Cu"}),
                                 ("deliver_object", {"object_id": "chai_nuoc", "location_id": "Ban_Anh_Vu",
                                                     "placement": "roof"}),
                                 ("deliver_object_to_point", {"object_id": "chai_nuoc", "x": 99, "y": 0}),
                                 ("deliver_object_to_point", {"object_id": "chai_nuoc", "x": True, "y": 0}),
                                 ("handover_object", {"object_id": "chai_nuoc"})):
                with self.assertRaises(ValueError, msg=(kind, params)):
                    bridge.submit(dict(command=kind, params=params))
        finally:
            bridge.close()

    def test_deliver_tools(self):
        # Offered with the water bottle; any location / map point; handover_object waits for the robot's answer.
        from agent import llm_agent
        with manipulation_config(True) as write:
            for flag in (False, True):
                write(flag)
                agent_tools.refresh_manipulation()
                for name in ("deliver_object", "deliver_object_to_point", "handover_object"):
                    self.assertEqual(name in agent_tools.FIELDS, flag, name)
                self.assertEqual(llm_agent.DELIVER_HINT in llm_agent.system_prompt(), flag)
            self.assertEqual(agent_tools.FIELDS["deliver_object"][1],
                             {"object_id": [BOTTLE["id"]], "location_id": [*agent_tools.LOCATIONS, agent_tools.DELIVER_HERE]})
            self.assertIn("Khu_Vuc_Cafe", agent_tools.LOCATIONS)
            self.assertIn("deliver_object", agent_tools.MOTION_TOOLS)
            self.assertIn("deliver_object_to_point", agent_tools.MOTION_TOOLS)
            schema = next(s for s in agent_tools.SCHEMAS if s["function"]["name"] == "deliver_object")
            self.assertEqual(schema["function"]["parameters"]["required"], ["object_id", "location_id"])
            self.assertIn("placement", schema["function"]["parameters"]["properties"])
            tools = agent_tools.RobotTools({"robot_bridge_url": "http://127.0.0.1:1", "http_timeout_seconds": 1})
            with mock.patch.object(agent_tools, "request", return_value={"command_id": "cmd-1"}) as req, \
                    mock.patch.object(tools, "read", return_value={"latest_event_id": 0}), \
                    mock.patch.object(tools, "wait_status", return_value=("EXECUTING", {})):
                self.assertEqual(tools.call("deliver_object_to_point", {"object_id": BOTTLE["id"], "x": 2, "y": 3},
                                            "tok", "k")["status"], "STARTED")
                sent = req.call_args.kwargs["json"]
                self.assertEqual(sent, {"command": "deliver_object_to_point",
                                        "params": {"object_id": BOTTLE["id"], "x": 2.0, "y": 3.0}})
                tools.call("deliver_object", {"object_id": BOTTLE["id"], "location_id": "Thang_May"}, "tok", "k")
                self.assertEqual(req.call_args.kwargs["json"]["command"], "deliver_object")
                with self.assertRaises(ValueError):
                    tools.call("deliver_object_to_point", {"object_id": BOTTLE["id"], "x": float("inf"), "y": 3},
                               "tok", "k")
            done = {"events": [{"event_type": "COMMAND_STATUS", "metadata": {
                "command_id": "cmd-1", "status": "COMPLETED", "reason": "Robot đang mở tay đưa Chai nước cho người nhận."}}],
                "latest_event_id": 8}
            with mock.patch.object(agent_tools, "request", return_value={"command_id": "cmd-1"}), \
                    mock.patch.object(tools, "read", side_effect=[{"latest_event_id": 7}, done]):
                self.assertEqual(tools.call("handover_object", {}, "tok", "k"),
                                 {"status": "COMPLETED", "message": "Robot đang mở tay đưa Chai nước cho người nhận."})
            refused = {"events": [{"event_type": "COMMAND_STATUS", "metadata": {
                "command_id": "cmd-2", "status": "REJECTED", "reason": "Tay robot không cầm gì để đưa"}}]}
            with mock.patch.object(agent_tools, "request", return_value={"command_id": "cmd-2"}), \
                    mock.patch.object(tools, "read", side_effect=[{"latest_event_id": 7}, refused]):
                with self.assertRaisesRegex(ValueError, "không cầm gì"):
                    tools.call("handover_object", {}, "tok", "k")

    def test_bridge_deliver_here(self):
        bridge = RobotBridge(EventWatcher(), {"Ban_Anh_Vu": {"available": True}}, 0.22, port=0, capacity=16)
        try:
            for kind, params in (("navigate_to", {"location_id": DELIVER_HERE}),
                                 ("fetch_object", {"object_id": "chai_nuoc", "location_id": DELIVER_HERE})):
                with self.assertRaisesRegex(ValueError, "Unknown location ID"):
                    bridge.submit(dict(command=kind, params=params))
            ok = bridge.submit(dict(command="deliver_object",
                                    params={"object_id": "chai_nuoc", "location_id": DELIVER_HERE}))
            self.assertEqual(ok["status"], "QUEUED")
        finally:
            bridge.close()

    def test_deliver_here_and_reply_in_tool_result(self):
        with manipulation_config(True):
            agent_tools.refresh_manipulation()
            tools = agent_tools.RobotTools({"robot_bridge_url": "http://127.0.0.1:1", "http_timeout_seconds": 1})
            said = "Tôi sẽ đến Bàn anh Phong lấy Chai nước rồi mang lại đây."
            for meta, expected in (({"result": {"reply": said}}, said), ({}, None)):
                with mock.patch.object(agent_tools, "request", return_value={"command_id": "cmd-1"}) as req, \
                        mock.patch.object(tools, "read", return_value={"latest_event_id": 0}), \
                        mock.patch.object(tools, "wait_status", return_value=("EXECUTING", meta)):
                    out = tools.call("deliver_object", {"object_id": BOTTLE["id"], "location_id": DELIVER_HERE}, "tok", "k")
                self.assertEqual(req.call_args.kwargs["json"],
                                 {"command": "deliver_object",
                                  "params": {"object_id": BOTTLE["id"], "location_id": DELIVER_HERE}})
                self.assertEqual((out["status"], out.get("reply")), ("STARTED", expected))


class FakeFetch:
    def __init__(self):
        self.active, self.result, self.calls, self.refuse = False, None, [], None

    def start(self, object_id, destination=None, source=None, deliver=None):
        self.calls.append(("start", object_id, destination) + ((source,) if source else ()) + ((deliver,) if deliver else ()))
        self.active = self.refuse is None
        return self.refuse

    def cancel(self, reason):
        self.calls.append(("cancel", reason))
        self.active, self.result = False, (False, f"Dừng mang đồ: {reason}")


class FakeGrasp:
    def __init__(self):
        self.holding, self.giving, self.calls = None, False, []

    @property
    def busy(self):
        return self.giving or self.holding is not None

    def hand_over(self):
        self.calls.append("hand_over")
        self.giving = True
        return None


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

    def results(self, cid):
        return [e["metadata"].get("result") for e in self.session.watcher.get_events_since(0)["events"]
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

    def test_back_home_and_the_desk_it_is_expected_on(self):
        cid = self.send("fetch_object", object_id="chai_nuoc", location_id=F.RETURN_HOME,
                        from_location_id="Ban_Anh_Vu")
        self.pump()
        self.assertEqual(self.fetch.calls, [("start", "chai_nuoc", F.RETURN_HOME, "Ban_Anh_Vu")])
        self.assertEqual(self.statuses(cid), ["EXECUTING"])
        for params in ({"object_id": "chai_nuoc", "location_id": "Cho_Khac"},
                       {"object_id": "chai_nuoc", "location_id": "Ban_Anh_Vu", "from_location_id": "Cho_Cu"}):
            with self.assertRaises(ValueError):
                self.session.bridge.submit(dict(command="fetch_object", params=params))

    def test_a_fetch_from_the_panel_blocks_other_motion(self):
        self.fetch.active = True                                     # started from the control panel
        busy = self.send("navigate_to", location_id="Phong_Hop_1")
        self.pump()
        self.assertIn("REJECTED", self.statuses(busy))

    def reasons(self, cid):
        return [e["metadata"].get("reason") for e in self.session.watcher.get_events_since(0)["events"]
                if e["metadata"].get("command_id") == cid]

    def test_deliver_runs_like_a_fetch(self):
        cid = self.send("deliver_object", object_id="chai_nuoc", location_id="Phong_Hop_1", placement="inside")
        self.pump()
        self.assertEqual(self.fetch.calls, [("start", "chai_nuoc", None, {"location_id": "Phong_Hop_1", "placement": "inside"})])
        self.assertEqual(self.statuses(cid), ["EXECUTING"])
        self.fetch.active, self.fetch.result = False, (True, "Đã mang Chai nước tới Phòng họp 1, đang cầm chờ người nhận.")
        self.pump()
        self.assertEqual(self.statuses(cid), ["EXECUTING", "COMPLETED"])
        cid = self.send("deliver_object_to_point", object_id="chai_nuoc", x=2, y=3.5)
        self.pump()
        self.assertEqual(self.fetch.calls[-1], ("start", "chai_nuoc", None, {"point": (2.0, 3.5)}))
        self.assertEqual(self.statuses(cid), ["EXECUTING"])

    def test_handover_and_no_walking_off_with_the_bottle(self):
        self.n.runtime.grasp = grasp = FakeGrasp()
        cid = self.send("handover_object")
        self.pump()
        self.assertEqual(self.statuses(cid), ["EXECUTING", "REJECTED"])          # nothing in the hand
        grasp.holding = {"id": "chai_nuoc", "display_name": "Chai nước"}
        busy = self.send("navigate_to", location_id="Phong_Hop_1")             # the arm held out: carry it instead
        self.pump()
        self.assertEqual(self.statuses(busy), ["EXECUTING", "REJECTED"])
        self.assertIn("deliver_object", self.reasons(busy)[-1])
        self.fetch.active = True                                                # still on the way: not yet
        cid = self.send("handover_object")
        self.pump()
        self.assertEqual(self.statuses(cid), ["EXECUTING", "REJECTED"])
        self.fetch.active = False
        cid = self.send("handover_object")
        self.pump()
        self.assertEqual(self.statuses(cid), ["EXECUTING", "COMPLETED"])
        self.assertEqual(self.reasons(cid)[-1], "Robot đang mở tay đưa Chai nước cho người nhận.")
        self.assertEqual(grasp.calls, ["hand_over"])

    def test_a_refusal_is_the_first_status(self):
        self.fetch.refuse = "Phần cầm nắm này chạy trên SONIC: đang dùng bộ điều khiển khác."
        cid = self.send("deliver_object", object_id="chai_nuoc", location_id="Phong_Hop_1")
        self.pump()
        self.assertEqual(self.statuses(cid), ["REJECTED"])                       # never EXECUTING
        self.assertIn("SONIC", self.reasons(cid)[0])

    def test_the_chat_tool_hears_the_robot_answer(self):
        # Seen live: on RL the robot refused deliver_object, the chat tool only saw QUEUED and the model told the
        # user it was on its way. Over HTTP, as the chat sends it: the refusal comes back as the tool's error.
        import threading
        tools = agent_tools.RobotTools({"robot_bridge_url": f"http://127.0.0.1:{self.session.bridge.port}",
                                        "http_timeout_seconds": 2})
        token = self.session.bridge.motion_token

        def call(name, args, key):
            out = {}

            def run():
                try:
                    out["result"] = tools.call(name, args, token, key)
                except ValueError as exc:
                    out["error"] = str(exc)
            worker = threading.Thread(target=run)
            worker.start()
            while worker.is_alive():
                self.pump()
            return out
        with manipulation_config(True):
            agent_tools.refresh_manipulation()
            self.fetch.refuse = "Phần cầm nắm này chạy trên SONIC: đang dùng bộ điều khiển khác."
            out = call("deliver_object", {"object_id": "chai_nuoc", "location_id": "Phong_Hop_1"}, "k1")
            self.assertEqual(out, {"error": self.fetch.refuse})
            self.fetch.refuse = None
            out = call("fetch_object", {"object_id": "chai_nuoc", "location_id": "Ban_Anh_Vu"}, "k2")
            self.assertEqual(out["result"]["status"], "STARTED")
            self.assertTrue(self.fetch.active)

    def test_stop_cancels_the_fetch(self):
        cid = self.send("fetch_object", object_id="chai_nuoc", location_id="Ban_Anh_Vu")
        self.pump()
        self.send("stop")
        self.pump()
        self.assertEqual(self.fetch.calls[-1], ("cancel", "Agent stop"))
        self.assertEqual(self.statuses(cid), ["EXECUTING", "CANCELLED"])

    def test_deliver_here_and_the_robots_reply(self):
        cid = self.send("deliver_object", object_id="chai_nuoc", location_id=DELIVER_HERE)
        self.pump()
        self.assertEqual(self.fetch.calls[-1],
                         ("start", "chai_nuoc", None, {"location_id": DELIVER_HERE, "placement": None}))
        self.assertEqual(self.results(cid), [None])                 # no reply: the model answers
        self.fetch.active, self.fetch.result = False, (True, "Đã mang Chai nước tới chỗ nhận lệnh.")
        self.pump()
        self.fetch.reply = "OK, tôi sẽ di chuyển đến Khu vực Cafe."
        cid = self.send("deliver_object", object_id="chai_nuoc", location_id="Khu_Vuc_Cafe")
        self.pump()
        self.assertEqual(self.statuses(cid), ["EXECUTING"])
        self.assertEqual(self.results(cid), [{"reply": "OK, tôi sẽ di chuyển đến Khu vực Cafe."}])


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
            phases, poses = [], {}
            for _ in range(int(300 / rt.control_dt)):
                rt.step_once()
                self.assertIsNone(rt.fault)
                if rt.fetch.phase and (not phases or phases[-1] != rt.fetch.phase):
                    phases.append(rt.fetch.phase)
                if rt.fetch.phase and not rt.grasp.arm_moving:
                    poses.setdefault(rt.fetch.phase, set()).add(rt.grasp.carry_pose_name)
                if not rt.fetch.active:
                    break
            for _ in range(100):
                rt.step_once()
            self.assertEqual(rt.fetch.result, (True, "Đã mang Chai nước tới Bàn anh Vũ."), phases)
            self.assertEqual(phases, ["GO_PICK", "LOOK", "APPROACH_PICK", "PICK", "BACK_OFF", "LOWER_ARM", "GO_PLACE",
                                      "RAISE_ARM", "APPROACH_PLACE", "PLACE", "LEAVE"])
            self.assertEqual(poses.get("GO_PLACE"), {"walk"})                  # relaxed arm for the whole trip
            self.assertEqual(poses.get("APPROACH_PLACE"), {"desk"})            # bottle high stepping up to the desk
            base, tilt = rt.grasp.object_pose(BOTTLE)
            self.assertLess(tilt, 5.0)
            self.assertLess(float(np.linalg.norm(base[:2] - spot[:2])), 0.05)
            self.assertAlmostEqual(float(base[2]), float(spot[2]), delta=0.01)
            self.assertIsNone(rt.grasp.holding)
            self.assertFalse(rt.policy.teleop_active)
        finally:
            rt.close()
