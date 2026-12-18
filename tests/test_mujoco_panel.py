"""Control panel speed box: the slider applies itself, shows the speed the robot really uses and
follows changes made elsewhere (chat agent). Needs a Tk display; skipped without one."""
import time
import unittest

try:
    import tkinter as tk
    _probe = tk.Tk()
    _probe.destroy()
    HAS_TK = True
except Exception:  # no display / Tk not installed
    HAS_TK = False


@unittest.skipUnless(HAS_TK, "no Tk display")
class PanelSpeedTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from controllers.mujoco_panel import MujocoControlPanel
        from controllers.mujoco_runtime import MujocoRuntime
        cls.rt = MujocoRuntime(agent_bridge=False)
        cls.root = tk.Tk()
        cls.panel = MujocoControlPanel(cls.root, cls.rt)

    @classmethod
    def tearDownClass(cls):
        cls.root.destroy()
        cls.rt.close()

    def pump(self, seconds):
        """Run the Tk loop and the simulation thread's UI-action queue for a while."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.root.update()
            self.rt._drain_ui_actions()
            time.sleep(0.02)

    def robot_speed(self):
        return self.rt.patrol.config["local"]["max_speed_m_s"]

    def status(self):
        return self.panel.lbl_speed_now.cget("text")

    def test_speed_box(self):
        p = self.panel
        self.pump(0.3)
        self.assertIn("0.22", self.status())
        # Dragging the slider is enough: it used to need "Áp dụng", else the robot stayed at 0.22 m/s.
        p.speed_var.set(0.8)
        p._speed_changed()
        self.pump(0.1)
        self.assertAlmostEqual(self.robot_speed(), 0.22)
        self.assertIn("Đang áp dụng", self.status())
        self.pump(0.7)
        self.assertAlmostEqual(self.robot_speed(), 0.8)
        self.assertIn("Robot đang dùng tốc độ 0.80", self.status())
        # Set by the chat agent right after: the slider follows the robot.
        self.rt.patrol.set_speed(0.6)
        self.pump(0.3)
        self.assertAlmostEqual(p.speed_var.get(), 0.6)
        self.assertIn("0.60", self.status())
        # Refused during a FAULT: the box says so instead of looking applied.
        self.rt.fault = "test fault"
        try:
            p.speed_var.set(0.7)
            p._speed_changed()
            self.pump(2.2)
            self.assertAlmostEqual(self.robot_speed(), 0.6)
            self.assertIn("Chưa áp dụng được 0.70", self.status())
        finally:
            self.rt.fault = None
        p._preset_speed(1.0)                                     # presets apply at once
        self.pump(0.3)
        self.assertAlmostEqual(self.robot_speed(), 1.0)
        self.assertIn("Robot đang dùng tốc độ 1.00", self.status())

    def test_bottle_box_without_a_bottle(self):
        p = self.panel
        if self.rt.scene_objects:
            self.skipTest("water bottle switched on in configs/manipulation.json")
        self.assertFalse(p.obj_on.get())
        self.assertEqual(str(p.btn_place.cget("state")), "disabled")
        self.assertIn("Đặt được: X", p.lbl_obj_range.cget("text"))             # the ranges still show
        self.pump(0.3)
        self.assertIn("Chưa có chai nước", p.lbl_obj.cget("text"))


@unittest.skipUnless(HAS_TK, "no Tk display")
class PanelBottleTest(unittest.TestCase):
    """Chai nước box with the bottle in the simulation: put it on a desk at typed coordinates."""

    @classmethod
    def setUpClass(cls):
        from unittest import mock
        import controllers.mujoco_runtime as runtime_module
        from controllers.manipulation_objects import load_config
        from controllers.mujoco_panel import MujocoControlPanel
        cfg = load_config()
        with mock.patch.object(runtime_module, "enabled_objects", lambda: [dict(o) for o in cfg["objects"]]):
            cls.rt = runtime_module.MujocoRuntime(agent_bridge=False, hands="inspire")
        cls.root = tk.Tk()
        cls.panel = MujocoControlPanel(cls.root, cls.rt)

    @classmethod
    def tearDownClass(cls):
        cls.root.destroy()
        cls.rt.close()

    pump = PanelSpeedTest.pump

    def pump_until(self, cond, timeout=5.0):
        """Run the Tk loop and the UI-action queue until cond() holds (False after timeout)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.root.update()
            self.rt._drain_ui_actions()
            if cond():
                return True
            time.sleep(0.02)
        return False

    def test_place_at_typed_coordinates(self):
        p, rt = self.panel, self.rt
        self.assertTrue(p.obj_on.get())
        self.assertEqual(p.desk_var.get(), next(n for l, n, _ in rt.object_desks() if l == "Ban_Anh_Phong"))
        self.assertEqual((p.obj_x.get(), p.obj_y.get()), ("-9.00", "16.98"))   # where it stands now
        self.pump(0.3)
        self.assertIn("X -9.00", p.lbl_obj.cget("text"))
        vu = next(n for l, n, _ in rt.object_desks() if l == "Ban_Anh_Vu")
        p.desk_var.set(vu)
        p._desk_selected()
        self.assertEqual((p.obj_x.get(), p.obj_y.get()), ("-9.00", "12.86"))   # that desk's usual spot
        p.obj_y.set("12,5")                                                      # decimal comma accepted
        p._place_object()
        self.pump(0.3)
        self.assertIn("Đã đặt", p.lbl_obj_msg.cget("text"))
        self.assertIn("Y 12.50", p.lbl_obj.cget("text"))
        self.assertIn(vu, p.lbl_obj.cget("text"))
        self.assertEqual(rt.object_location(rt.scene_objects[0]), "Ban_Anh_Vu")
        p.obj_x.set("-9.6")                                                      # too deep into the desk
        p._place_object()
        self.pump(0.3)
        self.assertTrue(p.lbl_obj_msg.cget("text").startswith("Không đặt được chai"))
        self.assertIn("Y 12.50", p.lbl_obj.cget("text"))                        # still where it was
        p.obj_x.set("abc")
        p._place_object()
        self.pump(0.1)
        self.assertTrue(p.lbl_obj_msg.cget("text").startswith("Toạ độ"))

    def test_fetch_row_runs_the_whole_chain(self):
        from controllers.fetch_task import RETURN_HOME
        from controllers.mujoco_panel import HOME_LABEL
        p, rt = self.panel, self.rt
        self.assertEqual(p.fetch_dests[HOME_LABEL], RETURN_HOME)
        self.assertEqual(set(p.fetch_dests) - {HOME_LABEL}, {n for _, n, _ in rt.object_desks()})
        self.assertEqual(str(p.btn_fetch.cget("state")), "normal")
        label = lambda: p.lbl_fetch.cget("text")
        p.fetch_var.set(HOME_LABEL)
        from unittest import mock
        with mock.patch.object(rt.grasp, "can_start", return_value="Robot đang bận."):
            p._start_fetch()                                                     # refused with the reason
            self.assertTrue(self.pump_until(lambda: label().startswith("Không mang được chai")), label())
        self.assertIn("đang bận", label())
        self.assertFalse(rt.fetch.active)
        with mock.patch.object(rt.grasp, "can_start", return_value=None):
            p._start_fetch()
            self.assertTrue(self.pump_until(lambda: rt.fetch.active))
        try:
            self.assertTrue(self.pump_until(lambda: "Đang chạy: Đi tới chỗ chai" in label()), label())
            p._go_room("Phong_Hop_1")                                            # no other trip meanwhile
            self.assertTrue(self.pump_until(lambda: "đang mang chai" in rt.status_message), rt.status_message)
        finally:
            rt.fetch.cancel("test")
        self.assertTrue(self.pump_until(lambda: "✗ Dừng mang đồ: test" in label()), label())

    def test_room_button_with_the_bottle_in_hand_and_after_the_hand_over(self):
        from unittest import mock
        p, rt = self.panel, self.rt
        bottle = rt.scene_objects[0]
        # Holding it (after a delivery): a room button carries it there for a person, no new button needed.
        with mock.patch.object(rt.grasp, "holding", bottle), \
                mock.patch.object(rt.fetch, "start", return_value=None) as start:
            p._go_room("Khu_Vuc_Cafe")
            self.assertTrue(self.pump_until(lambda: start.called))
        start.assert_called_once_with(bottle["id"], deliver={"location_id": "Khu_Vuc_Cafe", "placement": None})
        # Handed over: the bottle box says so until it is put on a desk again.
        try:
            rt.on_object_given(bottle)
            self.assertTrue(self.pump_until(lambda: "đã đưa cho người nhận" in p.lbl_obj.cget("text")),
                            p.lbl_obj.cget("text"))
            self.assertTrue(self.pump_until(lambda: "Đã đưa Chai nước cho người nhận" in p.lbl_fetch.cget("text")),
                            p.lbl_fetch.cget("text"))
        finally:
            rt._placed.clear()
            rt.post_action(lambda r: r.reset_robot())
            self.pump_until(lambda: not rt.object_handed_over(bottle))
        self.assertFalse(rt.object_handed_over(bottle))


if __name__ == "__main__":
    unittest.main()
