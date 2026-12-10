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


if __name__ == "__main__":
    unittest.main()
