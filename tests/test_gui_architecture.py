import inspect
import unittest
from pathlib import Path

from kr810_gui.application.remote_commands import RemoteCommandHandler
from kr810_gui.gui import RobotGUI
from kr810_gui.ui import main_window, process_editor, run_panel, warehouse_panel

ROOT = Path(__file__).resolve().parents[1] / "kr810_gui"


class GuiArchitectureTests(unittest.TestCase):
    def test_public_gui_imports_without_live_integrations(self):
        self.assertTrue(inspect.isclass(RobotGUI))

    def test_home_uses_the_run_panel_joint_speed_clamped(self):
        for value, wanted in ((12.5, 12.5), (45.0, 30.0), (0.1, 1.0)):
            gui = type("Owner", (), {})()
            gui.run_panel = type("Panel", (), {"joint_speed": staticmethod(lambda v=value: v)})()
            calls = []
            gui.ros = type("Ros", (), {"home": staticmethod(calls.append)})()
            gui.get_speed = lambda: RobotGUI.get_speed(gui)
            RobotGUI.request_home(gui)
            self.assertEqual(calls, [wanted])

    def test_gui_owns_no_protocol_or_file(self):
        source = "\n".join(inspect.getsource(m) for m in (main_window, run_panel, process_editor, warehouse_panel))
        for forbidden in ("build_payload", "PHASE1_POINTS_PATH", "TaughtPointRepository", "json.load", "json.dump",
                          "phase1_points", "run_phase1_pick_place", "start_mqtt_pick_place_process", ".publish("):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, source)

    def test_confirmations_default_to_no(self):
        for module in (run_panel, process_editor):
            source = inspect.getsource(module)
            self.assertEqual(source.count("QMessageBox.Yes | QMessageBox.No"), source.count("QMessageBox.question("))
            self.assertNotIn("QMessageBox.Yes)\n", source.replace("== QMessageBox.Yes", "").replace("!= QMessageBox.Yes", ""))

    def test_qt_signal_boundary_and_model_update_throttle_are_retained(self):
        source = inspect.getsource(main_window.RobotGUI)
        core = (ROOT / "application" / "core.py").read_text(encoding="utf-8")
        for text in ("joint_update_signal = Signal(object)", "status_signal = Signal(object)", "@Slot(object)",
                     "self.model_viewer.set_joint_positions(pos)"):
            self.assertIn(text, source)
        self.assertIn("JOINT_UI_UPDATE_HZ", core)


class RemoteCommandTests(unittest.TestCase):
    def test_the_old_cycle_is_refused_and_other_commands_still_work(self):
        calls, logs = [], []

        class Ros:
            def __getattr__(self, name):
                return lambda *a: calls.append((name, *a))
        handler = RemoteCommandHandler(Ros(), get_speed=lambda: 10.0, log=logs.append)
        for command in ("pick_place", "pick_place_reverse", "run_process"):
            handler.handle({"command": command})
        self.assertEqual(calls, [])
        self.assertIn("refused", logs[1])
        handler.handle({"command": "home"})
        self.assertEqual(calls, [("home", 10.0)])


if __name__ == "__main__":
    unittest.main()
