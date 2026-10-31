import inspect
import re
import unittest
from pathlib import Path
from unittest.mock import patch

from PySide6.QtWidgets import QApplication, QWidget

from kr810_gui.gui import CustomMotionDialog, RobotGUI
from kr810_gui.ui.process_controls import ProcessControls


class Value:
    def __init__(self, value):
        self._value = value
        self._signals_blocked = False

    def value(self):
        return self._value

    def setValue(self, value):
        self._value = value

    def blockSignals(self, blocked):
        previous = self._signals_blocked
        self._signals_blocked = bool(blocked)
        return previous


class Label:
    def __init__(self):
        self.text = ""

    def setText(self, text):
        self.text = text


class Dialog:
    point_a_prime_ready = True
    point_a_ready = True
    point_b_prime_ready = True
    point_b_ready = True
    point_a_prime_tcp = {"pos": [0, 0, 30], "rot": [0, 0, 0]}
    point_a_tcp = {"pos": [0, 0, 10], "rot": [0, 0, 0]}
    point_b_prime_tcp = {"pos": [100, 100, 30], "rot": [0, 0, 0]}
    point_b_tcp = {"pos": [100, 100, 10], "rot": [0, 0, 0]}

    def get_point_a_prime(self):
        return [2] * 7

    def get_point_a(self):
        return [1] * 7

    def get_point_b_prime(self):
        return [4] * 7

    def get_point_b(self):
        return [3] * 7


class Ros:
    def __init__(self, enabled=True):
        self.app_enabled = enabled
        self.robot_calls = []
        self.process_calls = []

    def kord_feedback_live(self):
        return True

    def run_phase1_pick_place(self, **kwargs):
        self.robot_calls.append(kwargs)
        return True

    def start_mqtt_pick_place_process(self, process, **kwargs):
        self.process_calls.append((process, kwargs))
        return True


class Gui:
    def __init__(self, enabled=True):
        self.ros = Ros(enabled)
        self.custom_dialog = Dialog()
        self.phase1_speed = Value(10.0)
        self.phase1_cart_speed = Value(20.0)
        self.logs = []
        self.saved = []

    def _ensure_custom_points(self):
        return True

    def _validate_vertical_pair(self, low_name, low_tcp, high_name, high_tcp):
        return True, "valid"

    def get_speed(self):
        return float(self.phase1_speed.value())

    def set_speed(self, value):
        self.speed = value

    def save_phase1_points(self, **kwargs):
        self.saved.append(kwargs)
        return True

    def add_log(self, message):
        self.logs.append(message)


class GuiArchitectureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_public_gui_imports_without_live_integrations(self):
        self.assertTrue(inspect.isclass(RobotGUI))
        self.assertTrue(inspect.isclass(CustomMotionDialog))

    def test_robot_directions_delegate_distinctly_after_confirmation(self):
        gui = Gui()
        gui.phase1_speed.setValue(30.0)
        controls = ProcessControls(gui)
        with patch(
            "kr810_gui.ui.process_controls.QMessageBox.question",
            return_value=controls.gui.__class__.__module__ and 16384,
        ):
            controls.start_pick_place(reverse=False, mqtt_process=False)
            controls.start_pick_place(reverse=True, mqtt_process=False)
        self.assertEqual(
            [call["direction"] for call in gui.ros.robot_calls],
            ["A_TO_B", "B_TO_A"],
        )
        self.assertEqual([call["speed"] for call in gui.ros.robot_calls], [30.0, 30.0])

    def test_visible_move_joint_speed_drives_home_and_clamps_to_thirty(self):
        gui = type("SpeedOwner", (), {})()
        gui.custom_speed = 10.0
        gui.status_speed = Label()
        gui.ros = type("HomeReceiver", (), {"calls": []})()
        gui.ros.home = lambda speed: gui.ros.calls.append(speed)
        gui.get_speed = lambda: RobotGUI.get_speed(gui)

        self.assertEqual(RobotGUI.get_speed(gui), 10.0)
        RobotGUI.set_speed(gui, 45.0)
        self.assertEqual(RobotGUI.get_speed(gui), 30.0)

        gui.phase1_speed = Value(30.0)
        self.assertEqual(RobotGUI.get_speed(gui), 30.0)
        RobotGUI.request_home(gui)
        self.assertEqual(gui.ros.calls, [30.0])

    def test_export_and_import_delegate_to_application_api(self):
        gui = Gui()
        controls = ProcessControls(gui)
        with patch(
            "kr810_gui.ui.process_controls.QMessageBox.question",
            return_value=16384,
        ):
            controls.start_pick_place(reverse=False, mqtt_process=True)
            controls.start_pick_place(reverse=True, mqtt_process=True)
        self.assertEqual([call[0] for call in gui.ros.process_calls], ["export", "import"])

    def test_app_enable_gate_remains(self):
        gui = QWidget()
        gui.ros = Ros(enabled=False)
        gui._ensure_custom_points = lambda: True
        controls = ProcessControls(gui)
        with patch("kr810_gui.ui.process_controls.QMessageBox.warning") as warning:
            controls.start_pick_place(False, False)
        warning.assert_called_once()
        self.assertIs(warning.call_args.args[0], gui)
        self.assertEqual(gui.ros.robot_calls, [])

    def test_process_controls_is_not_widget_and_uses_gui_as_qt_parent(self):
        self.assertFalse(issubclass(ProcessControls, QWidget))
        source = inspect.getsource(ProcessControls)
        self.assertNotIn("QDialog(self)", source)
        self.assertNotIn("CustomMotionDialog(self.gui.ros, self)", source)
        self.assertIsNone(
            re.search(r"QMessageBox\.(?:warning|question)\(\s*self\s*,", source)
        )

        window = QWidget()
        window.ros = Ros()
        window.ros.reset_task = lambda: True
        window.custom_dialog = None
        window.get_speed = lambda: 12.0
        window.set_speed = lambda _value: None
        window.load_phase1_points = lambda: {}
        window.open_custom = lambda: None
        window.start_pick_place = lambda *_args, **_kwargs: None
        panel = ProcessControls(window).build_panel()
        self.assertIs(panel.parent(), window)
        self.assertEqual(window.phase1_speed.value(), 12.0)
        self.assertEqual(set(window.point_badges), {"A'", "A", "B'", "B"})

        gui = QWidget()
        gui.ros = Ros()
        gui.custom_dialog = None
        dialog = Dialog()
        dialog.show = lambda: None
        dialog.raise_ = lambda: None
        dialog.activateWindow = lambda: None
        controls = ProcessControls(gui)
        with patch(
            "kr810_gui.ui.process_controls.CustomMotionDialog", return_value=dialog
        ) as custom_dialog:
            self.assertTrue(controls._ensure_custom_points())
        custom_dialog.assert_called_once_with(gui.ros, gui)

    def test_confirmation_defaults_to_no_and_cancellation_stops_start(self):
        gui = Gui()
        controls = ProcessControls(gui)
        with patch(
            "kr810_gui.ui.process_controls.QMessageBox.question",
            return_value=65536,
        ) as question:
            controls.start_pick_place(False, False)
        self.assertEqual(question.call_args.args[-1], 65536)
        self.assertEqual(gui.ros.robot_calls, [])

    def test_gui_modules_have_no_mqtt_protocol_or_taught_json_ownership(self):
        import kr810_gui.ui.main_window as main_window
        import kr810_gui.ui.process_controls as process_controls
        import kr810_gui.ui.teach_controls as teach_controls

        source = "\n".join(
            inspect.getsource(module)
            for module in (main_window, process_controls, teach_controls)
        )
        for forbidden in (
            "MQTT_EXPORT_TOPIC",
            "MQTT_IMPORT_TOPIC",
            "MQTT_SENSOR_TOPIC",
            "MQTT_CONVEYOR_TOPIC",
            "export_start",
            "export_ready",
            "import_start",
            "import_ready",
            "item_at_station",
            "conveyor_stopped",
            "build_payload",
            "job_id validation",
            "PHASE1_POINTS_PATH",
            "json.load",
            "json.dump",
            "phase1_points.json",
        ):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, source)
        teach_source = inspect.getsource(teach_controls)
        self.assertIn("parent.load_phase1_points()", teach_source)
        self.assertIn("parent.save_phase1_points(", teach_source)

    def test_qt_signal_boundary_and_model_update_throttle_are_retained(self):
        import kr810_gui.ui.main_window as main_window
        gui_source = inspect.getsource(main_window.RobotGUI)
        ros_source = (
            Path(__file__).resolve().parents[1] / "kr810_gui" / "application" / "core.py"
        ).read_text(encoding="utf-8")
        self.assertIn("joint_update_signal = Signal(object)", gui_source)
        self.assertIn("status_signal = Signal(object)", gui_source)
        self.assertIn("@Slot(object)", gui_source)
        self.assertIn("self.model_viewer.set_joint_positions(pos)", gui_source)
        self.assertIn("JOINT_UI_UPDATE_HZ", ros_source)
        self.assertIn("joint_period", ros_source)


    def test_operation_panel_start_button_follows_selected_direction_and_mode(self):
        window = QWidget()
        window.ros = Ros()
        window.ros.reset_task = lambda: True
        window.custom_dialog = None
        window.get_speed = lambda: 10.0
        window.set_speed = lambda _value: None
        window.load_phase1_points = lambda: {}
        window.open_custom = lambda: None
        calls = []
        window.start_pick_place = lambda reverse=False, mqtt_process=False: calls.append(
            (reverse, mqtt_process)
        )
        controls = ProcessControls(window)
        controls.build_panel()
        window.start_button.click()
        controls.direction_buttons["B_TO_A"].click()
        controls.mode_buttons["mqtt"].click()
        self.assertIn("IMPORT", window.start_button.text())
        window.start_button.click()
        self.assertEqual(calls, [(False, False), (True, True)])

    def test_status_rendering_gates_start_button_on_enable_and_idle(self):
        from kr810_gui.ui.status_panel import process_display, process_is_busy

        self.assertEqual(process_display("IDLE")[1], "idle")
        self.assertEqual(process_display("ERROR")[1], "bad")
        self.assertEqual(process_display("STEP_1_MOVEJOINT_A_PRIME")[1], "busy")
        self.assertTrue(process_is_busy({"process_state": "MQTT_WAIT_CONVOFF"}))
        self.assertTrue(process_is_busy({"process_state": "IDLE", "motion_busy": True}))
        self.assertFalse(process_is_busy({"process_state": "DONE"}))


if __name__ == "__main__":
    unittest.main()
