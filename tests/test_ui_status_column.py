import unittest
from unittest.mock import patch

from PySide6.QtWidgets import QApplication, QMessageBox, QWidget

from kr810_gui.ui.status_panel import build_status_panel, process_display, process_is_busy, render_status
from tests.test_ui_progress import WAITING, run, step


class Ros:
    def __init__(self):
        self.calls = []
        self.processes = self

    def request_abort(self):
        self.calls.append("abort")

    def confirm_gripper_empty(self):
        self.calls.append("empty")


def make_owner():
    owner = QWidget()
    owner.joint_labels = []
    owner.ros = Ros()
    owner.status_column = build_status_panel(owner, owner.ros)
    return owner


class StatusColumnTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_process_states(self):
        self.assertEqual(process_display("IDLE")[1], "idle")
        self.assertEqual(process_display("ERROR")[1], "bad")
        self.assertEqual(process_display("QT_3_CAMERA_PICK")[1], "busy")
        self.assertTrue(process_is_busy({"process_state": "MQTT_WAIT_CONVOFF"}))
        self.assertTrue(process_is_busy({"process_state": "IDLE", "motion_busy": True}))
        self.assertFalse(process_is_busy({"process_state": "DONE"}))

    def test_waiting_run_shows_steps_and_cancel(self):
        owner = make_owner()
        render_status(owner, dict(WAITING, process_state="MQTT_WAIT_CONVOFF", mqtt_flow_active=True))
        self.assertEqual(owner.progress_panel.row_states(), ["ok", "busy", "pending"])
        self.assertEqual(owner.status_process.text(), "Đang chờ cảm biến")
        owner.progress_panel.cancel_button.click()
        self.assertEqual(owner.ros.calls, ["abort"])

    def test_abort_banner_is_vietnamese_with_raw_tooltip(self):
        owner = make_owner()
        render_status(owner, dict(run(step("a", "ok"), step("b", "bad")), process_state="ABORTED",
                                  process_step="QT_2_HOME", process_error="task aborted"))
        self.assertIn("DỪNG TÁC VỤ", owner.status_banner.text())
        self.assertIn("task aborted", owner.status_banner.toolTip())

    def test_failed_completion_is_only_claimed_for_an_mqtt_run(self):
        owner = make_owner()
        status = {"process_state": "ERROR", "process_step": "QT_3_HOME", "process_error": "arrival timeout",
                  "mqtt_flow_last_event": "CONVON_PUBLISH_FAILED"}
        render_status(owner, dict(run(step("a", "bad"), now=True), **status))
        self.assertNotIn("Robot đã hoàn tất", owner.status_banner.text())
        render_status(owner, dict(run(step("a", "bad"), now=False), **status))
        self.assertIn("Robot đã hoàn tất", owner.status_banner.text())

    def test_holding_note_needs_a_confirmation_that_defaults_to_no(self):
        owner = make_owner()
        status = {"process_state": "ABORTED", "cell": {"holding": {"by": "x"}}}
        render_status(owner, dict(status, process_state="QT_4_TRAY_PLACE"))
        self.assertTrue(owner.holding_box.isHidden())       # normal while a run is working
        render_status(owner, status)
        self.assertFalse(owner.holding_box.isHidden())
        with patch("kr810_gui.ui.status_panel.QMessageBox.question", return_value=QMessageBox.No) as question:
            owner.holding_button.click()
            self.assertEqual(question.call_args.args[-1], QMessageBox.No)
        self.assertEqual(owner.ros.calls, [])
        with patch("kr810_gui.ui.status_panel.QMessageBox.question", return_value=QMessageBox.Yes):
            owner.holding_button.click()
        self.assertEqual(owner.ros.calls, ["empty"])
        render_status(owner, {"process_state": "IDLE", "cell": {"holding": None}})
        self.assertTrue(owner.holding_box.isHidden())


if __name__ == "__main__":
    unittest.main()
