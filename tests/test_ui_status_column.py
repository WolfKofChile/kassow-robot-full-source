import unittest

from PySide6.QtWidgets import QApplication, QWidget

from kr810_gui.ui.status_panel import build_status_panel, render_status


def make_owner():
    owner = QWidget()
    owner.joint_labels = []
    owner.status_column = build_status_panel(owner, 10.0)
    return owner


class StatusColumnTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_running_cycle_shows_stepper_and_no_raw_state_text(self):
        owner = make_owner()
        render_status(owner, {"process_state": "STEP_2_DESCEND_A", "process_step": "2/5 MoveLinear",
                              "process_elapsed_sec": 4.0})
        self.assertEqual(owner.progress_panel.row_states(),
                         ["ok", "ok", "busy", "pending", "pending", "pending"])
        self.assertEqual(owner.status_process.text(), "Đang chạy")
        self.assertIn("STEP_2_DESCEND_A", owner.status_process.toolTip())
        self.assertNotIn("STEP_", owner.status_process_step.text())

    def test_abort_banner_is_vietnamese_with_raw_tooltip(self):
        owner = make_owner()
        render_status(owner, {"process_state": "STEP_2_DESCEND_A"})
        render_status(owner, {"process_state": "ABORTED", "process_step": "STEP_2_DESCEND_A",
                              "process_error": "task aborted"})
        self.assertFalse(owner.status_banner.isHidden())
        self.assertIn("DỪNG TÁC VỤ", owner.status_banner.text())
        self.assertIn("task aborted", owner.status_banner.toolTip())
        self.assertEqual(owner.progress_panel.row_states()[2], "bad")

    def test_publish_failure_banner_and_seven_rows(self):
        owner = make_owner()
        render_status(owner, {"process_state": "DONE", "mqtt_flow_process": "export", "mqtt_flow_state": "ROBOT_TASK"})
        render_status(owner, {"process_state": "ERROR", "process_step": "EXPORT robot completed",
                              "process_error": "Robot completed but CONVON publish failed",
                              "mqtt_flow_process": "export", "mqtt_flow_state": "ERROR",
                              "mqtt_flow_last_event": "CONVON_PUBLISH_FAILED"})
        self.assertEqual(owner.progress_panel.row_states(), ["ok"] * 6 + ["bad"])
        self.assertIn("Robot đã hoàn tất", owner.status_banner.text())

    def test_abort_requested_keeps_last_step(self):
        owner = make_owner()
        render_status(owner, {"process_state": "STEP_3_MOVEJOINT_B_PRIME"})
        render_status(owner, {"process_state": "ABORT_REQUESTED"})
        self.assertEqual(owner.progress_panel.row_states()[3], "warn")


if __name__ == "__main__":
    unittest.main()
