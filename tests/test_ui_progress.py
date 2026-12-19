import unittest

from PySide6.QtWidgets import QApplication

from kr810_gui.ui.progress import describe_process_error, run_rows
from kr810_gui.ui.progress_panel import ProgressPanel


def step(title, state="pending", started=None, ended=None):
    return {"title": title, "state": state, "started": started, "ended": ended}


def run(*steps, **extra):
    return {"process_run": {"list": "Xuất hàng", "now": False, "detail": "", "wait_sec": None, "steps": list(steps),
                            **extra}}


WAITING = run(step("Mở gripper", "ok", 100.0, 102.0), step("Gửi mã, chờ cảm biến", "busy", 102.0),
              step("Camera gắp vật"), detail="đã gửi mã A01", wait_sec=180.0)


class RunRowTests(unittest.TestCase):
    def test_no_run_has_no_rows(self):
        self.assertEqual(run_rows({}, 0.0), [])
        self.assertEqual(run_rows({"process_run": None}, 0.0), [])

    def test_times_detail_and_wait_bar_belong_to_the_right_step(self):
        done, waiting, later = run_rows(WAITING, 148.0)
        self.assertEqual((done.state, done.seconds, done.detail, done.wait_sec), ("ok", 2.0, "", None))
        self.assertEqual((waiting.state, waiting.seconds, waiting.detail, waiting.wait_sec),
                         ("busy", 46.0, "đã gửi mã A01", 180.0))
        self.assertEqual((later.state, later.seconds), ("pending", None))

    def test_stopping_is_shown_on_the_running_step(self):
        status = dict(run(step("a", "ok", 0.0, 1.0), step("b"), step("c", "busy", 1.0)), process_state="ABORT_REQUESTED")
        self.assertEqual([r.state for r in run_rows(status, 2.0)], ["ok", "pending", "warn"])


class ProgressPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_wait_can_be_cancelled_only_while_waiting(self):
        panel = ProgressPanel()
        cancelled = []
        panel.cancel_wait.connect(lambda: cancelled.append(True))
        panel.render(WAITING, now=148.0)
        self.assertEqual(panel.row_states(), ["ok", "busy", "pending"])
        self.assertFalse(panel.cancel_button.isHidden())
        self.assertEqual((panel.wait_bar.value(), panel.wait_bar.maximum()), (46, 180))
        panel.cancel_button.click()
        self.assertEqual(cancelled, [True])
        panel.render({}, now=149.0)
        self.assertTrue(panel.cancel_button.isHidden())
        self.assertEqual(panel.row_states(), [])


class ErrorTextTests(unittest.TestCase):
    def test_operator_abort_is_vietnamese_and_keeps_raw(self):
        headline, raw = describe_process_error("ABORTED", "QT_3_CAMERA_PICK", "task aborted")
        self.assertIn("DỪNG TÁC VỤ ở bước 3", headline)
        self.assertIn("QT_3_CAMERA_PICK", raw)

    def test_preflight_kord_failure(self):
        for step_name, error in (("PREFLIGHT_KORD", "x"), ("QT_1_OPEN_GRIPPER", "PREFLIGHT_KORD: no feedback")):
            headline, _raw = describe_process_error("ERROR", step_name, error)
            self.assertIn("Preflight", headline)
            self.assertIn("KORD", headline)

    def test_step_failure_names_the_step(self):
        headline, _raw = describe_process_error("ERROR", "QT_4_TRAY_PLACE", "arrival timeout")
        self.assertEqual(headline, "Lỗi ở bước 4: arrival timeout")

    def test_failed_completion_message(self):
        headline, _raw = describe_process_error("ERROR", "", "publish failed", "CONVON_PUBLISH_FAILED")
        self.assertIn("Robot đã hoàn tất", headline)

    def test_unknown_error_shows_backend_text(self):
        self.assertIn("something odd", describe_process_error("ERROR", "", "something odd")[0])


if __name__ == "__main__":
    unittest.main()
