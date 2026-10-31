"""History tab presentation (Qt offscreen; no backend, no files)."""

import unittest

from PySide6.QtWidgets import QApplication

from kr810_gui.ui.history_panel import HistoryPanel, summarize_rows

ROWS = [
    {"start_time": 1793443377.0, "direction": "B_TO_A", "mode": "mqtt", "status": "completed",
     "duration_s": 30.0, "failed_step": "", "reason": ""},
    {"start_time": 1793443300.0, "direction": "A_TO_B", "mode": "manual", "status": "failed",
     "duration_s": 4.0, "failed_step": "STEP_2_DESCEND_A", "reason": "controller rejected MoveLinear"},
    {"start_time": 1793443200.0, "direction": "A_TO_B", "mode": "manual", "status": "completed",
     "duration_s": 34.0, "failed_step": "", "reason": ""},
    {"start_time": 1793443500.0, "direction": "A_TO_B", "mode": "manual", "status": "incomplete",
     "duration_s": None, "failed_step": "", "reason": ""},
]


class Ros:
    def __init__(self, rows):
        self.rows = rows
        self.calls = []

    def cycle_history(self, limit):
        self.calls.append(limit)
        return self.rows

    def telemetry_directory(self):
        return "/tmp/telemetry"


class HistoryPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_summary_ignores_running_cycle(self):
        numbers = summarize_rows(ROWS)
        self.assertEqual(numbers["count"], 3)
        self.assertAlmostEqual(numbers["success_pct"], 200.0 / 3.0)
        self.assertAlmostEqual(numbers["mean_cycle_s"], 32.0)
        self.assertEqual(summarize_rows([])["success_pct"], None)

    def test_refresh_fills_table_from_backend(self):
        ros = Ros(ROWS)
        panel = HistoryPanel(ros)
        panel.refresh()
        self.assertEqual(ros.calls, [HistoryPanel.LIMIT])
        self.assertEqual(panel.table.rowCount(), 4)
        self.assertEqual(panel.table.item(0, 1).text(), "B → A")
        self.assertEqual(panel.table.item(1, 3).text(), "Lỗi")
        self.assertEqual(panel.table.item(1, 5).toolTip(), "controller rejected MoveLinear")
        self.assertEqual(panel.success_value.text(), "67 %")
        self.assertIn("/tmp/telemetry", panel.path_label.text())

    def test_backend_without_telemetry_is_tolerated(self):
        panel = HistoryPanel(object())
        panel.refresh()
        self.assertEqual(panel.table.rowCount(), 0)
        self.assertEqual(panel.count_value.text(), "0")


if __name__ == "__main__":
    unittest.main()
