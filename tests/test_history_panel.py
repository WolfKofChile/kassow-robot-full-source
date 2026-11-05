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
        self.assertEqual(panel.table.item(1, 5).toolTip(), "STEP_2_DESCEND_A\ncontroller rejected MoveLinear")
        self.assertEqual(panel.success_value.text(), "67 %")
        self.assertIn("/tmp/telemetry", panel.path_label.text())

    def test_table_fits_the_tab_and_names_failed_step(self):
        from PySide6.QtCore import Qt

        panel = HistoryPanel(Ros(ROWS))
        panel.refresh()
        self.assertEqual(panel.table.horizontalScrollBarPolicy(), Qt.ScrollBarAlwaysOff)
        self.assertEqual(panel.table.item(1, 5).text(), "Bước 2/5")
        self.assertRegex(panel.table.item(0, 0).text(), r"^\d\d:\d\d:\d\d$")
        self.assertIn("/", panel.table.item(0, 0).toolTip())

    def test_failed_step_tooltip_parts_are_optional(self):
        rows = [
            {"start_time": 1.0, "direction": "A_TO_B", "mode": "manual", "status": "failed",
             "duration_s": 1.0, "failed_step": "PREFLIGHT_KORD", "reason": ""},
            {"start_time": 2.0, "direction": "A_TO_B", "mode": "manual", "status": "failed",
             "duration_s": 1.0, "failed_step": "", "reason": "watchdog"},
            {"start_time": 3.0, "direction": "A_TO_B", "mode": "manual", "status": "completed",
             "duration_s": 1.0, "failed_step": None, "reason": None},
        ]
        panel = HistoryPanel(Ros(rows))
        panel.refresh()
        self.assertEqual(panel.table.item(0, 5).toolTip(), "PREFLIGHT_KORD")
        self.assertEqual(panel.table.item(1, 5).toolTip(), "watchdog")
        self.assertEqual(panel.table.item(2, 5).toolTip(), "")
        self.assertEqual(panel.table.item(2, 5).text(), "")

    def test_telemetry_path_under_home_is_shortened(self):
        import os

        class HomeRos(Ros):
            def telemetry_directory(self):
                return os.path.join(os.path.expanduser("~"), ".local/share/kr810_control/telemetry")

        panel = HistoryPanel(HomeRos([]))
        self.assertIn("~/.local/share/kr810_control/telemetry", panel.path_label.text())

    def test_backend_without_telemetry_is_tolerated(self):
        panel = HistoryPanel(object())
        panel.refresh()
        self.assertEqual(panel.table.rowCount(), 0)
        self.assertEqual(panel.count_value.text(), "0")


if __name__ == "__main__":
    unittest.main()
