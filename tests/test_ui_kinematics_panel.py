"""Kinematics tab: read-only DH table and observer-only pose capture (Qt offscreen).

The DH table is display-only. The capture card reads joints/TCP from a fake
read-only backend with an injected clock and writes only into a temporary
directory; any other backend access is recorded by the fake and fails.
"""

import inspect
import tempfile
import unittest
from pathlib import Path

from PySide6.QtWidgets import QAbstractItemView, QApplication

from kr810_gui.kinematics import load_kr810_chain, standard_dh
from kr810_gui.kinematics.validation import load_telemetry_poses
from kr810_gui.ui import main_window
from kr810_gui.ui.kinematics_panel import COLUMNS, KinematicsPanel, dh_table_rows
from tests.test_pose_capture import FakeRos as _ReadOnlyRos


FakeRos = _ReadOnlyRos  # read-only getters; records (and fails on) any other access


class DhTableFormattingTests(unittest.TestCase):
    """Pure formatting, no Qt."""

    @classmethod
    def setUpClass(cls):
        chain = load_kr810_chain()
        cls.rows = dh_table_rows(standard_dh(chain)[0], chain)

    def test_one_formatted_row_per_joint(self):
        self.assertEqual(len(self.rows), 7)
        self.assertTrue(all(len(row) == len(COLUMNS) for row in self.rows))

    def test_values_are_formatted_in_mm_and_degrees(self):
        self.assertEqual(self.rows[0][:5], ("1", "0.000", "308.700", "50.000", "-90.000"))
        self.assertEqual(self.rows[2][:5], ("3", "180.000", "416.900", "40.000", "-90.000"))
        self.assertEqual(self.rows[6][:5], ("7", "0.000", "108.000", "0.000", "0.000"))

    def test_joint_limits_column(self):
        self.assertEqual(self.rows[1][5], "-70 … 180")
        self.assertEqual(self.rows[0][5], "-360 … 360")


class KinematicsPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_panel_shows_the_seven_row_dh_table_read_only(self):
        panel = KinematicsPanel()
        self.assertEqual(panel.table.rowCount(), 7)
        self.assertEqual(panel.table.columnCount(), len(COLUMNS))
        headers = [panel.table.horizontalHeaderItem(i).text() for i in range(len(COLUMNS))]
        self.assertEqual(tuple(headers), COLUMNS)
        self.assertEqual(panel.table.item(2, 2).text(), "416.900")
        self.assertEqual(panel.table.editTriggers(), QAbstractItemView.NoEditTriggers, "DH table must not be editable")

    def test_panel_states_convention_and_limits_of_the_model(self):
        text = KinematicsPanel().notes_text()
        self.assertIn("danh nghĩa", text)  # nominal, not calibrated
        self.assertIn("dụng cụ", text)  # tool (quick changer + 3FG25) not included
        self.assertIn("khung 7", text)  # flange frame

    def test_table_fits_the_fixed_tab_width(self):
        from kr810_gui.ui.kinematics_panel import TAB_WIDTH_PX

        self.assertIn("self.tabs.setFixedWidth(TOOL_COLUMN_PX)", inspect.getsource(main_window))
        self.assertEqual(main_window.TOOL_COLUMN_PX, TAB_WIDTH_PX)
        panel = KinematicsPanel()
        panel.resize(TAB_WIDTH_PX - 40, 600)  # scroll area + card margins
        panel.show()
        self.app.processEvents()
        columns = sum(panel.table.columnWidth(i) for i in range(len(COLUMNS)))
        self.assertLessEqual(columns, panel.table.viewport().width() + 1)
        panel.hide()

    def test_missing_model_is_reported_not_raised(self):
        panel = KinematicsPanel(model_path=Path("/nonexistent/kr810_missing.urdf"))
        self.assertEqual(panel.table.rowCount(), 0)
        self.assertIn("Không đọc được", panel.status_text())


class FakeClock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class PoseCaptureCardTests(unittest.TestCase):
    """Option A capture card: observer only, fake backend, temporary directory."""

    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.capture_dir = Path(self.tmp.name) / "pose_capture"
        self.ros = FakeRos()
        self.clock = FakeClock()

    def panel(self, ros="default"):
        return KinematicsPanel(ros=self.ros if ros == "default" else ros, capture_dir=self.capture_dir, clock=self.clock)

    def run_ticks(self, panel, count, *, period=0.05, each=None):
        for i in range(count):
            if each:
                each(i)
            panel.capture_tick()
            self.clock.now += period

    def test_without_backend_the_capture_is_disabled(self):
        panel = self.panel(ros=None)
        self.assertFalse(panel.capture_button.isEnabled())
        self.assertFalse(self.capture_dir.exists())

    def test_card_explains_that_the_pendant_moves_the_robot(self):
        text = self.panel().capture_hint_text()
        self.assertIn("Teach Pendant", text)
        self.assertIn("đứng yên", text)

    def test_capture_at_rest_writes_one_averaged_pose(self):
        panel = self.panel()
        self.assertFalse(self.capture_dir.exists(), "no file before the operator captures")
        panel.start_capture()
        self.assertTrue(panel.capture_active)
        self.assertFalse(panel.capture_button.isEnabled(), "no double start while sampling")
        self.run_ticks(panel, 14)
        self.assertFalse(panel.capture_active)
        self.assertFalse(panel._capture_timer.isActive())
        self.assertTrue(panel.capture_button.isEnabled())
        self.assertEqual(panel.capture_count, 1)
        files = list(self.capture_dir.glob("*/*.jsonl"))
        self.assertEqual(len(files), 1)
        self.assertIn(str(files[0]), panel.capture_status_text())
        poses = load_telemetry_poses([self.capture_dir])
        self.assertEqual(len(poses), 1)
        self.assertEqual(self.ros.commands, [])

    def test_motion_during_sampling_refuses_and_writes_nothing(self):
        panel = self.panel()
        panel.start_capture()

        def move(i):
            if i == 4:
                self.ros.joints[1] += 0.5  # pendant jog during the window

        self.run_ticks(panel, 14, each=move)
        self.assertFalse(panel.capture_active)
        self.assertEqual(panel.capture_count, 0)
        self.assertFalse(self.capture_dir.exists())
        self.assertIn("Chưa ghi", panel.capture_status_text())
        self.assertTrue(panel.capture_button.isEnabled())

    def test_busy_or_stale_robot_refuses_immediately(self):
        for attr, value in (("motion_busy", True), ("kord_live", False), ("tcp", None)):
            with self.subTest(attr):
                self.ros = FakeRos()
                setattr(self.ros, attr, value)
                panel = self.panel()
                panel.start_capture()
                panel.capture_tick()
                self.assertFalse(panel.capture_active)
                self.assertIn("Chưa ghi", panel.capture_status_text())
        self.assertFalse(self.capture_dir.exists())

    def test_second_pose_goes_to_the_same_file(self):
        panel = self.panel()
        panel.start_capture()
        self.run_ticks(panel, 14)
        self.ros.joints[0] += 30.0
        panel.start_capture()
        self.run_ticks(panel, 14)
        self.assertEqual(panel.capture_count, 2)
        self.assertEqual(len(list(self.capture_dir.glob("*/*.jsonl"))), 1)


class MainWindowWiringTests(unittest.TestCase):
    """Source contract: the read-only tab comes last of the fixed tabs."""

    def test_kinematics_tab_follows_history(self):
        source = inspect.getsource(main_window)
        self.assertIn("TAB_OPERATION, TAB_PROCESS, TAB_MANUAL, TAB_MQTT, TAB_HISTORY, TAB_KINEMATICS = range(6)", source)
        history = source.index('"Lịch sử")')
        kinematics = source.index('"Động học")')
        self.assertLess(history, kinematics)
        self.assertIn("KinematicsPanel(ros=self.ros", source)


if __name__ == "__main__":
    unittest.main()
