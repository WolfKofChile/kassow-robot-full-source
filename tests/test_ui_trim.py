"""Wider tool column, fitted comparison photo and shorter copy (demo docs/superpowers/specs/2026-12-19-ui-trim-demo.html)."""

import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtGui import QColor, QImage
from PySide6.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget

from kr810_gui.offline.backend import OfflineBackend
from kr810_gui.runtime.mqtt_flow_config import MqttFlowConfigRepository
from kr810_gui.ui import calibration_check_panel as C
from kr810_gui.ui.theme import STYLE_SHEET

APP = QApplication.instance() or QApplication([])


def texts(widget):
    return [w.text() for w in widget.findChildren(QLabel)]


def photo(path, shade):
    image = QImage(1280, 720, QImage.Format_RGB32)
    image.fill(QColor(shade, shade, shade))
    image.save(str(path))
    return str(path)


class TrimCase(unittest.TestCase):
    def setUp(self):
        self.dir = Path(tempfile.mkdtemp())
        self.backend = OfflineBackend(time_scale=50.0, process_dir=self.dir / "p",
                                      mqtt_flow_repository=MqttFlowConfigRepository(self.dir / "f.json"))
        self.addCleanup(self.backend.shutdown)


class ToolColumnTests(TrimCase):
    def test_run_tab_fits_the_440_px_column_with_its_scroll_bar(self):
        import kr810_gui.visualization.viewer as viewer
        from kr810_gui.ui import main_window
        self.assertEqual(main_window.TOOL_COLUMN_PX, 440)
        with patch.object(viewer.RobotModelWidget, "_init_vtk", lambda self: None):
            window = main_window.RobotGUI(self.backend)
        self.addCleanup(window.close)
        window.resize(1366, 768)
        window.show()
        APP.processEvents()
        window.update_status(self.backend._status_dict())
        APP.processEvents()
        self.assertEqual(window.tabs.width(), 440)
        scroll = window.run_panel.scroll
        self.assertTrue(scroll.verticalScrollBar().isVisible())       # the case that used to clip
        self.assertLessEqual(scroll.widget().minimumSizeHint().width(), scroll.viewport().width())
        self.assertNotIn("Kassow KR810 · OnRobot 3FG25 · Xuất / Nhập hàng", texts(window))
        self.assertNotIn(True, ["Giữ E-STOP" in t for t in texts(window)])
        self.assertIn(True, ["Không phải E-STOP." in t for t in texts(window)])

    def test_kinematics_uses_the_same_width(self):
        from kr810_gui.ui import kinematics_panel, main_window
        self.assertEqual(kinematics_panel.TAB_WIDTH_PX, main_window.TOOL_COLUMN_PX)


class ComparePhotoTests(TrimCase):
    def test_compare_image_shows_the_whole_frame_with_the_band_boxed(self):
        a, b = photo(self.dir / "a.png", 200), photo(self.dir / "b.png", 200)
        image = C.compare_image(a, b, [0, 105], 400)
        self.assertEqual((image.width(), image.height()), (400, 225))
        plain = C.strip_overlay(a, b, [0, 720], width=400)
        self.assertLess(QColor(image.pixel(200, 200)).value(), QColor(plain.pixel(200, 200)).value())
        self.assertEqual(QColor(image.pixel(1, 1)).name(), "#facc15")
        self.assertIsNone(C.compare_image(str(self.dir / "missing.png"), b, [0, 105], 400))

    def test_the_comparison_photo_fits_the_card(self):
        host = QWidget()
        host.setStyleSheet(STYLE_SHEET)
        layout = QVBoxLayout(host)
        panel = C.CalibrationCheckPanel(self.backend, host)
        layout.addWidget(panel.widget)
        host.resize(420, 1400)
        host.show()
        self.addCleanup(host.close)
        old, now = photo(self.dir / "old.png", 120), photo(self.dir / "now.png", 160)
        result = {"passed": True, "summary": "ĐẠT · nền lệch 0.12 mm", "at": "2026-12-19 10:00:00",
                  "target": "disc", "photos": [now], "calibration_photo": old, "rows": [0, 105],
                  "background": {"ok": True, "shift": 0.12, "match": 0.93}}
        panel.render({"calibration_check": {"target": "disc", "results": {"disc": {"on_site": result}}}})
        APP.processEvents()
        strip = panel.strip
        self.assertEqual(strip.pixmap().width(), strip.width())
        self.assertGreaterEqual(strip.height(), strip.pixmap().height())
        self.assertGreater(strip.pixmap().height(), 150)              # the whole frame, not a 28 px band
        self.assertEqual(panel.compare_label.text(), "ĐẠT · lệch 0.12 mm · khớp 0.93 · 19/12 10:00 · đỏ cũ, xanh nay")

    def test_empty_hint_lines_take_no_room(self):
        from kr810_gui.ui.combined_wizard_card import CombinedWizardCard
        panel = C.CalibrationCheckPanel(self.backend)
        panel.render({})
        self.assertTrue(panel.message.isHidden())
        panel.render({"calibration_check": {"target": "disc", "message": "Đang chụp…"}})
        self.assertFalse(panel.message.isHidden())
        card = CombinedWizardCard(self.backend)
        card.render({}, False)
        self.assertTrue(card.message.isHidden())

    def test_background_error_is_in_vietnamese(self):
        panel = C.CalibrationCheckPanel(self.backend)
        with patch.object(self.backend, "camera_calibration_history",
                          return_value={"state": "error: vision worker is not running", "rows": []}):
            panel.render({})
        self.assertEqual(panel.history_label.text(), "Chưa so được ảnh nền: camera chưa chạy")


class CopyTests(TrimCase):
    def test_camera_chip_says_the_camera_is_not_running_once(self):
        from kr810_gui.ui.camera_pick_panel import CameraPickPanel
        self.backend.camera_pick_enabled = True
        panel = CameraPickPanel(self.backend)
        panel.render(self.backend._status_dict())
        self.assertEqual(panel.status_label.text(), "Camera chưa chạy")
        self.assertTrue(panel.reason_label.isHidden())

    def test_history_and_kinematics_copy(self):
        from kr810_gui.ui.history_panel import HistoryPanel
        from kr810_gui.ui.kinematics_panel import KinematicsPanel
        with patch.object(self.backend, "telemetry_directory", return_value=None, create=True):
            history = HistoryPanel(self.backend)
        self.assertEqual(history.path_label.text(), "Chưa bật ghi lịch sử.")
        kinematics = KinematicsPanel(ros=None)
        shown = texts(kinematics)
        self.assertIn("BẢNG DH", shown)
        self.assertNotIn(True, ["FK khớp" in t for t in shown])
        self.assertNotIn(True, ["DANH NGHĨA" in t for t in shown])

    def test_readiness_card_has_no_footnote(self):
        from kr810_gui.ui.readiness_panel import ReadinessPanel
        host = QWidget()
        panel = ReadinessPanel(host)
        self.assertNotIn(True, ["E-STOP" in t for t in texts(panel.frame)])


if __name__ == "__main__":
    unittest.main()
