import unittest

from PySide6.QtGui import QColor, QImage
from PySide6.QtWidgets import QApplication, QLabel, QWidget

from kr810_gui.ui.cell_view import CameraView, CellView
from kr810_gui.vision.types import BoundingBox, Detection
from kr810_gui.ui.process_controls import ProcessControls
from kr810_gui.ui.status_panel import render_status


class Ros:
    app_enabled = True

    def reset_task(self):
        self.reset_calls = getattr(self, "reset_calls", 0) + 1
        return True


def build(window=None):
    window = window or QWidget()
    window.ros = Ros()
    window.custom_dialog = None
    window.get_speed = lambda: 10.0
    window.set_speed = lambda _value: None
    window.load_phase1_points = lambda: {}
    window.open_custom = lambda: None
    window.start_pick_place = lambda *_a, **_k: None
    controls = ProcessControls(window)
    panel = controls.build_panel()
    return window, controls, panel


class PinnedFooterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_start_and_reset_live_outside_the_scrolling_area(self):
        window, controls, panel = build()
        self.assertIs(panel.parent(), window)
        self.assertFalse(controls.scroll.isAncestorOf(window.start_button))
        self.assertFalse(controls.scroll.isAncestorOf(window.reset_button))
        self.assertTrue(controls.footer.isAncestorOf(window.start_button))
        self.assertTrue(controls.footer.isAncestorOf(window.reset_button))

    def test_reset_becomes_the_primary_action_after_abort(self):
        window, _controls, _panel = build()
        render_status(window, {"process_state": "ABORTED", "app_enabled": True})
        self.assertEqual(window.reset_button.property("variant"), "reset")
        self.assertTrue(window.start_button.isHidden())
        render_status(window, {"process_state": "IDLE", "app_enabled": True})
        self.assertEqual(window.reset_button.property("variant"), "ghost")
        self.assertFalse(window.start_button.isHidden())

    def test_reset_button_still_calls_backend_reset(self):
        window, _controls, _panel = build()
        window.reset_button.click()
        self.assertEqual(window.ros.reset_calls, 1)

    def test_point_badges_follow_teaching_order_without_glyphs(self):
        window, controls, _panel = build()
        controls._refresh_phase1_ready_label()
        self.assertEqual(list(window.point_badges), ["A", "A'", "B", "B'"])
        for badge in window.point_badges.values():
            self.assertNotIn("✓", badge.text())


class CellViewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_switches_between_registered_views(self):
        view = CellView()
        model = QLabel("3D")
        view.add_view("model", "3D", model)
        view.add_view("camera", "Camera", CameraView())
        self.assertEqual(view.current_key(), "model")
        view.set_view("camera")
        self.assertEqual(view.current_key(), "camera")
        self.assertEqual(view.keys(), ["model", "camera"])

    def test_camera_view_paints_frame_and_detections(self):
        camera = CameraView()
        camera.resize(320, 240)
        frame = QImage(64, 48, QImage.Format_RGB32)
        frame.fill(QColor("#334455"))
        camera.set_frame(frame)
        camera.set_detections([Detection("box", 0.91, BoundingBox(0.1, 0.2, 0.3, 0.4))])
        camera.set_source_status("Camera giả lập · 30 fps", "ok")
        image = camera.grab()
        self.assertFalse(image.isNull())
        self.assertEqual(len(camera.detections()), 1)

    def test_camera_view_without_source_explains_observer_only(self):
        camera = CameraView()
        self.assertIn("chỉ quan sát", camera.empty_text())

    def test_detection_rejects_out_of_range_boxes(self):
        with self.assertRaises(ValueError):
            BoundingBox(0.9, 0.9, 0.5, 0.5)


if __name__ == "__main__":
    unittest.main()
