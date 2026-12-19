import unittest

from PySide6.QtGui import QColor, QImage
from PySide6.QtWidgets import QApplication, QLabel

from kr810_gui.ui.cell_view import CameraView, CellView
from kr810_gui.vision.types import BoundingBox, Detection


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
        self.assertIn("chưa được cấu hình", camera.empty_text())

    def test_detection_rejects_out_of_range_boxes(self):
        with self.assertRaises(ValueError):
            BoundingBox(0.9, 0.9, 0.5, 0.5)


if __name__ == "__main__":
    unittest.main()
