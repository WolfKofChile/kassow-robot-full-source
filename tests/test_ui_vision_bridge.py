"""Vision → GUI bridge (offscreen Qt, synthetic source only, no real camera)."""

import time
import unittest

import numpy as np
from PySide6.QtCore import QCoreApplication
from PySide6.QtGui import QColor
from PySide6.QtWidgets import QApplication

from kr810_gui.settings.vision import load_vision_config
from kr810_gui.ui.cell_view import CameraView
from kr810_gui.ui.vision_bridge import VisionController, bgr_to_qimage


def pump(predicate, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        QCoreApplication.processEvents()
        if predicate():
            return True
        time.sleep(0.01)
    return False


class ImageConversionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_bgr_becomes_rgb_and_is_copied(self):
        image = np.zeros((2, 3, 3), dtype=np.uint8)
        image[0, 0] = (0, 0, 255)  # BGR red
        qimage = bgr_to_qimage(image)
        self.assertEqual((qimage.width(), qimage.height()), (3, 2))
        self.assertEqual(QColor(qimage.pixel(0, 0)).getRgb()[:3], (255, 0, 0))
        image[0, 0] = (255, 0, 0)
        self.assertEqual(QColor(qimage.pixel(0, 0)).getRgb()[:3], (255, 0, 0))


class ControllerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.camera = CameraView()
        self.chips = []
        self.logs = []
        def record(item):
            from kr810_gui.ui.vision_bridge import chip_value
            self.chips.append(item if isinstance(item, tuple) else chip_value(item))

        self.controller = VisionController(self.camera, set_chip=record, log=self.logs.append)

    def tearDown(self):
        self.controller.stop()

    def test_synthetic_simulated_reaches_camera_view_on_gui_thread(self):
        config = load_vision_config({"KR810_VISION_SOURCE": "synthetic", "KR810_VISION_DETECTOR": "simulated",
                                     "KR810_VISION_CAPTURE_FPS": "30", "KR810_VISION_UI_FPS": "30"})
        self.assertTrue(self.controller.start(config))
        self.assertTrue(pump(lambda: self.camera.has_frame() and self.camera.detections()))
        self.assertIn("giả lập", self.camera.detections()[0].label)
        value, state, _tooltip = self.chips[-1]
        self.assertIn("fps", value)
        self.assertIn("giả lập", value)
        self.assertEqual(state, "warn")  # simulated data is never shown as a healthy real camera
        self.controller.stop()
        self.assertFalse(self.controller.running)
        pump(lambda: self.chips[-1][0] == "Dừng")
        self.assertEqual(self.chips[-1][0], "Dừng")

    def test_snapshots_from_a_previous_pipeline_are_ignored(self):
        from kr810_gui.vision.types import VisionSnapshot
        config = load_vision_config({"KR810_VISION_SOURCE": "synthetic", "KR810_VISION_DETECTOR": "simulated"})
        self.assertTrue(self.controller.start(config))
        old_token = self.controller.current_token
        self.controller.stop()
        self.assertTrue(self.controller.start(config))
        before = self.controller.last_snapshot
        stale = VisionSnapshot(state="running", detector="old", source_id="old", fps=99.0)
        self.controller.bridge.submit((old_token, stale))
        QCoreApplication.processEvents()
        self.assertIsNot(self.controller.last_snapshot, stale)
        self.assertIs(self.controller.last_snapshot, before)

    def test_v2_detector_is_reported_not_raised(self):
        config = load_vision_config({"KR810_VISION_SOURCE": "synthetic", "KR810_VISION_DETECTOR": "ultralytics"})
        self.assertFalse(self.controller.start(config))
        self.assertEqual(self.chips[-1][1], "bad")
        self.assertTrue(any("V2" in line for line in self.logs))

    def test_usb_without_permission_is_refused_without_opening(self):
        config = load_vision_config({"KR810_VISION_SOURCE": "usb:0"})
        self.assertFalse(self.controller.start(config))
        self.assertEqual(self.chips[-1][1], "bad")
        self.assertTrue(any("KR810_VISION_ALLOW_USB" in line for line in self.logs))

    def test_disabled_config_does_nothing(self):
        self.assertFalse(self.controller.start(load_vision_config({})))
        self.assertEqual(self.chips, [])
        self.assertFalse(self.controller.running)


if __name__ == "__main__":
    unittest.main()


class WiringTests(unittest.TestCase):
    def test_main_window_stops_vision_on_close_and_hides_chip_until_used(self):
        import inspect
        import kr810_gui.ui.main_window as main_window
        source = inspect.getsource(main_window.RobotGUI)
        self.assertIn("def closeEvent", source)
        self.assertIn("self.vision.stop()", source)
        self.assertIn('self.chip_camera = StatusChip("Camera")', source)
        self.assertIn("self.chip_camera.hide()", source)

    def test_offline_launcher_vision_flags_set_environment(self):
        from kr810_gui.offline.__main__ import apply_vision_args, parse_args
        env = {}
        apply_vision_args(parse_args(["--vision", "synthetic", "--detector", "simulated"]), env)
        self.assertEqual(env["KR810_VISION_SOURCE"], "synthetic")
        self.assertEqual(env["KR810_VISION_DETECTOR"], "simulated")
        self.assertEqual(env["KR810_VISION_ALLOW_USB"], "0")  # the offline launcher never opens a camera
        inherited = {"KR810_VISION_SOURCE": "usb:0", "KR810_VISION_ALLOW_USB": "1"}
        apply_vision_args(parse_args([]), inherited)  # offline without --vision: vision off, never a camera
        self.assertEqual(inherited["KR810_VISION_SOURCE"], "")
        self.assertEqual(inherited["KR810_VISION_ALLOW_USB"], "0")
        with self.assertRaises(SystemExit):
            parse_args(["--vision", "usb:0"])


class OverlayStateTests(unittest.TestCase):
    def test_overlay_state_matches_chip_for_simulated_data(self):
        from kr810_gui.ui.vision_bridge import chip_value, overlay_state
        from kr810_gui.vision.types import VisionSnapshot
        snap = VisionSnapshot(state="running", detector="simulated", source_id="synthetic", fps=15.0)
        self.assertEqual(overlay_state(snap), chip_value(snap)[1])
        self.assertEqual(overlay_state(snap), "warn")
        real = VisionSnapshot(state="running", detector="null", source_id="file:clip.avi", fps=15.0)
        self.assertEqual(overlay_state(real), "ok")


class CompactChipTests(unittest.TestCase):
    def test_compact_chip_keeps_state_and_tooltip(self):
        from kr810_gui.ui.vision_bridge import chip_value
        from kr810_gui.vision.types import VisionSnapshot
        snap = VisionSnapshot(state="running", detector="simulated", source_id="synthetic", fps=15.0)
        full, compact = chip_value(snap), chip_value(snap, compact=True)
        self.assertIn("giả lập", full[0])
        self.assertNotIn("giả lập", compact[0])
        self.assertEqual(compact[1], "warn")
        self.assertIn("giả lập", compact[2].lower())
