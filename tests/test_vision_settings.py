import unittest

from kr810_gui.settings.vision import VisionConfig, load_vision_config


class VisionSettingsTests(unittest.TestCase):
    def test_defaults_keep_vision_disabled(self):
        config = load_vision_config({})
        self.assertIsInstance(config, VisionConfig)
        self.assertEqual(config.source, "")
        self.assertFalse(config.enabled)
        self.assertFalse(config.allow_usb)
        self.assertEqual(config.detector, "null")
        self.assertEqual(config.classes, ())
        self.assertEqual(config.capture_fps, 15.0)
        self.assertEqual(config.ui_fps, 10.0)
        self.assertEqual(config.confidence, 0.25)
        self.assertTrue(config.loop)

    def test_full_configuration(self):
        config = load_vision_config({
            "KR810_VISION_SOURCE": "file:/data/cell.mp4",
            "KR810_VISION_CAPTURE_FPS": "30",
            "KR810_VISION_UI_FPS": "12.5",
            "KR810_VISION_DETECTOR": "simulated",
            "KR810_VISION_CLASSES": " box , bottle,cup ",
            "KR810_VISION_CONFIDENCE": "0.4",
            "KR810_VISION_LOOP": "0",
            "KR810_VISION_ALLOW_USB": "1",
            "KR810_VISION_MODEL": "/models/best.pt",
            "KR810_VISION_PYTHON": "/venv/bin/python",
        })
        self.assertTrue(config.enabled)
        self.assertEqual(config.source, "file:/data/cell.mp4")
        self.assertEqual(config.classes, ("box", "bottle", "cup"))
        self.assertEqual(config.capture_fps, 30.0)
        self.assertEqual(config.ui_fps, 12.5)
        self.assertFalse(config.loop)
        self.assertTrue(config.allow_usb)
        self.assertEqual(config.model_path, "/models/best.pt")
        self.assertEqual(config.worker_python, "/venv/bin/python")

    def test_invalid_values_fail_loudly(self):
        bad = (
            {"KR810_VISION_SOURCE": "rtsp://cam"},
            {"KR810_VISION_SOURCE": "file:"},
            {"KR810_VISION_SOURCE": "usb:abc"},
            {"KR810_VISION_CAPTURE_FPS": "0"},
            {"KR810_VISION_CAPTURE_FPS": "120"},
            {"KR810_VISION_UI_FPS": "-1"},
            {"KR810_VISION_CONFIDENCE": "1.5"},
            {"KR810_VISION_CLASSES": "box,,cup"},
            {"KR810_VISION_DETECTOR": "magic"},
            {"KR810_VISION_ALLOW_USB": "maybe"},
            {"KR810_VISION_CAPTURE_FPS": "nan"},
            {"KR810_VISION_UI_FPS": "inf"},
            {"KR810_VISION_CONFIDENCE": "nan"},
        )
        for env in bad:
            with self.subTest(env=env):
                with self.assertRaises(ValueError):
                    load_vision_config(env)

    def test_settings_module_does_not_import_vision_runtime(self):
        import inspect
        import kr810_gui.settings.vision as module
        source = inspect.getsource(module)
        for forbidden in ("ultralytics", "torch", "onnxruntime", "cv2", "PySide6"):
            self.assertNotIn(f"import {forbidden}", source)


if __name__ == "__main__":
    unittest.main()
