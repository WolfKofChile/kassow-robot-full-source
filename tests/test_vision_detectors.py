import sys
import unittest

from kr810_gui.settings.vision import load_vision_config
from kr810_gui.vision.detectors import DetectorUnavailable, NullDetector, SimulatedDetector, make_detector
from kr810_gui.vision.sources import SyntheticSource


def frame():
    source = SyntheticSource(width=160, height=90)
    source.open()
    return source.read()


class DetectorTests(unittest.TestCase):
    def test_null_detector_returns_nothing(self):
        detector = NullDetector()
        detector.load()
        self.assertEqual(detector.detect(frame()), ())
        self.assertEqual(detector.name, "null")

    def test_simulated_detector_returns_ground_truth_marked_simulated(self):
        detector = SimulatedDetector()
        detector.load()
        detections = detector.detect(frame())
        self.assertEqual(len(detections), 1)
        self.assertEqual(detections[0].source, "simulated")
        self.assertIn("giả lập", detections[0].label)

    def test_simulated_detector_applies_confidence_threshold(self):
        detector = SimulatedDetector(confidence=1.0)
        self.assertEqual(len(detector.detect(frame())), 1)  # ground truth confidence is 1.0

    def test_factory_and_v2_runtimes_are_unavailable_in_app_env(self):
        self.assertIsInstance(make_detector(load_vision_config({})), NullDetector)
        self.assertIsInstance(make_detector(load_vision_config({"KR810_VISION_DETECTOR": "simulated"})),
                              SimulatedDetector)
        for name in ("ultralytics", "onnx"):
            with self.subTest(name=name):
                with self.assertRaises(DetectorUnavailable) as ctx:
                    make_detector(load_vision_config({"KR810_VISION_DETECTOR": name}))
                self.assertIn("V2", str(ctx.exception))
        for module in ("ultralytics", "torch", "onnxruntime"):
            self.assertNotIn(module, sys.modules)


if __name__ == "__main__":
    unittest.main()
