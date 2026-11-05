import unittest

import numpy as np

from kr810_gui.vision.types import BoundingBox, ClassCatalog, Detection, Frame, SNAPSHOT_STATES, VisionSnapshot


class BoundingBoxTests(unittest.TestCase):
    def test_pixels_and_center(self):
        box = BoundingBox(0.25, 0.5, 0.5, 0.25)
        self.assertEqual(box.to_pixels(640, 480), (160, 240, 480, 360))
        self.assertEqual(box.center(), (0.5, 0.625))

    def test_rejects_out_of_range(self):
        for args in ((-0.1, 0, 0.5, 0.5), (0.6, 0, 0.5, 0.5), (0, 0, 0, 0.5), (0, 0.8, 0.1, 0.3)):
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    BoundingBox(*args)

    def test_from_pixels_clamps_to_frame(self):
        box = BoundingBox.from_pixels(-10, 20, 650, 260, 640, 480)
        self.assertEqual(box.x, 0.0)
        self.assertAlmostEqual(box.x + box.w, 1.0)


class DetectionTests(unittest.TestCase):
    def test_fields_and_validation(self):
        det = Detection("box", 0.9, BoundingBox(0.1, 0.1, 0.2, 0.2), class_id=3, source="simulated")
        self.assertEqual(det.class_id, 3)
        with self.assertRaises(ValueError):
            Detection("box", 1.2, BoundingBox(0.1, 0.1, 0.2, 0.2))


class FrameTests(unittest.TestCase):
    def test_shape_validation_and_size(self):
        image = np.zeros((48, 64, 3), dtype=np.uint8)
        frame = Frame(image, seq=1, captured_at=10.0, wall_time=1.7e9, source_id="synthetic")
        self.assertEqual((frame.width, frame.height), (64, 48))
        self.assertEqual(frame.ground_truth, ())
        with self.assertRaises(ValueError):
            Frame(np.zeros((48, 64), dtype=np.uint8), 1, 0.0, 0.0, "x")
        with self.assertRaises(ValueError):
            Frame(np.zeros((48, 64, 3), dtype=np.float32), 1, 0.0, 0.0, "x")


class SnapshotTests(unittest.TestCase):
    def test_states_and_defaults(self):
        self.assertEqual(SNAPSHOT_STATES, ("idle", "running", "ended", "error", "stopped"))
        snap = VisionSnapshot(state="running", detector="null", source_id="synthetic")
        self.assertIsNone(snap.frame)
        self.assertEqual(snap.detections, ())
        self.assertEqual(snap.dropped_frames, 0)
        with self.assertRaises(ValueError):
            VisionSnapshot(state="weird", detector="null", source_id="x")


class ClassCatalogTests(unittest.TestCase):
    def test_labels_fall_back_for_unknown_ids(self):
        catalog = ClassCatalog(("box", "cup"))
        self.assertEqual(catalog.label(1), "cup")
        self.assertEqual(catalog.label(7), "class_7")
        self.assertEqual(ClassCatalog(()).label(0), "class_0")
        self.assertEqual(catalog.id_of("box"), 0)
        self.assertIsNone(catalog.id_of("bottle"))


if __name__ == "__main__":
    unittest.main()
