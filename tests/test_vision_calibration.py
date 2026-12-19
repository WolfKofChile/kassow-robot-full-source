import unittest

import numpy as np

from kr810_gui.vision.calibration import CameraIntrinsics, PlanarHomography


class IntrinsicsTests(unittest.TestCase):
    def test_round_trip(self):
        cam = CameraIntrinsics(fx=600.0, fy=600.0, cx=320.0, cy=240.0, width=640, height=480)
        u, v = cam.normalized_to_pixel(0.25, 0.5)
        self.assertEqual((u, v), (160.0, 240.0))
        self.assertEqual(cam.pixel_to_normalized(u, v), (0.25, 0.5))
        x, y = cam.pixel_to_ray(320.0, 240.0)
        self.assertEqual((x, y), (0.0, 0.0))

    def test_rejects_bad_values(self):
        with self.assertRaises(ValueError):
            CameraIntrinsics(fx=0.0, fy=600.0, cx=0, cy=0, width=640, height=480)


class HomographyTests(unittest.TestCase):
    def test_identity_scale(self):
        h = PlanarHomography(np.diag([2.0, 3.0, 1.0]))
        self.assertEqual(h.image_to_plane(10.0, 10.0), (20.0, 30.0))

    def test_from_correspondences_recovers_known_mapping(self):
        true = np.array([[0.5, 0.02, 100.0], [-0.01, 0.48, -250.0], [1e-5, 2e-5, 1.0]])
        image = [(0, 0), (640, 0), (640, 480), (0, 480), (320, 240)]
        plane = []
        for u, v in image:
            p = true @ np.array([u, v, 1.0])
            plane.append((p[0] / p[2], p[1] / p[2]))
        h = PlanarHomography.from_correspondences(image, plane)
        for (u, v), (x, y) in zip(image, plane):
            px, py = h.image_to_plane(u, v)
            self.assertAlmostEqual(px, x, places=4)
            self.assertAlmostEqual(py, y, places=4)

    def test_needs_four_points_and_non_degenerate_matrix(self):
        with self.assertRaises(ValueError):
            PlanarHomography.from_correspondences([(0, 0), (1, 0), (1, 1)], [(0, 0), (1, 0), (1, 1)])
        with self.assertRaises(ValueError):
            PlanarHomography(np.zeros((3, 3)))

    def test_is_not_wired_to_motion(self):
        import inspect
        import kr810_gui.vision.calibration as module
        self.assertIn("not wired to robot motion", inspect.getsource(module))


if __name__ == "__main__":
    unittest.main()
