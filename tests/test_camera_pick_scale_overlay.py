"""Scale fit from robot moves and the overlay geometry (pure math, real numbers)."""

import dataclasses
import tempfile
import unittest

import numpy as np

from kr810_gui.camera_pick.calibration import load_calibration
from kr810_gui.camera_pick.overlay import overlay_points
from kr810_gui.camera_pick.scale_fit import check_scale, fit_px_per_mm
from tests.test_camera_pick_calibration import CAL, write

BASE = (607.6, 361.8)  # 07/12 capture at (109, -720, 390)
SHOTS = [((10, 0), (634.2, 361.2)), ((-10, 0), (582.0, 361.8)), ((0, -10), (608.7, 389.7)), ((0, 10), (607.5, 335.1))]


class ScaleFitTests(unittest.TestCase):
    def test_real_0712_shots(self):
        fit = fit_px_per_mm([m for m, _ in SHOTS], [p for _, p in SHOTS], BASE)
        np.testing.assert_allclose(fit.px_per_mm, [[2.609, -0.061], [-0.030, -2.730]], atol=0.01)
        self.assertLess(fit.residual_px, 1.0)
        np.testing.assert_allclose(fit.mm_per_px, np.linalg.inv(fit.px_per_mm))
        self.assertIsNone(check_scale(fit))

    def test_noisy_synthetic(self):
        A = np.array([[2.68, 0.02], [-0.03, -2.76]])
        rng = np.random.default_rng(1)
        moves = [(10, 0), (-10, 0), (0, 10), (0, -10)]
        pix = [tuple(np.array([900.0, 330.0]) + A @ m + rng.normal(0, 0.2, 2)) for m in moves]
        fit = fit_px_per_mm(moves, pix, (900.0, 330.0))
        np.testing.assert_allclose(fit.px_per_mm, A, atol=0.05)

    def test_long_moves_beat_short_moves(self):
        """Spec 2026-12-09 §4: +-40 mm moves with 0.3 px noise: RMS scale error < 0.3 %, angle < 0.2 deg."""
        A = np.array([[2.6975, -0.0113], [0.0092, -2.723]])   # long-move measurement of 09/12 15:08-15:15
        rng = np.random.default_rng(7)

        def rms(moves, trials=400):
            scale, angle = [], []
            for _ in range(trials):
                pix = [tuple(np.array([640.0, 347.0]) + A @ m + rng.normal(0, 0.3, 2)) for m in moves]
                fit = fit_px_per_mm(moves, pix, np.array([640.0, 347.0]) + rng.normal(0, 0.3, 2))
                scale += list(np.linalg.norm(fit.px_per_mm, axis=0) / np.linalg.norm(A, axis=0) - 1.0)
                angle += [np.degrees(np.arctan2(*fit.px_per_mm[::-1, k]) - np.arctan2(*A[::-1, k])) for k in (0, 1)]
            return float(np.sqrt(np.mean(np.square(scale)))), float(np.sqrt(np.mean(np.square(angle))))
        long_scale, long_angle = rms([(40, 0), (-40, 0), (0, 40), (0, -40)])
        short_scale, short_angle = rms([(10, 0), (-10, 0), (0, 10), (0, -10)])
        self.assertLess(long_scale, 0.003)
        self.assertLess(long_angle, 0.2)
        self.assertGreater(short_scale, 3.0 * long_scale)    # four times the lever arm
        self.assertGreater(short_angle, 3.0 * long_angle)

    def test_check_scale_rejections(self):
        def fit_of(A, noise=0.0):
            moves = [(10, 0), (-10, 0), (0, 10), (0, -10)]
            pix = [tuple(np.array([600.0, 360.0]) + np.asarray(A) @ m + (noise if i == 0 else 0.0))
                   for i, m in enumerate(moves)]
            return fit_px_per_mm(moves, pix, (600.0, 360.0))
        self.assertIn("scale", check_scale(fit_of([[1.1, 0], [0, -1.1]])))          # 0.9 mm/px
        skew = 2.7 * np.array([[1.0, np.cos(np.radians(60))], [0.0, -np.sin(np.radians(60))]])
        self.assertIn("angle", check_scale(fit_of(skew)))
        self.assertIn("residual", check_scale(fit_of([[2.7, 0], [0, -2.7]], noise=6.0)))


class OverlayTests(unittest.TestCase):
    def test_v3_geometry(self):
        with tempfile.TemporaryDirectory() as tmp:
            cal = load_calibration(write(CAL, tmp))
        A = np.array([[2.6844, 0.0226], [-0.0280, -2.7587]])
        cal = dataclasses.replace(cal, reference_pixel=np.array([905.6, 330.5]), px_per_mm=A,
                                  mm_per_px=np.linalg.inv(A), capture_tcp=np.array([142.03, -707.97, 390.03]),
                                  pick_tcp=np.array([41.22, -791.59, 95.0]))
        pts = overlay_points(cal, disc_pixel=(734.7, 352.0))
        np.testing.assert_allclose(pts["gripper_axis"], [633.1, 564.0], atol=0.2)
        np.testing.assert_allclose(pts["fixed_move_mm"], [-100.8, -83.6], atol=0.05)
        np.testing.assert_allclose(pts["camera_centre"], [640.0, 360.0])
        np.testing.assert_allclose(pts["reference"], [905.6, 330.5])
        np.testing.assert_allclose(pts["x_dir"], -A[:, 0])
        self.assertEqual(len(pts["offset_mm"]), 2)
        self.assertAlmostEqual(pts["pick_tcp"][2], 95.0)
        self.assertTrue(pts["verified"])
        self.assertIsNone(overlay_points(cal)["disc"])
        # camera-centre frame: gripper axis seen from the camera centre, and the disc from the camera centre
        M = np.linalg.inv(A)
        gripper = -((cal.pick_tcp[:2] - cal.capture_tcp[:2]) + M @ (np.array([905.6, 330.5]) - [640.0, 360.0]))
        np.testing.assert_allclose(pts["gripper_from_camera_mm"], gripper, atol=1e-6)
        np.testing.assert_allclose(pts["gripper_from_camera_mm"],
                                   M @ (np.array([640.0, 360.0]) - pts["gripper_axis"]), atol=1e-6)
        np.testing.assert_allclose(pts["disc_from_camera_mm"], M @ (np.array([640.0, 360.0]) - [734.7, 352.0]))
        self.assertIsNone(overlay_points(cal)["disc_from_camera_mm"])

    def test_full_screen_axes_and_disc_projection(self):
        with tempfile.TemporaryDirectory() as tmp:
            cal = load_calibration(write(CAL, tmp))
        pts = overlay_points(cal, disc_pixel=(533.7, 286.8))
        c = pts["camera_centre"]
        for key, vec in (("x_axis", pts["x_dir"]), ("y_axis", pts["y_dir"])):
            neg, pos = pts[key]
            u = np.asarray(vec) / np.linalg.norm(vec)
            for end in (neg, pos):  # on the line through the centre, on the image border
                self.assertAlmostEqual(float(np.cross(u, end - c)), 0.0, places=6)
                self.assertTrue(min(end[0], end[1], 1280 - end[0], 720 - end[1]) < 1e-6, end)
            self.assertGreater(float(np.dot(pos - c, u)), 0.0)    # second end = positive direction
        rel = pts["disc_from_camera_mm"]
        # disc = centre + X part + Y part: each foot is the disc slid along the other robot axis
        np.testing.assert_allclose(pts["disc_on_x"] + (pts["disc_on_y"] - c), pts["disc"], atol=0.05)
        np.testing.assert_allclose(pts["disc_on_x"], c + rel[0] * pts["x_dir"])
        np.testing.assert_allclose(pts["disc_on_y"], c + rel[1] * pts["y_dir"])
        self.assertIsNone(overlay_points(cal)["disc_on_x"])
        tilt = pts["axes_tilt_deg"]
        self.assertTrue(all(0.0 <= t <= 45.0 for t in tilt))

    def test_axis_helpers(self):
        from kr810_gui.camera_pick.overlay import axes_tilt_deg, axis_segment
        np.testing.assert_allclose(axis_segment((640, 360), (-2.0, 0.0), (1280, 720)), [[1280, 360], [0, 360]])
        np.testing.assert_allclose(axis_segment((640, 360), (0.0, 3.0), (1280, 720)), [[640, 0], [640, 720]])
        np.testing.assert_allclose(axes_tilt_deg((-1.0, 0.0), (0.0, 1.0)), (0.0, 0.0))
        x, y = axes_tilt_deg((np.cos(np.radians(3)), np.sin(np.radians(3))), (np.sin(np.radians(2)), np.cos(np.radians(2))))
        self.assertAlmostEqual(x, 3.0)
        self.assertAlmostEqual(y, 2.0)
        self.assertAlmostEqual(axes_tilt_deg((0.0, 1.0), (1.0, 0.0))[0], 0.0)   # camera turned 90 deg: still aligned

    def test_disc_at_the_gripper_axis_is_the_gripper_offset(self):
        with tempfile.TemporaryDirectory() as tmp:
            cal = load_calibration(write(CAL, tmp))
        axis = overlay_points(cal)["gripper_axis"]
        pts = overlay_points(cal, disc_pixel=axis)
        np.testing.assert_allclose(pts["disc_from_camera_mm"], pts["gripper_from_camera_mm"], atol=1e-9)


if __name__ == "__main__":
    unittest.main()
