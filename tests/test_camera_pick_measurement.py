"""Measurement summary: only fresh frames with exactly one whole disc count."""

import tempfile
import unittest

import numpy as np

from kr810_gui.camera_pick.calibration import load_calibration
from kr810_gui.camera_pick.measurement import MeasurementRejected, summarize
from tests.test_camera_pick_calibration import CAL, write

T0 = 1000.0


def frame(x, y, t=T0 + 1.0, conf=0.9, partial=False, extra=None):
    picks = [{"x": x, "y": y, "source": "hub", "conf": conf, "partial": partial, "disc_radius_px": 84.0}]
    if extra:
        picks.append(extra)
    return {"captured_at": t, "picks": picks}


class SummaryTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cal = load_calibration(write(CAL, tmp.name))
        rng = np.random.default_rng(0)
        self.good = [frame(749.5 + rng.normal(0, 0.15), 321.9 + rng.normal(0, 0.15), T0 + 0.1 * i) for i in range(1, 16)]

    def test_median_and_spread(self):
        m = summarize(self.good, self.cal, not_before=T0)
        np.testing.assert_allclose(m.pixel, [749.5, 321.9], atol=0.15)
        self.assertLess(m.spread_mm, 0.5)
        self.assertEqual((m.valid, m.total), (15, 15))

    def test_old_frames_never_used(self):
        stale = [frame(500.0, 500.0, T0 - 0.5) for _ in range(15)]
        m = summarize(stale + self.good, self.cal, not_before=T0)
        np.testing.assert_allclose(m.pixel, [749.5, 321.9], atol=0.15)
        self.assertEqual(m.total, 15)
        with self.assertRaises(MeasurementRejected):
            summarize(stale, self.cal, not_before=T0)

    def test_too_few_valid_frames(self):
        frames = self.good[:9] + [frame(749.5, 321.9, T0 + 2, conf=0.4) for _ in range(6)]
        with self.assertRaises(MeasurementRejected) as ctx:
            summarize(frames, self.cal, not_before=T0)
        self.assertIn("9/15", str(ctx.exception))

    def test_two_whole_discs_make_a_frame_invalid(self):
        other = {"x": 300.0, "y": 300.0, "source": "hub", "conf": 0.9, "partial": False, "disc_radius_px": 84.0}
        frames = [frame(749.5, 321.9, T0 + 1 + i, extra=other) for i in range(15)]
        with self.assertRaises(MeasurementRejected) as ctx:
            summarize(frames, self.cal, not_before=T0)
        self.assertIn("0/15", str(ctx.exception))

    def test_small_round_part_beside_the_disc_is_ignored(self):
        # Lab 2026-12-17 CAM_4_VERIFY_1: after the 67 mm verify move the bracket hole at the left belt edge
        # was seen as a whole disc (r 15 px, conf 0.504) next to the real one (r 82.9 px): 1/15 frames valid.
        bolt = {"x": 21.0, "y": 353.0, "source": "disc_circle", "conf": 0.504, "partial": False,
                "disc_radius_px": 15.0}
        frames = [frame(640.5, 359.6, T0 + 1 + i, extra=bolt) for i in range(15)]
        m = summarize(frames, self.cal, not_before=T0)
        self.assertEqual((m.valid, m.total), (15, 15))
        np.testing.assert_allclose(m.pixel, [640.5, 359.6])

    def test_second_disc_of_similar_size_still_refused(self):
        smaller = {"x": 300.0, "y": 300.0, "source": "hub", "conf": 0.9, "partial": False, "disc_radius_px": 50.0}
        frames = [frame(749.5, 321.9, T0 + 1 + i, extra=smaller) for i in range(15)]
        with self.assertRaises(MeasurementRejected) as ctx:
            summarize(frames, self.cal, not_before=T0)
        self.assertIn("0/15", str(ctx.exception))

    def test_nothing_in_view_says_so(self):
        frames = [{"captured_at": T0 + 1 + i, "picks": []} for i in range(15)]
        with self.assertRaises(MeasurementRejected) as ctx:
            summarize(frames, self.cal, not_before=T0)
        self.assertEqual(str(ctx.exception), "không thấy vật trong khung (0/15 khung) — khuôn trống?")

    def test_partial_disc_rejected(self):
        frames = [frame(749.5, 321.9, T0 + 1 + i, partial=True) for i in range(15)]
        with self.assertRaises(MeasurementRejected) as ctx:
            summarize(frames, self.cal, not_before=T0)
        self.assertIn("partial", str(ctx.exception))

    def test_spread_rejected(self):
        frames = [frame(749.5 + (3.0 if i % 2 else -3.0), 321.9, T0 + 1 + i) for i in range(15)]
        with self.assertRaises(MeasurementRejected) as ctx:
            summarize(frames, self.cal, not_before=T0)
        self.assertIn("spread", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
