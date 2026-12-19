"""Wizard motion sequences (reference capture, scale measurement) with fakes."""

import tempfile
import unittest

import numpy as np

from kr810_gui.camera_pick.calibration import load_calibration
from kr810_gui.tasks.camera_pick_wizard import WizardMotions, WizardStop
from tests.test_camera_pick_calibration import CAL, write
from tests.test_camera_pick_task import FakeMotion, World, ok_line


class WizardMotionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cal = load_calibration(write(CAL, tmp.name))
        self.clock = [100.0]

    def make(self, *, aborted=None, fail_on=None, line_check=ok_line):
        self.motion = FakeMotion(self.cal, fail_on)
        self.world = World(self.cal, self.motion, (0.0, 0.0))  # disc exactly at the nominal pick point

        def clock():
            self.clock[0] += 0.01
            return self.clock[0]

        return WizardMotions(
            self.motion, measure=self.world.measure, get_tcp_pose=self.motion.tcp,
            get_joints=lambda: list(self.motion.joints), wait_settled=lambda: True, kord_live=lambda: True,
            line_check=line_check, aborted=aborted or (lambda: False), on_event=lambda e: None, clock=clock)

    def reference(self, w):
        return w.capture_reference(self.cal.pick_tcp, self.cal.approach_z, self.cal.capture_joints,
                                   self.cal.capture_tcp, self.cal.capture_rpy, self.cal.mm_per_px)

    def test_reference_happy_path(self):
        w = self.make()
        self.motion.pos = self.cal.pick_tcp.copy()
        result = self.reference(w)
        kinds = [c[0] for c in self.motion.calls]
        self.assertEqual(kinds, ["linear", "joint"])
        self.assertEqual(self.motion.calls[0][1], (142.0, -783.0, 195.0))  # straight up first
        np.testing.assert_allclose(result.pixel, self.cal.reference_pixel, atol=0.05)
        self.assertLess(result.spread_mm, 0.5)

    def test_reference_refused_when_not_at_the_recorded_pick(self):
        w = self.make()
        self.motion.pos = self.cal.pick_tcp + [0.8, 0.0, 0.0]
        with self.assertRaises(WizardStop) as ctx:
            self.reference(w)
        self.assertIn("pick", ctx.exception.reason)
        self.assertEqual(self.motion.calls, [])

    def test_reference_refused_when_disc_hidden(self):
        w = self.make()
        self.motion.pos = self.cal.pick_tcp.copy()
        original = self.world.measure
        self.world.measure = lambda nb, n, bg=False: [dict(f, picks=[]) for f in original(nb, n, bg)]
        w.measure = self.world.measure
        with self.assertRaises(WizardStop) as ctx:
            self.reference(w)
        self.assertIn("0/15", ctx.exception.reason)

    def test_scale_recovers_the_true_matrix(self):
        w = self.make()
        self.motion.pos = self.cal.capture_tcp.copy()
        fit = w.measure_scale(self.cal.capture_tcp, self.cal.capture_rpy, self.cal.reference_pixel, self.cal.mm_per_px)
        np.testing.assert_allclose(fit.px_per_mm, self.cal.px_per_mm, atol=1e-3)
        targets = [c[1] for c in self.motion.calls if c[0] == "linear"]
        self.assertEqual(len(targets), 8)  # 4 moves + 4 returns
        self.assertTrue(all(c[3] <= 10.0 for c in self.motion.calls if c[0] == "linear"))
        np.testing.assert_allclose(self.motion.pos, self.cal.capture_tcp, atol=1e-6)

    def test_scale_uses_the_given_moves(self):
        w = self.make()
        self.motion.pos = self.cal.capture_tcp.copy()
        moves = [(40.0, 0.0), (-30.0, 0.0), (0.0, 40.0), (0.0, -20.0)]
        fit = w.measure_scale(self.cal.capture_tcp, self.cal.capture_rpy, self.cal.reference_pixel, self.cal.mm_per_px,
                              moves)
        np.testing.assert_allclose(fit.px_per_mm, self.cal.px_per_mm, atol=1e-3)
        out = [np.round(np.asarray(c[1][:2]) - self.cal.capture_tcp[:2], 3).tolist()
               for c in self.motion.calls if c[0] == "linear"][0::2]
        self.assertEqual(out, [list(m) for m in moves])
        self.assertTrue(all(c[3] <= 10.0 for c in self.motion.calls if c[0] == "linear"))

    def test_scale_refused_away_from_the_capture_pose(self):
        w = self.make()
        self.motion.pos = self.cal.capture_tcp + [0.0, 30.0, 0.0]
        with self.assertRaises(WizardStop) as ctx:
            w.measure_scale(self.cal.capture_tcp, self.cal.capture_rpy, self.cal.reference_pixel, self.cal.mm_per_px)
        self.assertIn("capture pose", ctx.exception.reason)
        self.assertEqual(self.motion.calls, [])

    def test_scale_abort_stops_moving(self):
        state = {"n": 0}
        w = self.make(aborted=lambda: state["n"] >= 2)
        self.motion.pos = self.cal.capture_tcp.copy()
        original = self.motion.move_linear

        def counting(*a, **k):
            state["n"] += 1
            return original(*a, **k)
        self.motion.move_linear = counting
        with self.assertRaises(WizardStop) as ctx:
            w.measure_scale(self.cal.capture_tcp, self.cal.capture_rpy, self.cal.reference_pixel, self.cal.mm_per_px)
        self.assertEqual(ctx.exception.reason, "aborted")
        self.assertEqual(state["n"], 2)

    def test_scale_move_failure_stops(self):
        w = self.make(fail_on="SCALE")
        self.motion.pos = self.cal.capture_tcp.copy()
        with self.assertRaises(WizardStop):
            w.measure_scale(self.cal.capture_tcp, self.cal.capture_rpy, self.cal.reference_pixel, self.cal.mm_per_px)
        self.assertEqual(len([c for c in self.motion.calls if c[0] == "linear"]), 1)

    def test_bad_scale_refused(self):
        w = self.make()
        self.motion.pos = self.cal.capture_tcp.copy()
        original = self.world.measure
        calls = [0]

        def noisy(nb, n, bg=False):
            calls[0] += 1
            frames = original(nb, n, bg)
            if calls[0] == 2:
                for f in frames:
                    f["picks"][0]["x"] += 8.0
            return frames
        w.measure = noisy
        with self.assertRaises(WizardStop) as ctx:
            w.measure_scale(self.cal.capture_tcp, self.cal.capture_rpy, self.cal.reference_pixel, self.cal.mm_per_px)
        self.assertIn("residual", ctx.exception.reason)


if __name__ == "__main__":
    unittest.main()
