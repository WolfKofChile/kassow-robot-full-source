"""CameraPickTask sequencing and gates with a fake robot and a fake camera.

The fake camera renders the disc pixel from the true disc position with the
calibration itself (p = ref - M^-1 · ((W - N) - (R - C))), so a correct task
ends with the flange over the disc.
"""

import tempfile
import unittest
from types import SimpleNamespace

import numpy as np

from kr810_gui.camera_pick.calibration import camera_centre_shift, load_calibration
from kr810_gui.tasks.camera_pick import CameraPickTask
from tests.test_camera_pick_calibration import CAL, write


class FakeMotion:
    def __init__(self, cal, fail_on=None):
        self.cal = cal
        self.pos = np.array([0.0, -500.0, 600.0])
        self.rot = np.array([179.85, 0.02, -106.99])
        self.joints = [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
        self.calls = []
        self.fail_on = fail_on

    def move_joint(self, target, speed, name="Move"):
        self.calls.append(("joint", tuple(target), speed, name))
        if self.fail_on and self.fail_on in name:
            return False, "simulated failure"
        self.pos = self.cal.capture_tcp.copy()
        self.joints = list(target)
        return True, "arrived"

    def move_linear(self, pos, rot, speed, name="MoveLinear", no_progress_timeout_sec=None):
        self.calls.append(("linear", tuple(np.round(pos, 3)), tuple(rot), speed, name))
        if self.fail_on and self.fail_on in name:
            return False, "simulated failure"
        self.pos = np.array(pos, dtype=float)
        return True, "arrived"

    def tcp(self):
        return {"pos": list(self.pos), "rot": list(self.rot)}


class World:
    """True disc position; renders pixels the way the calibrated camera would."""

    def __init__(self, cal, motion, disc_offset, pixel_error=(0.0, 0.0)):
        self.cal, self.motion = cal, motion
        self.W = cal.pick_tcp[:2] + np.asarray(disc_offset, float)
        self.pixel_error = np.asarray(pixel_error, float)
        self.calls = []
        self.hook = None
        self.background = {"shift_px": [0.1, -0.2], "match": 0.95}  # what the worker reports

    def measure(self, not_before, frames, background=False):
        self.calls.append((not_before, frames, background))
        if self.hook:
            self.hook()
        R = self.motion.pos[:2]
        residual = (self.W - self.cal.pick_tcp[:2]) - (R - self.cal.capture_tcp[:2])
        p = self.cal.reference_pixel - self.cal.px_per_mm @ residual + self.pixel_error
        out = [{"captured_at": not_before + 0.01 * i,
                "picks": [{"x": p[0], "y": p[1], "source": "hub", "conf": 0.9, "partial": False,
                           "disc_radius_px": 84.0}]} for i in range(frames)]
        if background and self.background is not None:
            out[frames // 2]["background"] = dict(self.background)
        return out


def ok_line(*_args):
    return SimpleNamespace(ok=True, reason="", worst_condition=12.0, near_singular=False)


class TaskTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cal = load_calibration(write(CAL, tmp.name))
        self.clock = [5000.0]

    def make(self, offset, *, fail_on=None, pixel_error=(0.0, 0.0), line_check=ok_line, settled=True, aborted=None,
             speeds=None):
        self.motion = FakeMotion(self.cal, fail_on)
        self.world = World(self.cal, self.motion, offset, pixel_error)
        self.events = []
        self.settle_times = []

        def wait_settled():
            self.clock[0] += 0.5
            self.settle_times.append(self.clock[0])
            return settled

        def clock():
            self.clock[0] += 0.001
            return self.clock[0]

        return CameraPickTask(
            self.motion, self.cal, measure=self.world.measure, get_tcp_pose=self.motion.tcp,
            get_joints=lambda: list(self.motion.joints), wait_settled=wait_settled, kord_live=lambda: True,
            line_check=line_check, aborted=aborted or (lambda: False), on_event=self.events.append, clock=clock,
            speeds=speeds)

    def linear_calls(self):
        return [c for c in self.motion.calls if c[0] == "linear"]

    def test_happy_path_ends_at_pick(self):
        result = self.make((-55.9, -16.4)).run()
        self.assertEqual(result.status, "completed", result.reason)
        self.assertEqual(self.motion.calls[0][0], "joint")
        self.assertEqual(self.motion.calls[0][1], self.cal.capture_joints)
        lin = self.linear_calls()
        self.assertEqual([c[1][2] for c in lin], [390.0, 195.0, 95.0])
        self.assertEqual(lin[1][3], 40.0)
        self.assertEqual(lin[2][3], 20.0)
        np.testing.assert_allclose(self.motion.pos[:2], self.world.W, atol=0.3)
        self.assertNotIn("grip", " ".join(c[-1].lower() for c in self.motion.calls))

    def test_measure_waits_for_settle_time(self):
        self.make((10.0, 0.0)).run()
        for (not_before, frames, _bg), settled_at in zip(self.world.calls, self.settle_times):
            self.assertGreaterEqual(not_before, settled_at)
            self.assertEqual(frames, 15)

    def test_refuses_wrong_capture_pose(self):
        task = self.make((10.0, 0.0))
        original = self.motion.move_joint

        def off_by_08(*a, **k):
            r = original(*a, **k)
            self.motion.pos = self.motion.pos + [0.8, 0.0, 0.0]
            return r
        self.motion.move_joint = off_by_08
        result = task.run()
        self.assertEqual(result.status, "failed")
        self.assertEqual(result.step, "CAM_2_MEASURE")
        self.assertEqual(self.world.calls, [])
        self.assertEqual(self.linear_calls(), [])

    def test_refuses_wrong_orientation(self):
        task = self.make((10.0, 0.0))
        self.motion.rot = np.array([179.85, 0.02, -106.29])  # yaw 0.7 deg off
        result = task.run()
        self.assertEqual((result.status, result.step), ("failed", "CAM_2_MEASURE"))
        self.assertIn("orientation", result.reason)
        self.assertEqual(self.linear_calls(), [])

    def test_limit_x_and_y(self):
        for offset in ((125.0, 0.0), (0.0, 26.0), (0.0, -26.0)):
            with self.subTest(offset=offset):
                result = self.make(offset).run()
                self.assertEqual((result.status, result.step), ("failed", "CAM_3_LIMITS"))
                self.assertEqual(self.linear_calls(), [])

    def test_verify_converges_in_two(self):
        # first photo is 1.5 mm wrong (extrapolation), the verify photo then sees the truth
        task = self.make((-50.0, 2.0))
        first = [True]
        original = self.world.measure

        def measure(nb, n, background=False):
            frames = original(nb, n, background)
            if first[0]:
                first[0] = False
                for f in frames:
                    f["picks"][0]["x"] += 4.0  # ~1.5 mm
            return frames
        task.measure = measure
        result = task.run()
        self.assertEqual(result.status, "completed", result.reason)
        verify = [c for c in self.linear_calls() if c[1][2] == 390.0]
        self.assertEqual(len(verify), 2)
        np.testing.assert_allclose(self.motion.pos[:2], self.world.W, atol=0.3)

    def test_verify_gives_up_after_three(self):
        # A CONSTANT pixel error looks exactly like a shifted reference and cannot be seen by
        # the verify photo; a measurement that keeps jumping (+-4 px ~ 1.5 mm) must not converge.
        task = self.make((20.0, 0.0))
        calls = [0]
        original = self.world.measure

        def measure(nb, n, background=False):
            calls[0] += 1
            frames = original(nb, n, background)
            if calls[0] >= 2:
                for f in frames:
                    f["picks"][0]["x"] += 4.0 if calls[0] % 2 else -4.0
            return frames
        task.measure = measure
        result = task.run()
        self.assertEqual(result.status, "failed")
        self.assertEqual(result.step, "CAM_4_VERIFY_3")
        self.assertFalse(any(c[1][2] < 390.0 for c in self.linear_calls()))

    def test_verify_residual_over_10mm_is_error(self):
        task = self.make((20.0, 0.0))
        calls = [0]
        original = self.world.measure

        def measure(nb, n, background=False):
            calls[0] += 1
            frames = original(nb, n, background)
            if calls[0] == 2:
                for f in frames:
                    f["picks"][0]["x"] += 40.0  # ~15 mm
            return frames
        task.measure = measure
        result = task.run()
        self.assertEqual((result.status, result.step), ("failed", "CAM_4_VERIFY_1"))
        self.assertIn("10", result.reason)

    def test_abort_during_measure_no_motion_after(self):
        flag = [False]
        task = self.make((10.0, 0.0), aborted=lambda: flag[0])
        self.world.hook = lambda: flag.__setitem__(0, True)
        result = task.run()
        self.assertEqual(result.status, "aborted")
        self.assertEqual(self.linear_calls(), [])

    def test_motion_failure_stops(self):
        result = self.make((10.0, 0.0), fail_on="VERIFY").run()
        self.assertEqual(result.status, "failed")
        self.assertTrue(result.step.startswith("CAM_4_VERIFY"))
        self.assertFalse(any(c[1][2] == 195.0 for c in self.linear_calls()))

    def test_singular_line_refused(self):
        def line(start, delta):
            bad = delta[2] < -100.0  # the diagonal capture/verify -> approach line
            return SimpleNamespace(ok=not bad, reason="condition 31" if bad else "", worst_condition=31.0 if bad else 12.0,
                                   near_singular=False)
        result = self.make((10.0, 0.0), line_check=line).run()
        self.assertEqual((result.status, result.step), ("failed", "CAM_5_APPROACH"))
        self.assertFalse(any(c[1][2] == 195.0 for c in self.linear_calls()))

    def test_near_singular_line_slows_down(self):
        def line(start, delta):
            return SimpleNamespace(ok=True, reason="", worst_condition=20.0, near_singular=True)
        self.make((10.0, 0.0), line_check=line).run()
        self.assertTrue(all(c[3] <= 10.0 for c in self.linear_calls()))

    def test_operator_speeds_reach_every_motion(self):
        speeds = {"joint_deg_s": 12.0, "linear_mm_s": 25.0, "descent_mm_s": 8.0}
        result = self.make((-55.9, -16.4), speeds=speeds).run()
        self.assertEqual(result.status, "completed", result.reason)
        self.assertEqual(self.motion.calls[0][2], 12.0)
        lin = self.linear_calls()
        self.assertGreaterEqual(len(lin), 3)
        self.assertEqual([c[3] for c in lin[:-1]], [25.0] * (len(lin) - 1))   # verify moves + approach
        self.assertEqual(lin[-1][3], 8.0)                                     # descent

    def test_operator_speeds_still_capped_near_singularities(self):
        def line(start, delta):
            return SimpleNamespace(ok=True, reason="", worst_condition=20.0, near_singular=True)
        self.make((10.0, 0.0), line_check=line,
                  speeds={"joint_deg_s": 30.0, "linear_mm_s": 100.0, "descent_mm_s": 50.0}).run()
        self.assertTrue(all(c[3] == 10.0 for c in self.linear_calls()))

    def test_out_of_range_speeds_refuse_to_build_the_task(self):
        for bad in ({"joint_deg_s": 31.0, "linear_mm_s": 40.0, "descent_mm_s": 20.0},
                    {"joint_deg_s": 20.0, "linear_mm_s": float("nan"), "descent_mm_s": 20.0}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.make((10.0, 0.0), speeds=bad)
        self.assertEqual(self.motion.calls, [])

    def test_not_settled_refused(self):
        result = self.make((10.0, 0.0), settled=False).run()
        self.assertEqual((result.status, result.step), ("failed", "CAM_2_MEASURE"))
        self.assertEqual(self.world.calls, [])

    def test_linear_rotation_is_measured_capture_rpy(self):
        self.make((10.0, 0.0)).run()
        for call in self.linear_calls():
            np.testing.assert_allclose(call[2], [179.85, 0.02, -106.99])

    def test_reports_last_measurement(self):
        task = self.make((-55.9, -16.4))
        task.run()
        np.testing.assert_allclose(task.last["offset_mm"], [-55.9, -16.4], atol=0.3)
        self.assertLessEqual(task.last["residual_mm"], 1.0)
        self.assertTrue(any(e.kind == "measurement" for e in self.events))

    def test_camera_error_stops_cleanly(self):
        task = self.make((10.0, 0.0))

        def broken(nb, n, background=False):
            raise RuntimeError("vision worker timeout after 5.0 s on 'measure' (worker stopped)")
        task.measure = broken
        result = task.run()
        self.assertEqual((result.status, result.step), ("failed", "CAM_2_MEASURE"))
        self.assertIn("timeout", result.reason)
        self.assertEqual(self.linear_calls(), [])

    def test_background_checked_only_at_capture_pose(self):
        result = self.make((-50.0, 2.0)).run()
        self.assertEqual(result.status, "completed", result.reason)
        flags = [bg for _nb, _n, bg in self.world.calls]
        self.assertEqual(flags[0], True)
        self.assertTrue(all(flag is False for flag in flags[1:]))

    def test_background_shift_refused(self):
        task = self.make((10.0, 0.0))
        self.world.background = {"shift_px": [5.0, 0.0], "match": 0.95}
        result = task.run()
        self.assertEqual((result.status, result.step), ("failed", "CAM_2_MEASURE"))
        self.assertIn("background", result.reason)
        self.assertIn("mm", result.reason)
        self.assertEqual(self.linear_calls(), [])

    def test_background_gate_is_in_mm(self):
        # M ~ 0.38 mm/px: 2.5 px = 0.96 mm passes, 2.7 px = 1.03 mm is refused (limit 1.0 mm)
        task = self.make((10.0, 0.0))
        self.world.background = {"shift_px": [2.5, 0.0], "match": 0.95}
        self.assertEqual(task.run().status, "completed")
        task = self.make((10.0, 0.0))
        self.world.background = {"shift_px": [2.7, 0.0], "match": 0.95}
        result = task.run()
        self.assertEqual((result.status, result.step), ("failed", "CAM_2_MEASURE"))
        self.assertIn("1.03 mm", result.reason)

    def test_background_low_match_refused(self):
        task = self.make((10.0, 0.0))
        self.world.background = {"shift_px": [0.0, 0.0], "match": 0.3}
        result = task.run()
        self.assertEqual((result.status, result.step), ("failed", "CAM_2_MEASURE"))
        self.assertIn("background", result.reason)
        self.assertEqual(self.linear_calls(), [])

    def test_background_result_missing_refused(self):
        task = self.make((10.0, 0.0))
        self.world.background = None
        result = task.run()
        self.assertEqual((result.status, result.step), ("failed", "CAM_2_MEASURE"))
        self.assertEqual(self.linear_calls(), [])

    def test_camera_centre_already_over_the_disc_skips_the_zero_move(self):
        def real_like(start, delta):  # kinematics.motion_checks refuses a zero-length line
            zero = float(np.linalg.norm(delta)) < 1e-9
            return SimpleNamespace(ok=not zero, reason="zero step" if zero else "", worst_condition=12.0,
                                   near_singular=False)
        result = self.make(tuple(-camera_centre_shift(self.cal)), line_check=real_like).run()   # d + s = 0
        self.assertEqual(result.status, "completed", result.reason)
        self.assertFalse(any(c[1][2] == 390.0 for c in self.linear_calls()))  # no verify MoveLinear needed
        self.assertEqual(len(self.world.calls), 2)  # still a verify photo at the same place
        np.testing.assert_allclose(self.motion.pos[:2], self.world.W, atol=0.05)

    def test_verify_puts_the_camera_centre_over_the_disc(self):
        result = self.make((-55.9, -16.4), pixel_error=(0.0, 0.0)).run()
        self.assertEqual(result.status, "completed", result.reason)
        verify = self.linear_calls()[0][1]
        d = self.world.W - self.cal.pick_tcp[:2]
        np.testing.assert_allclose(verify[:2], self.cal.capture_tcp[:2] + d + camera_centre_shift(self.cal), atol=0.01)
        m = [e for e in self.events if e.kind == "measurement"]
        self.assertEqual(len(m), 2)   # capture photo + one verify photo (exact model: passes at once)
        self.assertIn("tâm vật cách tâm camera 0.00 mm", m[-1].message)

    def test_verify_residual_is_measured_from_the_camera_centre(self):
        # a 0.8 mm pixel error on every photo: the verify photo sees the disc 0.8 mm off the camera centre
        px = 0.8 * float(np.linalg.norm(self.cal.px_per_mm[:, 0]))
        task = self.make((-55.9, -16.4), pixel_error=(px, 0.0))
        result = task.run()
        self.assertEqual(result.status, "completed", result.reason)
        self.assertAlmostEqual(task.last["residual_mm"], float(np.linalg.norm(task.last["from_camera_mm"])))
        self.assertEqual(task.last["target"], "camera_centre")

    def test_asymmetric_limits(self):
        import dataclasses
        self.cal = dataclasses.replace(self.cal, limits_x=(-150.0, 30.0), limits_y=(-8.0, 25.0))
        result = self.make((-100.0, 20.0)).run()
        self.assertEqual(result.status, "completed", result.reason)
        for offset in ((40.0, 0.0), (0.0, -10.0), (-160.0, 0.0)):
            with self.subTest(offset=offset):
                result = self.make(offset).run()
                self.assertEqual((result.status, result.step), ("failed", "CAM_3_LIMITS"))


if __name__ == "__main__":
    unittest.main()
