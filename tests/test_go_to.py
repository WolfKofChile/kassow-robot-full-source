"""Manual "Đi tới": number checks and the MoveLinear leg plan (pure; spec 2026-12-11-manual-go-to)."""

import math
import unittest

import numpy as np

from kr810_gui.kinematics import load_kr810_chain
from kr810_gui.robot.go_to import check_joint_target, check_xyz_target, joint_limit_error, plan_legs
from kr810_gui.settings.motion import GO_TO_JOINT_LIMITS_DEG

NOW = (141.9, -708.1, 390.0)


class JointTargetTests(unittest.TestCase):
    def check(self, joint=None, value=0.0, speed=10.0):
        target = [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
        if joint is not None:
            target[joint] = value
        return check_joint_target(target, speed)

    def test_limits_are_the_robot_model_limits(self):
        chain = load_kr810_chain()
        np.testing.assert_allclose(np.degrees(chain.lower_limits), [lo for lo, _ in GO_TO_JOINT_LIMITS_DEG], atol=1e-6)
        np.testing.assert_allclose(np.degrees(chain.upper_limits), [hi for _, hi in GO_TO_JOINT_LIMITS_DEG], atol=1e-6)

    def test_edges(self):
        for joint, value, ok in ((1, -70.0, True), (1, -70.1, False), (1, 180.0, True), (1, 180.1, False),
                                 (3, -70.1, False), (0, 360.0, True), (6, -360.1, False)):
            with self.subTest(joint=joint, value=value):
                self.assertEqual(self.check(joint, value)[0], ok)

    def test_reason_names_the_joint(self):
        self.assertIn("J2", self.check(1, -75.0)[1])
        self.assertIsNone(joint_limit_error(1, 0.0))
        self.assertIn("J2", joint_limit_error(1, -75.0))

    def test_speed_is_refused_never_clamped(self):
        for speed, ok in ((1.0, True), (30.0, True), (0.9, False), (30.1, False), (math.nan, False), (None, False)):
            with self.subTest(speed=speed):
                self.assertEqual(self.check(speed=speed)[0], ok)

    def test_bad_input_is_refused(self):
        for target in ([0.0] * 6, [0.0] * 8, [math.nan] + [0.0] * 6, [math.inf] + [0.0] * 6, ["x"] + [0.0] * 6, None):
            with self.subTest(target=target):
                self.assertFalse(check_joint_target(target, 10.0)[0])


class XyzTargetTests(unittest.TestCase):
    def check(self, dx=0.0, dy=0.0, dz=0.0, speed=20.0, now=NOW):
        return check_xyz_target(now, (now[0] + dx, now[1] + dy, now[2] + dz), speed)

    def test_distance_edges_per_axis(self):
        for axis in ("dx", "dy", "dz"):
            for value, ok in ((-300.0 if axis != "dz" else -299.9, True), (300.0, True), (300.1, False), (-300.1, False)):
                with self.subTest(axis=axis, value=value):
                    self.assertEqual(self.check(**{axis: value})[0], ok)

    def test_floor_is_90_mm(self):
        self.assertTrue(check_xyz_target(NOW, (NOW[0], NOW[1], 90.0), 20.0)[0])
        self.assertFalse(check_xyz_target(NOW, (NOW[0], NOW[1], 89.9), 20.0)[0])

    def test_floor_also_holds_when_only_x_was_typed(self):
        low = (0.0, -700.0, 80.0)
        self.assertFalse(check_xyz_target(low, (10.0, -700.0, 80.0), 20.0)[0])

    def test_speed_and_bad_numbers(self):
        for speed, ok in ((1.0, True), (50.0, True), (50.1, False), (0.0, False), (math.inf, False)):
            self.assertEqual(self.check(dx=1.0, speed=speed)[0], ok)
        for target in ((math.nan, 0, 200), (1, 2), None):
            self.assertFalse(check_xyz_target(NOW, target, 20.0)[0])

    def test_no_change_is_refused(self):
        self.assertFalse(self.check(dx=0.04)[0])


class LegTests(unittest.TestCase):
    def test_only_z_or_only_xy_is_one_leg(self):
        self.assertEqual(plan_legs((0, 0, 300), (0, 0, 250)), [(0.0, 0.0, 250.0)])
        self.assertEqual(plan_legs((0, 0, 300), (10, 5, 300)), [(10.0, 5.0, 300.0)])

    def test_down_goes_sideways_first(self):
        self.assertEqual(plan_legs((0, 0, 300), (10, 0, 250)), [(10.0, 0.0, 300.0), (10.0, 0.0, 250.0)])

    def test_up_goes_up_first(self):
        self.assertEqual(plan_legs((0, 0, 250), (10, 0, 300)), [(0.0, 0.0, 300.0), (10.0, 0.0, 300.0)])

    def test_changes_below_0_05_mm_do_not_count(self):
        self.assertEqual(plan_legs((0, 0, 300), (10, 0, 300.04)), [(10.0, 0.0, 300.04)])
        self.assertEqual(plan_legs((0, 0, 300), (0.04, 0, 250)), [(0.04, 0.0, 250.0)])
        self.assertEqual(plan_legs((0, 0, 300), (0.0, 0.04, 300.0)), [])


if __name__ == "__main__":
    unittest.main()
