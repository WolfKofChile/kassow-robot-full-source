"""S3/S4 pre-send checks for Cartesian XYZ steps (pure model computation).

S3: ``check_linear_step`` - is the straight-line MoveLinear step away from a
singularity and inside the joint limits along the whole line?
S4: ``plan_joint_step`` - IK target for a joint-space step plus every gate
(convergence, limit margin, joint change, singularity along the joint path,
deviation from the straight line, orientation drift).

Only the checked-in nominal model is used; no robot, ROS or runtime file.
"""

import math
import unittest

import numpy as np

from kr810_gui.kinematics import load_kr810_chain, rotation_vector
from kr810_gui.kinematics.motion_checks import (
    check_linear_step,
    model_position_error_mm,
    plan_joint_step,
    singularity_speed_scale,
)

HOME_DEG = [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]


def band_pose(chain, low, high):
    """A deterministic configuration between HOME and the stretched (singular)
    zero pose whose condition number lies in [low, high)."""
    for t in np.linspace(1.0, 0.0, 400):
        q = np.radians(HOME_DEG) * t
        if low <= chain.singularity(q).condition_number < high:
            return list(np.degrees(q))
    raise AssertionError("no configuration found in the requested condition band")


class LinearStepCheckTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chain = load_kr810_chain()

    def test_small_steps_from_home_pass_and_are_well_conditioned(self):
        for delta in ((5, 0, 0), (0, -5, 0), (0, 0, 5), (0, 0, -20)):
            with self.subTest(delta=delta):
                check = check_linear_step(self.chain, HOME_DEG, delta)
                self.assertTrue(check.ok, check.reason)
                self.assertLess(check.worst_condition, 17.0)
                self.assertFalse(check.near_singular)

    def test_stretched_singular_start_is_refused(self):
        check = check_linear_step(self.chain, [0.0] * 7, (0, 0, -5))
        self.assertFalse(check.ok)
        self.assertIn("singular", check.reason.lower())

    def test_near_singular_start_passes_but_is_flagged(self):
        q = band_pose(self.chain, 19.0, 24.0)
        check = check_linear_step(self.chain, q, (1.0, 0.0, 0.0))
        self.assertTrue(check.ok, check.reason)
        self.assertTrue(check.near_singular)

    def test_step_running_into_the_singularity_is_refused(self):
        q = band_pose(self.chain, 27.0, 29.5)
        start = self.chain.forward(np.radians(q))[:3, 3]
        stretched = self.chain.forward(np.zeros(7))[:3, 3]
        direction = (stretched - start) / np.linalg.norm(stretched - start)
        # Straighten the arm by the app's largest step (MAX_CARTESIAN_STEP_MM = 50).
        check = check_linear_step(self.chain, q, tuple(direction * 50.0))
        self.assertFalse(check.ok, "a line into the stretched pose passed the guard")

    def test_invalid_input_is_refused_not_raised(self):
        for joints, delta in (([0.0] * 6, (1, 0, 0)), ([float("nan")] * 7, (1, 0, 0)), (HOME_DEG, (0, 0, 0))):
            with self.subTest(joints=joints, delta=delta):
                self.assertFalse(check_linear_step(self.chain, joints, delta).ok)

    def test_speed_scale_follows_the_moveit_servo_band(self):
        self.assertEqual(singularity_speed_scale(8.0), 1.0)
        self.assertEqual(singularity_speed_scale(17.0), 1.0)
        self.assertAlmostEqual(singularity_speed_scale(23.5), 0.5)
        self.assertEqual(singularity_speed_scale(30.0), 0.0)
        self.assertEqual(singularity_speed_scale(math.inf), 0.0)
        self.assertEqual(singularity_speed_scale(float("nan")), 0.0)


class JointStepPlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chain = load_kr810_chain()

    def test_plan_reaches_the_translated_flange_and_holds_orientation(self):
        for delta in ((5, 0, 0), (0, 5, 0), (0, 0, -10)):
            with self.subTest(delta=delta):
                plan = plan_joint_step(self.chain, HOME_DEG, delta)
                self.assertTrue(plan.ok, plan.reason)
                start = self.chain.forward(np.radians(HOME_DEG))
                end = self.chain.forward(np.radians(plan.target_deg))
                np.testing.assert_allclose((end[:3, 3] - start[:3, 3]) * 1000.0, delta, atol=0.05)
                drift = math.degrees(np.linalg.norm(rotation_vector(end[:3, :3] @ start[:3, :3].T)))
                self.assertLess(drift, 0.05)
                self.assertLess(plan.max_joint_change_deg, 10.0)
                self.assertLessEqual(plan.max_deviation_mm, 1.0)

    def test_each_gate_refuses(self):
        cases = {
            "joint change": dict(delta=(0, 0, -10), max_joint_change_deg=0.1),
            "deviation": dict(delta=(30, 0, 0), max_deviation_mm=1e-6),
            "rotation drift": dict(delta=(30, 0, 0), max_rotation_deviation_deg=1e-9),
        }
        for name, kwargs in cases.items():
            with self.subTest(name):
                delta = kwargs.pop("delta")
                self.assertFalse(plan_joint_step(self.chain, HOME_DEG, delta, **kwargs).ok)

    def test_near_singular_start_is_refused_for_joint_steps(self):
        q = band_pose(self.chain, 18.0, 25.0)
        plan = plan_joint_step(self.chain, q, (1.0, 0.0, 0.0))
        self.assertFalse(plan.ok)
        self.assertIn("singular", plan.reason.lower())

    def test_start_inside_the_joint_limit_margin_is_refused(self):
        lower = math.degrees(self.chain.lower_limits[1])
        q = list(HOME_DEG)
        q[1] = lower + 1.0  # inside the 2 degree margin
        plan = plan_joint_step(self.chain, q, (0.0, 0.0, 1.0))
        self.assertFalse(plan.ok)
        self.assertIn("limit", plan.reason.lower())

    def test_unreachable_step_is_refused(self):
        plan = plan_joint_step(self.chain, HOME_DEG, (3000.0, 0.0, 0.0))
        self.assertFalse(plan.ok)

    def test_invalid_input_is_refused_not_raised(self):
        self.assertFalse(plan_joint_step(self.chain, [0.0] * 3, (1, 0, 0)).ok)
        self.assertFalse(plan_joint_step(self.chain, HOME_DEG, (0, 0, 0)).ok)


class ModelConsistencyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chain = load_kr810_chain()

    def test_position_error_against_the_reported_tcp(self):
        tool = (0.0, 0.0, 182.5)
        T = self.chain.forward(np.radians(HOME_DEG))
        tcp = T[:3, 3] * 1000.0 + T[:3, :3] @ np.asarray(tool)
        self.assertLess(model_position_error_mm(self.chain, HOME_DEG, tcp, tool), 1e-6)
        shifted = tcp + np.array([0.0, 3.0, 0.0])
        self.assertAlmostEqual(model_position_error_mm(self.chain, HOME_DEG, shifted, tool), 3.0, places=6)

    def test_invalid_input_is_infinite_error(self):
        self.assertEqual(model_position_error_mm(self.chain, [0.0] * 6, (0, 0, 0), (0, 0, 0)), math.inf)


class LinearPathTests(unittest.TestCase):
    def test_path_is_the_worst_of_its_segments_and_skips_zero_steps(self):
        from kr810_gui.kinematics import load_kr810_chain
        from kr810_gui.kinematics.motion_checks import check_linear_path, check_linear_step
        chain = load_kr810_chain()
        q = [-83.411, 45.458, -7.413, 67.058, 5.582, 68.155, -163.632]
        first = check_linear_step(chain, q, (20.0, 0.0, 0.0))
        path = check_linear_path(chain, q, [(20.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, -50.0, -150.0)])
        self.assertTrue(path.ok, path.reason)
        self.assertGreaterEqual(path.worst_condition, first.worst_condition)

    def test_path_reports_the_failing_segment(self):
        from kr810_gui.kinematics import load_kr810_chain
        from kr810_gui.kinematics.motion_checks import check_linear_path
        chain = load_kr810_chain()
        q = [-83.411, 45.458, -7.413, 67.058, 5.582, 68.155, -163.632]
        path = check_linear_path(chain, q, [(10.0, 0.0, 0.0), (0.0, -600.0, 0.0)])
        self.assertFalse(path.ok)
        self.assertIn("segment 2", path.reason)


if __name__ == "__main__":
    unittest.main()
