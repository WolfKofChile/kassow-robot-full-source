"""KR810 kinematics module (S1): offline, observer-only.

The model is the checked-in robot description (models/kr810/kr810_portable.urdf),
whose joint geometry matches the Kassow driver description. Everything here is
pure computation: no ROS, KORD, Qt, files outside the model, or robot commands.

Expected values are spec values: the standard DH table was derived from the
model and verified numerically against its forward kinematics (2 000 random
configurations, max error 7e-13 mm) before this module existed.
"""

import ast
import math
import unittest
from pathlib import Path

import numpy as np

from kr810_gui.kinematics import (
    SINGULAR_CONDITION_NUMBER,
    WARN_CONDITION_NUMBER,
    dh_forward,
    load_kr810_chain,
    solve_ik,
    standard_dh,
)

ROOT = Path(__file__).resolve().parents[1]
DEG = math.pi / 180.0

# (theta offset deg, d mm, a mm, alpha deg) - standard DH, A = Rz Tz Tx Rx.
EXPECTED_DH = [
    (0.0, 308.7, 50.0, -90.0),
    (180.0, -85.7, 50.0, -90.0),
    (180.0, 416.9, 40.0, -90.0),
    (180.0, 84.05, 40.0, -90.0),
    (0.0, 374.5, 0.0, 90.0),
    (180.0, 111.0, 0.0, 90.0),
    (0.0, 108.0, 0.0, 0.0),
]
HOME_DEG = [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]


def wrap_deg(value):
    return (value + 180.0) % 360.0 - 180.0


def random_configurations(chain, count, seed=810, margin=0.2):
    rng = np.random.default_rng(seed)
    lower = np.maximum(chain.lower_limits, -math.pi) + margin
    upper = np.minimum(chain.upper_limits, math.pi) - margin
    return [rng.uniform(lower, upper) for _ in range(count)]


def rotation_angle(R):
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))


class ChainModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chain = load_kr810_chain()

    def test_chain_has_seven_revolute_joints_in_order(self):
        self.assertEqual(self.chain.dof, 7)
        self.assertEqual(self.chain.joint_names, tuple(f"kassow_joint_{i}" for i in range(1, 8)))

    def test_joint_limits_come_from_the_model(self):
        lower = np.degrees(self.chain.lower_limits)
        upper = np.degrees(self.chain.upper_limits)
        for i in (1, 3):  # joints 2 and 4
            self.assertAlmostEqual(lower[i], -70.0, places=6)
            self.assertAlmostEqual(upper[i], 180.0, places=6)
        for i in (0, 2, 4, 5, 6):
            self.assertAlmostEqual(lower[i], -360.0, places=6)
            self.assertAlmostEqual(upper[i], 360.0, places=6)

    def test_zero_pose_flange_position(self):
        T = self.chain.forward(np.zeros(7))
        np.testing.assert_allclose(T[:3, 3] * 1000.0, [0.0, 109.35, 1208.1], atol=1e-9)
        np.testing.assert_allclose(T[:3, :3], np.eye(3), atol=1e-12)

    def test_forward_rejects_wrong_joint_count(self):
        with self.assertRaises(ValueError):
            self.chain.forward(np.zeros(6))


class DenavitHartenbergTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chain = load_kr810_chain()
        cls.rows, cls.tool = standard_dh(cls.chain)

    def test_standard_dh_table_matches_verified_values(self):
        self.assertEqual(len(self.rows), 7)
        for row, (offset, d, a, alpha) in zip(self.rows, EXPECTED_DH):
            with self.subTest(joint=row.index):
                self.assertAlmostEqual(wrap_deg(row.theta_offset_deg), wrap_deg(offset), places=6)
                self.assertAlmostEqual(row.d_mm, d, places=6)
                self.assertAlmostEqual(row.a_mm, a, places=6)
                self.assertAlmostEqual(row.alpha_deg, alpha, places=6)

    def test_flange_coincides_with_last_dh_frame(self):
        np.testing.assert_allclose(self.tool, np.eye(4), atol=1e-12)

    def test_dh_forward_equals_model_forward_kinematics(self):
        worst_position = worst_rotation = 0.0
        for q in random_configurations(self.chain, 500):
            T_model = self.chain.forward(q)
            T_dh = dh_forward(self.rows, q, self.tool)
            worst_position = max(worst_position, np.linalg.norm(T_model[:3, 3] - T_dh[:3, 3]))
            worst_rotation = max(worst_rotation, np.abs(T_model[:3, :3] - T_dh[:3, :3]).max())
        self.assertLess(worst_position, 1e-9)
        self.assertLess(worst_rotation, 1e-9)


class JacobianAndSingularityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chain = load_kr810_chain()

    def test_jacobian_matches_finite_differences(self):
        h = 1e-7
        for q in random_configurations(self.chain, 20, seed=7):
            J = self.chain.jacobian(q)
            self.assertEqual(J.shape, (6, 7))
            T0 = self.chain.forward(q)
            for i in range(7):
                dq = np.zeros(7)
                dq[i] = h
                T1 = self.chain.forward(q + dq)
                linear = (T1[:3, 3] - T0[:3, 3]) / h
                dR = T1[:3, :3] @ T0[:3, :3].T
                angular = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (2.0 * h)
                np.testing.assert_allclose(J[:3, i], linear, atol=1e-5)
                np.testing.assert_allclose(J[3:, i], angular, atol=1e-5)

    def test_stretched_zero_pose_is_singular(self):
        report = self.chain.singularity(np.zeros(7))
        self.assertTrue(report.is_singular)
        self.assertGreater(report.condition_number, SINGULAR_CONDITION_NUMBER)

    def test_home_pose_is_well_conditioned(self):
        report = self.chain.singularity(np.radians(HOME_DEG))
        self.assertFalse(report.is_singular)
        self.assertFalse(report.near_singular)
        self.assertLess(report.condition_number, WARN_CONDITION_NUMBER)
        self.assertGreater(report.min_singular_value, 0.0)
        self.assertGreater(report.manipulability, 0.0)

    def test_thresholds_follow_the_documented_reference(self):
        # MoveIt Servo (Humble) defaults: slow down at 17, halt at 30.
        self.assertEqual((WARN_CONDITION_NUMBER, SINGULAR_CONDITION_NUMBER), (17.0, 30.0))


class InverseKinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chain = load_kr810_chain()

    def assert_reaches(self, result, target):
        self.assertTrue(result.converged, f"IK did not converge: {result}")
        T = self.chain.forward(result.q)
        self.assertLess(np.linalg.norm(T[:3, 3] - target[:3, 3]) * 1000.0, 0.05)
        self.assertLess(math.degrees(rotation_angle(T[:3, :3] @ target[:3, :3].T)), 0.05)
        self.assertTrue(result.within_limits)

    def test_round_trip_from_a_nearby_seed(self):
        rng = np.random.default_rng(3)
        for q in random_configurations(self.chain, 25, seed=11, margin=0.4):
            if self.chain.singularity(q).near_singular:
                continue
            target = self.chain.forward(q)
            seed = q + rng.uniform(-10.0, 10.0, 7) * DEG
            self.assert_reaches(solve_ik(self.chain, target, seed), target)

    def test_small_cartesian_step_from_home_moves_joints_little(self):
        q0 = np.radians(HOME_DEG)
        for axis in range(3):
            target = self.chain.forward(q0)
            target[axis, 3] += 0.005  # +5 mm in BASE x / y / z
            with self.subTest(axis="xyz"[axis]):
                result = solve_ik(self.chain, target, q0)
                self.assert_reaches(result, target)
                self.assertLess(np.degrees(np.abs(result.q - q0)).max(), 5.0)

    def test_orientation_is_held_during_a_position_step(self):
        q0 = np.radians(HOME_DEG)
        start = self.chain.forward(q0)
        target = start.copy()
        target[2, 3] -= 0.010
        result = solve_ik(self.chain, target, q0)
        self.assert_reaches(result, target)
        R = self.chain.forward(result.q)[:3, :3]
        self.assertLess(math.degrees(rotation_angle(R @ start[:3, :3].T)), 0.05)

    def test_unreachable_target_reports_failure_without_exception(self):
        target = self.chain.forward(np.radians(HOME_DEG))
        target[0, 3] += 3.0  # 3 m outside the workspace
        result = solve_ik(self.chain, target, np.radians(HOME_DEG))
        self.assertFalse(result.converged)
        self.assertTrue(np.all(np.isfinite(result.q)))
        self.assertTrue(result.within_limits)

    def test_near_singular_seed_stays_finite_and_bounded(self):
        seed = np.radians([0.0, 0.5, 0.0, 0.5, 0.0, 0.5, 0.0])  # almost fully stretched
        target = self.chain.forward(seed)
        target[2, 3] += 0.050  # straight up: beyond the stretched reach
        result = solve_ik(self.chain, target, seed)
        self.assertFalse(result.converged)
        self.assertTrue(np.all(np.isfinite(result.q)))
        self.assertTrue(result.within_limits)

    def test_result_respects_joint_limits(self):
        q0 = np.radians([0.0, -65.0, 0.0, 175.0, 0.0, 30.0, 0.0])  # near joint 2/4 limits
        target = self.chain.forward(q0)
        target[0, 3] += 0.050
        result = solve_ik(self.chain, target, q0)
        self.assertTrue(np.all(result.q >= self.chain.lower_limits - 1e-12))
        self.assertTrue(np.all(result.q <= self.chain.upper_limits + 1e-12))

    def test_solver_is_deterministic(self):
        q0 = np.radians(HOME_DEG)
        target = self.chain.forward(q0)
        target[1, 3] += 0.02
        first, second = solve_ik(self.chain, target, q0), solve_ik(self.chain, target, q0)
        np.testing.assert_array_equal(first.q, second.q)
        self.assertEqual(first.iterations, second.iterations)


class KinematicsBoundaryTests(unittest.TestCase):
    """S1 contract: the kinematics package is pure and nothing commands with it yet."""

    PACKAGE = ROOT / "kr810_gui" / "kinematics"
    # Pure computation only: no ROS, Qt, KORD, MQTT, network or subprocess.
    # (Telemetry file reading in validation.py goes through the existing
    # read-only telemetry.analysis loader via a relative import.)
    ALLOWED_IMPORTS = {"math", "dataclasses", "itertools", "pathlib", "typing", "xml", "numpy", "__future__"}

    def imports_in(self, path):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        names = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                names.update(alias.name.split(".")[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.level == 0:
                names.add(node.module.split(".")[0])
        return names

    def test_package_imports_only_math_and_numpy(self):
        files = sorted(self.PACKAGE.glob("*.py"))
        self.assertTrue(files, "kinematics package missing")
        for path in files:
            with self.subTest(module=path.name):
                self.assertLessEqual(self.imports_in(path), self.ALLOWED_IMPORTS)

    @staticmethod
    def imports_kinematics(path):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import) and any("kinematics" in a.name.split(".") for a in node.names):
                return True
            if isinstance(node, ast.ImportFrom):
                parts = (node.module or "").split(".")
                if "kinematics" in parts or any(a.name == "kinematics" for a in node.names):
                    return True
        return False

    # S3-S5: the application core uses the model loader and the pre-send
    # checks (they refuse or slow an operator XYZ request, never create one).
    # The offline simulator uses FK/IK only so its joints (3D model) follow
    # simulated Cartesian motion; it never drives the real robot.
    ALLOWED_KINEMATICS_USERS = {
        "kr810_gui/application/core.py": {
            "load_kr810_chain", "check_linear_step", "check_linear_path", "model_position_error_mm",
            "plan_joint_step", "singularity_speed_scale",
        },
        "kr810_gui/offline/robot_sim.py": {"load_kr810_chain", "solve_ik"},
    }

    def test_only_allowed_modules_use_kinematics_on_the_command_path(self):
        paths = [ROOT / "kr810_gui" / "ros_node.py"]
        for folder in ("application", "robot", "tasks", "ros", "kord", "mqtt", "offline"):
            paths.extend((ROOT / "kr810_gui" / folder).glob("*.py"))
        users = {str(p.relative_to(ROOT)) for p in paths if self.imports_kinematics(p)}
        self.assertEqual(users - set(self.ALLOWED_KINEMATICS_USERS), set(), "unexpected command-path kinematics user")
        for relative, allowed in self.ALLOWED_KINEMATICS_USERS.items():
            with self.subTest(module=relative):
                tree = ast.parse((ROOT / relative).read_text(encoding="utf-8"))
                imported = {
                    alias.name for node in ast.walk(tree)
                    if isinstance(node, ast.ImportFrom) and "kinematics" in (node.module or "").split(".")
                    for alias in node.names
                }
                self.assertLessEqual(imported, allowed)
                self.assertTrue(imported, f"{relative} no longer imports kinematics (update the allowlist)")

    def test_import_detector_positive_control(self):
        self.assertTrue(self.imports_kinematics(ROOT / "tests" / "test_kinematics.py"))


if __name__ == "__main__":
    unittest.main()
