"""S2: validate the nominal KR810 model against measured (joints, TCP) pairs.

All data here is synthetic with known answers, generated from the model plus
a known tool offset, rotation convention, noise and (in some tests) a known
convention mismatch. No real telemetry, runtime file, robot or ROS is used.
"""

import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

import numpy as np

from kr810_gui.kinematics import load_kr810_chain
from kr810_gui.kinematics.validation import (
    EULER_CONVENTIONS,
    MeasuredPose,
    extract_poses_from_cycle,
    load_telemetry_poses,
    validate_model,
)

TOOL_MM = np.array([0.0, 0.0, 182.5])  # e.g. quick changer + gripper TCP


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_from_matrix(R):
    """Inverse of R = Rz(c) Ry(b) Rx(a) (the ROS/URDF roll-pitch-yaw), degrees."""
    b = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    a = math.atan2(R[2, 1], R[2, 2])
    c = math.atan2(R[1, 0], R[0, 0])
    return [math.degrees(a), math.degrees(b), math.degrees(c)]


def synthetic_poses(chain, count, *, seed=1, tool_mm=TOOL_MM, tool_rpy_deg=(0.0, 0.0, 30.0),
                    signs=(1,) * 7, base_mm=(0.0, 0.0, 0.0), noise_mm=0.02, noise_deg=0.01):
    """Reported (joints, TCP) as a controller with these conventions would give."""
    rng = np.random.default_rng(seed)
    R_tool = rot_z(math.radians(tool_rpy_deg[2])) @ rot_y(math.radians(tool_rpy_deg[1])) @ rot_x(
        math.radians(tool_rpy_deg[0])
    )
    poses = []
    while len(poses) < count:
        q_model = rng.uniform(np.radians([-150, -50, -150, 20, -150, 20, -150]),
                              np.radians([150, 120, 150, 160, 150, 150, 150]))
        if chain.singularity(q_model).near_singular:
            continue
        T = chain.forward(q_model)
        position = T[:3, 3] * 1000.0 + T[:3, :3] @ tool_mm + np.asarray(base_mm)
        R = T[:3, :3] @ R_tool
        reported_joints = np.degrees(q_model) * np.asarray(signs)
        poses.append(MeasuredPose(
            joints_deg=tuple(reported_joints + rng.normal(0, noise_deg, 7)),
            pos_mm=tuple(position + rng.normal(0, noise_mm, 3)),
            rot_deg=tuple(rpy_from_matrix(R)),
            source="synthetic",
        ))
    return poses


class ValidateModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chain = load_kr810_chain()

    def test_consistent_data_passes_and_recovers_the_tool_offset(self):
        report = validate_model(self.chain, synthetic_poses(self.chain, 20))
        self.assertTrue(report.sufficient)
        self.assertTrue(report.passed, report.summary())
        np.testing.assert_allclose(report.tool_offset_mm, TOOL_MM, atol=0.1)
        self.assertLess(report.position_max_mm, 1.0)
        self.assertEqual(report.joint_signs, (1,) * 7)
        np.testing.assert_allclose(report.joint_offsets_deg, np.zeros(7), atol=0.05)

    def test_reported_orientation_convention_and_tool_rotation_are_identified(self):
        report = validate_model(self.chain, synthetic_poses(self.chain, 20))
        self.assertEqual(report.rotation_convention, "Rz(c)·Ry(b)·Rx(a)")
        self.assertLess(report.rotation_max_deg, 0.2)
        np.testing.assert_allclose(report.tool_rotation_rpy_deg, (0.0, 0.0, 30.0), atol=0.2)

    def test_flipped_joint_sign_is_detected_and_the_identity_mapping_fails(self):
        signs = (1, -1, 1, 1, 1, 1, 1)
        report = validate_model(self.chain, synthetic_poses(self.chain, 24, signs=signs))
        self.assertEqual(report.joint_signs, signs)
        self.assertFalse(report.passed, "a convention mismatch must not pass the gate")
        self.assertGreater(report.identity_position_max_mm, 10.0)
        self.assertIn("sign", report.summary().lower())

    def test_unidentifiable_joint7_sign_keeps_the_model_convention(self):
        """Tool along the flange axis: joint 7's sign cannot change the TCP
        position, so noise alone must never flip it (regression)."""
        poses = synthetic_poses(self.chain, 12, seed=9)
        report = validate_model(self.chain, poses)
        self.assertEqual(report.joint_signs, (1,) * 7, report.summary())
        self.assertTrue(report.passed, report.summary())
        position_only = [MeasuredPose(p.joints_deg, p.pos_mm, None, p.source) for p in poses]
        report = validate_model(self.chain, position_only)
        self.assertEqual(report.joint_signs, (1,) * 7, report.summary())
        self.assertTrue(report.passed, report.summary())

    def test_flipped_joint7_sign_is_detected_from_orientation(self):
        signs = (1, 1, 1, 1, 1, 1, -1)
        report = validate_model(self.chain, synthetic_poses(self.chain, 16, seed=4, signs=signs))
        self.assertEqual(report.joint_signs, signs, report.summary())
        self.assertFalse(report.passed)

    def test_base_frame_offset_is_measured_when_requested(self):
        poses = synthetic_poses(self.chain, 24, base_mm=(12.0, -7.0, 35.0))
        without = validate_model(self.chain, poses)
        self.assertFalse(without.passed)
        with_base = validate_model(self.chain, poses, fit_base_offset=True)
        self.assertTrue(with_base.passed, with_base.summary())
        np.testing.assert_allclose(with_base.base_offset_mm, (12.0, -7.0, 35.0), atol=0.2)

    def test_too_few_poses_is_insufficient_never_a_pass(self):
        report = validate_model(self.chain, synthetic_poses(self.chain, 3))
        self.assertFalse(report.sufficient)
        self.assertFalse(report.passed)

    def test_poses_without_orientation_still_validate_position(self):
        poses = [MeasuredPose(p.joints_deg, p.pos_mm, None, p.source) for p in synthetic_poses(self.chain, 20)]
        report = validate_model(self.chain, poses)
        self.assertTrue(report.passed, report.summary())
        self.assertIsNone(report.rotation_convention)

    def test_noise_above_the_gate_fails(self):
        report = validate_model(self.chain, synthetic_poses(self.chain, 20, noise_mm=2.0))
        self.assertFalse(report.passed)

    def test_all_documented_conventions_are_offered(self):
        self.assertIn("Rz(c)·Ry(b)·Rx(a)", EULER_CONVENTIONS)
        self.assertGreaterEqual(len(EULER_CONVENTIONS), 4)


def write_cycle(directory, name, *, backend, samples, points=None):
    path = Path(directory) / "2026-11-11" / f"{name}.jsonl"
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [{"v": 1, "kind": "cycle_start", "backend": backend, "points": points or {}}]
    lines += [{"v": 1, "kind": "sample", "t": i * 0.05, "j": j, "p": p, "r": r} for i, (j, p, r) in enumerate(samples)]
    path.write_text("\n".join(json.dumps(line) for line in lines) + "\n", encoding="utf-8")
    return path


class TelemetryExtractionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chain = load_kr810_chain()
        cls.poses = synthetic_poses(load_kr810_chain(), 4, seed=5)

    def as_sample(self, pose):
        return list(pose.joints_deg), list(pose.pos_mm), list(pose.rot_deg)

    def test_only_stationary_samples_are_used(self):
        a, b = self.poses[0], self.poses[1]
        moving = list(a.joints_deg)
        moving[0] += 3.0  # the robot moved between consecutive samples
        samples = [self.as_sample(a), self.as_sample(a), (moving, list(a.pos_mm), list(a.rot_deg)),
                   self.as_sample(b), self.as_sample(b)]
        cycle = {"meta": {"backend": "ROS 2", "points": {}}, "samples": [
            {"kind": "sample", "j": j, "p": p, "r": r} for j, p, r in samples]}
        poses = extract_poses_from_cycle(cycle)
        joints = {tuple(round(v, 6) for v in p.joints_deg) for p in poses}
        self.assertIn(tuple(round(v, 6) for v in a.joints_deg), joints)
        self.assertIn(tuple(round(v, 6) for v in b.joints_deg), joints)
        self.assertNotIn(tuple(round(v, 6) for v in moving), joints)

    def test_taught_points_are_used_and_offline_cycles_are_skipped(self):
        pose = self.poses[2]
        points = {"point_a": list(pose.joints_deg), "point_a_tcp": {"pos": list(pose.pos_mm), "rot": list(pose.rot_deg)}}
        real = {"meta": {"backend": "ROS 2", "points": points}, "samples": []}
        offline = {"meta": {"backend": "OFFLINE SIMULATION", "points": points}, "samples": []}
        self.assertEqual(len(extract_poses_from_cycle(real)), 1)
        self.assertEqual(extract_poses_from_cycle(real)[0].source, "taught point_a")
        self.assertEqual(extract_poses_from_cycle(offline), [])

    def test_load_telemetry_reads_only_the_given_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            write_cycle(tmp, "real", backend="ROS 2", samples=[self.as_sample(self.poses[0])] * 2)
            write_cycle(tmp, "sim", backend="OFFLINE SIMULATION", samples=[self.as_sample(self.poses[1])] * 2)
            poses = load_telemetry_poses([tmp])
            self.assertEqual(len(poses), 1)
            with self.assertRaises(ValueError):
                load_telemetry_poses([])  # no implicit default location


def cli_main():
    """Load scripts/validate_kinematics.py by path (scripts/ is not a package)."""
    import importlib.util

    path = Path(__file__).resolve().parents[1] / "scripts" / "validate_kinematics.py"
    spec = importlib.util.spec_from_file_location("validate_kinematics_cli", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.main


class CommandLineTests(unittest.TestCase):
    def test_cli_reports_and_returns_gate_status(self):
        main = cli_main()

        chain = load_kr810_chain()
        with tempfile.TemporaryDirectory() as tmp:
            for i, pose in enumerate(synthetic_poses(chain, 12, seed=9)):
                sample = (list(pose.joints_deg), list(pose.pos_mm), list(pose.rot_deg))
                write_cycle(tmp, f"c{i}", backend="ROS 2", samples=[sample, sample])
            out = io.StringIO()
            with redirect_stdout(out):
                code = main([tmp])
            self.assertEqual(code, 0, out.getvalue())
            self.assertIn("PASS", out.getvalue())
            out = io.StringIO()
            with redirect_stdout(out):
                code = main([str(Path(tmp) / "missing-dir")])
            self.assertEqual(code, 2)

    def test_cli_requires_explicit_paths(self):
        main = cli_main()

        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            main([])


if __name__ == "__main__":
    unittest.main()
