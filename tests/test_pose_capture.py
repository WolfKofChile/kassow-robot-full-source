"""Option A: observer-only pose capture for kinematics validation (S2 input).

The operator jogs the robot with the Teach Pendant; the app only reads
(joints, controller TCP) while the robot is at rest and appends the averaged
pair to a separate capture file. Everything here uses fakes and temporary
directories: no robot, ROS, KORD, taught-point or telemetry file is touched.
"""

import ast
import json
import tempfile
import unittest
from pathlib import Path

from kr810_gui.kinematics.validation import extract_poses_from_cycle, load_telemetry_poses
from kr810_gui.telemetry.analysis import load_cycle
from kr810_gui.telemetry.pose_capture import (
    CAPTURE_SOURCE,
    PoseCaptureFile,
    PoseCaptureError,
    PoseSampler,
    read_snapshot,
)

ROOT = Path(__file__).resolve().parents[1]
JOINTS = [10.0, 20.0, -30.0, 40.0, 5.0, 60.0, -70.0]
POS = [500.0, -120.0, 300.0]
ROT = [179.99, 0.5, -45.0]


class FakeRos:
    """Only the read-only getters the capture may use."""

    backend_name = "ROS 2"

    def __init__(self):
        self.kord_live = True
        self.tcp = {"pos": list(POS), "rot": list(ROT)}
        self.joints = list(JOINTS)
        self.motion_busy = False
        self.gripper_busy = False
        self.jog_joint_id = None
        self.jog_linear_axis = None
        self.kord_ages = []
        self.commands = []

    def kord_feedback_live(self, max_age_sec=0.75):
        self.kord_ages.append(max_age_sec)
        return self.kord_live

    def get_current_joint(self):
        return list(self.joints)

    def get_current_tcp_pose(self):
        return None if self.tcp is None else {"pos": list(self.tcp["pos"]), "rot": list(self.tcp["rot"])}

    def __getattr__(self, name):  # anything else (e.g. a command) is recorded and fails
        self.__dict__.setdefault("commands", []).append(name)
        raise AssertionError(f"pose capture must not use {name!r}")


class ReadSnapshotTests(unittest.TestCase):
    def test_ready_robot_gives_joints_and_tcp(self):
        ros = FakeRos()
        snapshot = read_snapshot(ros)
        self.assertEqual(snapshot, (JOINTS, POS, ROT))
        self.assertTrue(ros.kord_ages and max(ros.kord_ages) <= 0.3,
                        "joints must come from live direct KORD (fusion prefers KORD only up to 0.35 s)")

    def test_refuses_when_any_precondition_fails(self):
        cases = {
            "kord": lambda r: setattr(r, "kord_live", False),
            "tcp": lambda r: setattr(r, "tcp", None),
            "motion": lambda r: setattr(r, "motion_busy", True),
            "gripper": lambda r: setattr(r, "gripper_busy", True),
            "jog": lambda r: setattr(r, "jog_joint_id", 2),
            "cartesian jog": lambda r: setattr(r, "jog_linear_axis", 0),
            "joints": lambda r: setattr(r, "joints", JOINTS[:6]),
            "nan": lambda r: setattr(r, "tcp", {"pos": [float("nan"), 0.0, 0.0], "rot": ROT}),
        }
        for name, breaks in cases.items():
            with self.subTest(name):
                ros = FakeRos()
                breaks(ros)
                with self.assertRaises(PoseCaptureError) as ctx:
                    read_snapshot(ros)
                self.assertTrue(str(ctx.exception))


class PoseSamplerTests(unittest.TestCase):
    def feed(self, sampler, count, *, period=0.05, start=0.0, joints=JOINTS, pos=POS, rot=ROT):
        for i in range(count):
            sampler.add(joints, pos, rot, start + i * period)

    def test_needs_enough_samples_and_time_before_a_pose(self):
        sampler = PoseSampler()
        self.feed(sampler, 9)
        self.assertIsNone(sampler.result())  # too few samples
        sampler = PoseSampler()
        self.feed(sampler, 30, period=0.01)  # 0.29 s: too short
        self.assertIsNone(sampler.result())
        sampler = PoseSampler()
        self.feed(sampler, 11)  # 0.5 s, 11 samples
        pose = sampler.result()
        self.assertIsNotNone(pose)
        for got, want in zip(pose["j"] + pose["p"] + pose["r"], JOINTS + POS + ROT):
            self.assertAlmostEqual(got, want, places=6)
        self.assertEqual(pose["n"], 11)

    def test_motion_during_sampling_is_refused(self):
        sampler = PoseSampler()
        self.feed(sampler, 5)
        moved = list(JOINTS)
        moved[3] += 0.2
        with self.assertRaises(PoseCaptureError):
            sampler.add(moved, POS, ROT, 0.3)
        sampler = PoseSampler()
        self.feed(sampler, 5)
        with self.assertRaises(PoseCaptureError):
            sampler.add(JOINTS, [POS[0], POS[1], POS[2] + 0.2], ROT, 0.3)

    def test_rotation_wrap_at_180_is_not_motion_and_is_averaged(self):
        sampler = PoseSampler()
        for i in range(12):
            roll = 179.99 if i % 2 else -179.99  # same orientation, other side of the wrap
            sampler.add(JOINTS, POS, [roll, 0.5, -45.0], i * 0.05)
        pose = sampler.result()
        self.assertIsNotNone(pose)
        self.assertAlmostEqual(abs(pose["r"][0]), 180.0, places=6)

    def test_time_going_backwards_restarts_the_window(self):
        sampler = PoseSampler()
        self.feed(sampler, 11)
        sampler.add(JOINTS, POS, ROT, 0.1)
        self.assertIsNone(sampler.result())


class PoseCaptureFileTests(unittest.TestCase):
    def pose(self, joints=JOINTS):
        return {"j": list(joints), "p": list(POS), "r": list(ROT), "n": 11, "duration": 0.5}

    def test_written_file_is_read_back_by_the_validator(self):
        with tempfile.TemporaryDirectory() as tmp:
            capture = PoseCaptureFile(Path(tmp) / "captures", backend="ROS 2", wall_clock=lambda: 1_762_800_000.0)
            self.assertIsNone(capture.path)  # nothing is created before the first capture
            self.assertFalse((Path(tmp) / "captures").exists())
            second = list(JOINTS)
            second[0] += 25.0
            capture.append(self.pose())
            capture.append(self.pose(second))
            self.assertEqual(capture.count, 2)
            self.assertEqual(capture.path.parent.parent, Path(tmp) / "captures")  # <dir>/<day>/<file>.jsonl
            records = [json.loads(line) for line in capture.path.read_text(encoding="utf-8").splitlines()]
            self.assertEqual(records[0]["kind"], "cycle_start")
            self.assertEqual(records[0]["backend"], "ROS 2")
            self.assertEqual(records[0]["source"], CAPTURE_SOURCE)
            self.assertEqual([r["kind"] for r in records[1:]], ["pose", "pose"])

            poses = extract_poses_from_cycle(load_cycle(capture.path))
            self.assertEqual(len(poses), 2)
            self.assertEqual(poses[0].source, "captured pose")
            self.assertEqual(list(poses[0].joints_deg), JOINTS)
            self.assertEqual(len(load_telemetry_poses([Path(tmp) / "captures"])), 2)

    def test_an_existing_capture_file_is_never_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            first = PoseCaptureFile(tmp, backend="ROS 2", wall_clock=lambda: 1_762_800_000.0)
            first.append(self.pose())
            before = first.path.read_text(encoding="utf-8")
            second = PoseCaptureFile(tmp, backend="ROS 2", wall_clock=lambda: 1_762_800_000.0)  # same second
            second.append(self.pose())
            self.assertNotEqual(second.path, first.path)
            self.assertEqual(first.path.read_text(encoding="utf-8"), before)

    def test_offline_captures_are_still_skipped_by_the_validator(self):
        with tempfile.TemporaryDirectory() as tmp:
            capture = PoseCaptureFile(Path(tmp), backend="OFFLINE SIMULATION")
            capture.append(self.pose())
            self.assertEqual(extract_poses_from_cycle(load_cycle(capture.path)), [])

    def test_repeated_pose_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            capture = PoseCaptureFile(Path(tmp), backend="ROS 2")
            capture.append(self.pose())
            nearly = list(JOINTS)
            nearly[6] += 0.5
            with self.assertRaises(PoseCaptureError):
                capture.append(self.pose(nearly))
            self.assertEqual(capture.count, 1)

    def test_refuses_runtime_data_locations(self):
        with tempfile.TemporaryDirectory() as tmp:
            decoy_points = Path(tmp) / "cfg" / "phase1_points.json"  # decoys, never the real files
            decoy_telemetry = Path(tmp) / "telemetry"
            for directory in (decoy_telemetry, decoy_telemetry / "2026-11-11", decoy_points.parent):
                with self.subTest(str(directory)):
                    with self.assertRaises(PoseCaptureError):
                        PoseCaptureFile(directory, backend="ROS 2", forbidden_files=(decoy_points,),
                                        forbidden_dirs=(decoy_telemetry, decoy_points.parent))
            self.assertFalse(decoy_telemetry.exists())
            self.assertFalse(decoy_points.parent.exists())

    def test_write_error_is_reported_as_capture_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            blocker = Path(tmp) / "not_a_dir"
            blocker.write_text("x", encoding="utf-8")
            capture = PoseCaptureFile(blocker, backend="ROS 2")
            with self.assertRaises(PoseCaptureError):
                capture.append(self.pose())
            self.assertEqual(capture.count, 0)


class PoseCaptureBoundaryTests(unittest.TestCase):
    """Observer only: no command-path module may import the capture."""

    @staticmethod
    def imports_capture(path):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            names = []
            if isinstance(node, ast.Import):
                names = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or ""] + [a.name for a in node.names]
            if any("pose_capture" in name.split(".") for name in names):
                return True
        return False

    def test_no_command_path_imports_pose_capture(self):
        paths = [ROOT / "kr810_gui" / "ros_node.py"]
        for folder in ("application", "robot", "tasks", "ros", "kord", "mqtt", "offline", "runtime"):
            paths.extend((ROOT / "kr810_gui" / folder).glob("*.py"))
        offenders = [str(p.relative_to(ROOT)) for p in paths if self.imports_capture(p)]
        self.assertEqual(offenders, [])

    def test_detector_positive_control(self):
        self.assertTrue(self.imports_capture(Path(__file__)))

    def test_capture_module_has_no_command_or_transport_imports(self):
        source = (ROOT / "kr810_gui" / "telemetry" / "pose_capture.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        modules = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                modules.update(a.name.split(".")[0] for a in node.names)
            elif isinstance(node, ast.ImportFrom):
                modules.add("." * node.level + (node.module or ""))
        self.assertLessEqual(modules, {"json", "math", "os", "time", "pathlib", "datetime", "__future__"})


if __name__ == "__main__":
    unittest.main()
