"""Observer-only pose capture for kinematics validation (option A, S2 input).

The operator moves the robot with the Teach Pendant and asks the app to record
the current pose. This module only *reads* (joints, controller TCP) through
the application's getters while the robot is at rest, averages a short
window, and appends the pair to a separate capture file:

    <capture_dir>/<YYYY-MM-DD>/poses_<HHMMSS>.jsonl

The file uses the telemetry record shape (a ``cycle_start`` meta line plus
``pose`` records), so ``scripts/validate_kinematics.py <capture_dir>`` reads
it directly. It sends no command, publishes nothing, and refuses to write into
the taught-point file or the telemetry directory.
"""

import json
import math
import os
import time
from datetime import datetime
from pathlib import Path

CAPTURE_SOURCE = "pose_capture"

# Joint fusion in the core prefers KORD only while its sample is <= 0.35 s old;
# require younger feedback so the captured joints are the direct KORD values.
KORD_MAX_AGE_SEC = 0.3

MIN_SAMPLES = 10
MIN_DURATION_SEC = 0.45
JOINT_TOLERANCE_DEG = 0.05
POSITION_TOLERANCE_MM = 0.05
ROTATION_TOLERANCE_DEG = 0.05
DUPLICATE_POSE_DEG = 1.0


class PoseCaptureError(Exception):
    """A capture was refused; the message is shown to the operator."""


def _wrap_deg(value):
    return (value + 180.0) % 360.0 - 180.0


def _finite_vector(values, size, what):
    try:
        vector = [float(v) for v in values]
    except (TypeError, ValueError):
        raise PoseCaptureError(f"{what} không hợp lệ") from None
    if len(vector) != size or not all(math.isfinite(v) for v in vector):
        raise PoseCaptureError(f"{what} không hợp lệ (cần {size} giá trị hữu hạn)")
    return vector


def read_snapshot(ros):
    """One (joints_deg, tcp_pos_mm, tcp_rot_deg) reading, or PoseCaptureError.

    Uses read-only getters only. Refuses while the app itself moves the robot
    or the gripper, while an app jog is active, or when feedback is stale.
    Motion started from the pendant is caught by :class:`PoseSampler`.
    """
    if ros.motion_busy:
        raise PoseCaptureError("robot đang thực hiện lệnh chuyển động của ứng dụng")
    if ros.gripper_busy:
        raise PoseCaptureError("gripper đang hoạt động")
    if getattr(ros, "jog_joint_id", None) is not None or getattr(ros, "jog_linear_axis", None) is not None:
        raise PoseCaptureError("đang jog từ ứng dụng")
    if not ros.kord_feedback_live(max_age_sec=KORD_MAX_AGE_SEC):
        raise PoseCaptureError("không có phản hồi KORD trực tiếp mới (cần KORD đang chạy)")
    tcp = ros.get_current_tcp_pose()
    if not tcp:
        raise PoseCaptureError("chưa có TCP mới từ bộ điều khiển (/kr/system/state)")
    joints = _finite_vector(ros.get_current_joint(), 7, "góc khớp")
    pos = _finite_vector(tcp.get("pos") or (), 3, "vị trí TCP")
    rot = _finite_vector(tcp.get("rot") or (), 3, "hướng TCP")
    return joints, pos, rot


class PoseSampler:
    """Accumulates readings while the robot stays still; pure, injected time."""

    def __init__(self, *, min_samples=MIN_SAMPLES, min_duration_sec=MIN_DURATION_SEC,
                 joint_tolerance_deg=JOINT_TOLERANCE_DEG, position_tolerance_mm=POSITION_TOLERANCE_MM,
                 rotation_tolerance_deg=ROTATION_TOLERANCE_DEG):
        self.min_samples = int(min_samples)
        self.min_duration_sec = float(min_duration_sec)
        self.joint_tolerance_deg = float(joint_tolerance_deg)
        self.position_tolerance_mm = float(position_tolerance_mm)
        self.rotation_tolerance_deg = float(rotation_tolerance_deg)
        self._reset()

    def _reset(self):
        self._reference = None
        self._times = []
        self._sums = None
        self._max_joint = self._max_mm = self._max_rot = 0.0

    def add(self, joints, pos, rot, now):
        joints = _finite_vector(joints, 7, "góc khớp")
        pos = _finite_vector(pos, 3, "vị trí TCP")
        rot = _finite_vector(rot, 3, "hướng TCP")
        now = float(now)
        if self._times and now < self._times[-1]:
            self._reset()  # clock went backwards: never mix windows
        if self._reference is None:
            self._reference = (joints, pos, rot)
            self._sums = [[0.0] * 7, [0.0] * 3, [0.0] * 3]
        ref_j, ref_p, ref_r = self._reference
        d_joint = [a - b for a, b in zip(joints, ref_j)]
        d_pos = [a - b for a, b in zip(pos, ref_p)]
        d_rot = [_wrap_deg(a - b) for a, b in zip(rot, ref_r)]
        max_joint = max(abs(v) for v in d_joint)
        max_mm = max(abs(v) for v in d_pos)
        max_rot = max(abs(v) for v in d_rot)
        if (max_joint > self.joint_tolerance_deg or max_mm > self.position_tolerance_mm
                or max_rot > self.rotation_tolerance_deg):
            self._reset()
            raise PoseCaptureError(
                f"robot chưa đứng yên (lệch {max_joint:.3f}° khớp, {max_mm:.3f} mm, {max_rot:.3f}° hướng)"
            )
        for total, deltas in zip(self._sums, (d_joint, d_pos, d_rot)):
            for i, value in enumerate(deltas):
                total[i] += value
        self._times.append(now)
        self._max_joint = max(self._max_joint, max_joint)
        self._max_mm = max(self._max_mm, max_mm)
        self._max_rot = max(self._max_rot, max_rot)

    @property
    def count(self):
        return len(self._times)

    def result(self):
        """The averaged pose once the window is long enough, else None."""
        n = len(self._times)
        if n < self.min_samples or self._times[-1] - self._times[0] < self.min_duration_sec:
            return None
        ref_j, ref_p, ref_r = self._reference
        mean = [[total / n for total in sums] for sums in self._sums]
        return {
            "j": [r + d for r, d in zip(ref_j, mean[0])],
            "p": [r + d for r, d in zip(ref_p, mean[1])],
            "r": [_wrap_deg(r + d) for r, d in zip(ref_r, mean[2])],
            "n": n,
            "duration": self._times[-1] - self._times[0],
            "spread_deg": self._max_joint,
            "spread_mm": self._max_mm,
            "spread_rot_deg": self._max_rot,
        }


def _absolute(path):
    """Absolute, normalised path without touching the filesystem."""
    return Path(os.path.abspath(os.path.expanduser(str(path))))


def _same_or_inside(path, other):
    return path == other or other in path.parents


class PoseCaptureFile:
    """Append-only capture file, created on the first successful capture."""

    def __init__(self, directory, *, backend, forbidden_files=(), forbidden_dirs=(),
                 wall_clock=time.time, duplicate_deg=DUPLICATE_POSE_DEG):
        self.directory = _absolute(directory)
        for forbidden in [_absolute(p) for p in forbidden_dirs] + [_absolute(p) for p in forbidden_files]:
            if _same_or_inside(self.directory, forbidden) or _same_or_inside(forbidden, self.directory):
                raise PoseCaptureError(
                    f"thư mục ghi tư thế trùng với dữ liệu vận hành ({forbidden}); chọn thư mục khác"
                )
        self.backend = str(backend)
        self._wall_clock = wall_clock
        self._duplicate_deg = float(duplicate_deg)
        self._captured = []
        self.path = None

    @property
    def count(self):
        return len(self._captured)

    def _open_new_file(self, now):
        stamp = datetime.fromtimestamp(now)
        folder = self.directory / stamp.strftime("%Y-%m-%d")
        folder.mkdir(parents=True, exist_ok=True)
        base = f"poses_{stamp.strftime('%H%M%S')}"
        for suffix in [""] + [f"_{i}" for i in range(2, 100)]:
            candidate = folder / f"{base}{suffix}.jsonl"
            try:
                return candidate, open(candidate, "x", encoding="utf-8")  # never overwrite
            except FileExistsError:
                continue
        raise PoseCaptureError(f"không tạo được tệp mới trong {folder}")

    def append(self, pose):
        joints = _finite_vector(pose.get("j") or (), 7, "góc khớp")
        for previous in self._captured:
            if max(abs(a - b) for a, b in zip(joints, previous)) < self._duplicate_deg:
                raise PoseCaptureError("tư thế này đã được ghi - hãy jog sang tư thế khác")
        now = float(self._wall_clock())
        record = {"v": 1, "kind": "pose", "t": now, **pose}
        lines = [record]
        try:
            if self.path is None:
                path, handle = self._open_new_file(now)
                meta = {"v": 1, "kind": "cycle_start", "t": now, "backend": self.backend,
                        "source": CAPTURE_SOURCE, "points": {}}
                lines.insert(0, meta)
            else:
                path, handle = self.path, open(self.path, "a", encoding="utf-8")
            with handle:
                handle.write("".join(json.dumps(line) + "\n" for line in lines))
                handle.flush()
                os.fsync(handle.fileno())
        except OSError as exc:
            raise PoseCaptureError(f"không ghi được tệp: {exc}") from exc
        self.path = path
        self._captured.append(joints)
        return path
