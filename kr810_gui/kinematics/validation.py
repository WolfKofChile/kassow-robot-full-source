"""S2: validate the nominal KR810 model against measured (joints, TCP) pairs.

Input pairs are joint angles (degrees, as the controller/KORD reports them)
and the TCP pose the controller reports (mm; roll/pitch/yaw degrees in an
unknown Euler convention). The validation fits, by least squares:

* the tool offset (model flange -> controller TCP), optionally a base-frame
  translation (the controller's reported frame vs. the model base);
* the joint sign convention (all 128 sign patterns; the model is usable only
  if the identity mapping fits);
* small per-joint zero offsets (diagnostic only, never applied);
* the Euler convention of the reported orientation and the tool rotation.

It passes only with enough, well-spread poses and a position residual within
the gate. Offline-simulation cycles are never used: their TCP is invented.
Read-only: nothing here commands the robot.
"""

import itertools
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from ..telemetry.analysis import cycle_files, load_cycle

MIN_POSES = 6
DEFAULT_GATE_MM = 1.0
DEFAULT_ROTATION_GATE_DEG = 0.5
# A sign pattern other than the model's replaces it only if its score (position
# residual / gate + orientation residual / gate) is better by at least this
# much: noise alone must never flip a joint whose sign the data cannot
# identify (e.g. joint 7 with a tool along the flange axis and no orientation).
SIGN_SWITCH_MARGIN = 1.0
TAUGHT_KEYS = ("point_a", "point_a_prime", "point_b", "point_b_prime")


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


# Reported (a, b, c) in degrees, in the order the controller publishes them.
EULER_CONVENTIONS = {
    "Rz(c)·Ry(b)·Rx(a)": lambda a, b, c: _rz(c) @ _ry(b) @ _rx(a),  # ROS/URDF roll-pitch-yaw
    "Rx(a)·Ry(b)·Rz(c)": lambda a, b, c: _rx(a) @ _ry(b) @ _rz(c),
    "Rz(a)·Ry(b)·Rx(c)": lambda a, b, c: _rz(a) @ _ry(b) @ _rx(c),
    "Rz(a)·Ry(b)·Rz(c)": lambda a, b, c: _rz(a) @ _ry(b) @ _rz(c),
}


@dataclass(frozen=True)
class MeasuredPose:
    joints_deg: tuple
    pos_mm: tuple
    rot_deg: object  # tuple of three angles, or None when not recorded
    source: str = ""


@dataclass(frozen=True)
class ValidationReport:
    count: int
    sufficient: bool
    passed: bool
    gate_mm: float
    joint_signs: tuple
    tool_offset_mm: tuple
    base_offset_mm: object
    position_rms_mm: float
    position_max_mm: float
    identity_position_max_mm: float
    joint_offsets_deg: tuple
    refined_position_max_mm: float
    rotation_convention: object
    rotation_rms_deg: object
    rotation_max_deg: object
    tool_rotation_rpy_deg: object
    notes: tuple = field(default_factory=tuple)

    def summary(self):
        verdict = "PASS" if self.passed else ("INSUFFICIENT DATA" if not self.sufficient else "FAIL")
        lines = [
            f"KR810 model validation: {verdict}  ({self.count} poses, gate {self.gate_mm:.2f} mm)",
            f"  joint signs           : {self.joint_signs}",
            f"  tool offset [mm]      : ({', '.join(f'{v:.3f}' for v in self.tool_offset_mm)})",
        ]
        if self.base_offset_mm is not None:
            lines.append(f"  base offset [mm]      : ({', '.join(f'{v:.3f}' for v in self.base_offset_mm)})")
        lines += [
            f"  position residual     : rms {self.position_rms_mm:.3f} mm, max {self.position_max_mm:.3f} mm",
            f"  identity-sign max     : {self.identity_position_max_mm:.3f} mm",
            f"  zero offsets [deg]    : ({', '.join(f'{v:.3f}' for v in self.joint_offsets_deg)})"
            f"  -> refined max {self.refined_position_max_mm:.3f} mm (diagnostic only)",
        ]
        if self.rotation_convention is None:
            lines.append("  orientation           : not evaluated (no reported orientation)")
        else:
            lines += [
                f"  orientation convention: {self.rotation_convention}",
                f"  orientation residual  : rms {self.rotation_rms_deg:.3f} deg, max {self.rotation_max_deg:.3f} deg",
                f"  tool rotation rpy [deg]: ({', '.join(f'{v:.3f}' for v in self.tool_rotation_rpy_deg)})",
            ]
        lines += [f"  note: {note}" for note in self.notes]
        return "\n".join(lines)


def _joint_config(pose, signs, offsets_rad):
    return np.radians(np.asarray(pose.joints_deg, dtype=float)) * np.asarray(signs) + offsets_rad


def _fit_position(chain, poses, signs, offsets_rad, fit_base):
    """Linear least squares for tool (and base) offsets; returns (tool, base, residual norms, rank_ok)."""
    blocks, rhs = [], []
    for pose in poses:
        T = chain.forward(_joint_config(pose, signs, offsets_rad))
        block = T[:3, :3] if not fit_base else np.hstack([T[:3, :3], np.eye(3)])
        blocks.append(block)
        rhs.append(np.asarray(pose.pos_mm, dtype=float) - T[:3, 3] * 1000.0)
    A, b = np.vstack(blocks), np.concatenate(rhs)
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    residuals = np.linalg.norm((A @ x - b).reshape(-1, 3), axis=1)
    rank_ok = np.linalg.matrix_rank(A, tol=1e-6) == A.shape[1]
    tool = x[:3]
    base = x[3:] if fit_base else None
    return tool, base, residuals, rank_ok


def _refine_zero_offsets(chain, poses, signs, fit_base, iterations=20):
    """Levenberg-Marquardt on per-joint zero offsets (variable projection)."""
    offsets = np.zeros(chain.dof)

    def residual(offs):
        tool, base, _r, _ok = _fit_position(chain, poses, signs, offs, fit_base)
        values = []
        for pose in poses:
            T = chain.forward(_joint_config(pose, signs, offs))
            predicted = T[:3, 3] * 1000.0 + T[:3, :3] @ tool + (base if base is not None else 0.0)
            values.append(np.asarray(pose.pos_mm, dtype=float) - predicted)
        return np.concatenate(values)

    current = residual(offsets)
    damping = 1e-3
    for _ in range(iterations):
        h = 1e-6
        J = np.column_stack([(residual(offsets + h * e) - current) / h for e in np.eye(chain.dof)])
        step = np.linalg.solve(J.T @ J + damping * np.eye(chain.dof), -J.T @ current)
        candidate = offsets + step
        trial = residual(candidate)
        if trial @ trial < current @ current:
            offsets, current, damping = candidate, trial, damping * 0.3
            if np.abs(step).max() < 1e-9:
                break
        else:
            damping *= 10.0
    return offsets, float(np.linalg.norm(current.reshape(-1, 3), axis=1).max())


def _project_rotation(M):
    U, _s, Vt = np.linalg.svd(M)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def _angle(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))


def _rpy_deg(R):
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    return (math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(pitch), math.degrees(math.atan2(R[1, 0], R[0, 0])))


def _fit_orientation(chain, poses, signs):
    if not poses or any(p.rot_deg is None for p in poses):
        return None, None, None, None
    flanges = [chain.forward(_joint_config(p, signs, np.zeros(chain.dof)))[:3, :3] for p in poses]
    best = None
    for name, build in EULER_CONVENTIONS.items():
        measured = [build(*np.radians(np.asarray(p.rot_deg, dtype=float))) for p in poses]
        R_tool = _project_rotation(sum(F.T @ M for F, M in zip(flanges, measured)))
        errors = np.array([_angle((F @ R_tool).T @ M) for F, M in zip(flanges, measured)])
        rms = float(np.sqrt(np.mean(errors ** 2)))
        if best is None or rms < best[1]:
            best = (name, rms, float(errors.max()), _rpy_deg(R_tool))
    return best


def validate_model(chain, poses, *, gate_mm=DEFAULT_GATE_MM, rotation_gate_deg=DEFAULT_ROTATION_GATE_DEG,
                   fit_base_offset=False, search_signs=True):
    poses = [p for p in poses if len(p.joints_deg) == chain.dof and len(p.pos_mm) == 3]
    identity = (1,) * chain.dof
    zeros = np.zeros(chain.dof)
    notes = []
    if not poses:
        return ValidationReport(0, False, False, gate_mm, identity, (0.0, 0.0, 0.0), None, math.inf, math.inf,
                                math.inf, tuple(zeros), math.inf, None, None, None, None, ("no usable poses",))
    def score(candidate):
        fit = _fit_position(chain, poses, candidate, zeros, fit_base_offset)
        value = float(fit[2].max()) / gate_mm
        rotation_fit = _fit_orientation(chain, poses, candidate)
        if rotation_fit[0] is not None:
            value += rotation_fit[2] / rotation_gate_deg
        return value, fit

    identity_score, (tool, base, residuals, rank_ok) = score(identity)
    identity_max = float(residuals.max())
    signs = identity
    if search_signs:
        best_score, best = identity_score, None
        for candidate in itertools.product((1, -1), repeat=chain.dof):
            if candidate == identity:
                continue
            value, fit = score(candidate)
            if value < best_score:
                best_score, best = value, (candidate, fit)
        if best is not None and best_score <= identity_score - SIGN_SWITCH_MARGIN:
            signs, (tool, base, residuals, rank_ok) = best[0], best[1]
    sufficient = len(poses) >= MIN_POSES and bool(rank_ok)
    if not sufficient:
        notes.append(f"need at least {MIN_POSES} well-spread poses (got {len(poses)})")
    if signs != identity:
        flipped = [i + 1 for i, s in enumerate(signs) if s < 0]
        notes.append(f"joint sign convention differs from the model for joints {flipped}; "
                     "the model must not be used until the mapping is fixed")
    offsets, refined_max = (_refine_zero_offsets(chain, poses, signs, fit_base_offset)
                            if sufficient else (zeros, math.inf))
    rotation = _fit_orientation(chain, poses, signs)
    convention, rot_rms, rot_max, tool_rpy = rotation if rotation[0] is not None else (None, None, None, None)
    position_max = float(residuals.max())
    passed = (
        sufficient
        and signs == identity
        and position_max <= gate_mm
        and (rot_max is None or rot_max <= rotation_gate_deg)
    )
    if sufficient and position_max > gate_mm:
        notes.append(f"position residual {position_max:.3f} mm exceeds the {gate_mm:.2f} mm gate")
    return ValidationReport(
        count=len(poses),
        sufficient=sufficient,
        passed=passed,
        gate_mm=float(gate_mm),
        joint_signs=tuple(int(s) for s in signs),
        tool_offset_mm=tuple(float(v) for v in tool),
        base_offset_mm=tuple(float(v) for v in base) if base is not None else None,
        position_rms_mm=float(np.sqrt(np.mean(residuals ** 2))),
        position_max_mm=position_max,
        identity_position_max_mm=identity_max,
        joint_offsets_deg=tuple(float(v) for v in np.degrees(offsets)),
        refined_position_max_mm=float(refined_max),
        rotation_convention=convention,
        rotation_rms_deg=rot_rms,
        rotation_max_deg=rot_max,
        tool_rotation_rpy_deg=tuple(tool_rpy) if tool_rpy is not None else None,
        notes=tuple(notes),
    )


def _vector(values, length):
    try:
        out = tuple(float(v) for v in values)
    except (TypeError, ValueError):
        return None
    return out if len(out) == length and all(math.isfinite(v) for v in out) else None


def extract_poses_from_cycle(cycle, *, stationary_deg=0.05, stationary_mm=0.05):
    """Usable (joints, TCP) pairs from one parsed telemetry cycle.

    Taught points (recorded at rest), operator-captured ``pose`` records
    (telemetry/pose_capture.py, averaged at rest) and stationary consecutive
    samples are used; offline-simulation cycles are skipped entirely.
    """
    meta = cycle.get("meta") or {}
    if "OFFLINE" in str(meta.get("backend", "")).upper():
        return []
    poses, seen = [], set()

    def add(joints, pos, rot, source):
        key = tuple(round(v, 2) for v in joints)
        if key not in seen:
            seen.add(key)
            poses.append(MeasuredPose(joints, pos, rot, source))

    points = meta.get("points") or {}
    for key in TAUGHT_KEYS:
        joints = _vector(points.get(key) or (), 7)
        tcp = points.get(f"{key}_tcp") or {}
        pos = _vector(tcp.get("pos") or (), 3) if isinstance(tcp, dict) else None
        if joints and pos:
            add(joints, pos, _vector(tcp.get("rot") or (), 3), f"taught {key}")
    for event in cycle.get("events") or []:
        if isinstance(event, dict) and event.get("kind") == "pose":
            joints, pos = _vector(event.get("j") or (), 7), _vector(event.get("p") or (), 3)
            if joints and pos:
                add(joints, pos, _vector(event.get("r") or (), 3), "captured pose")
    previous = None
    for sample in cycle.get("samples") or []:
        joints, pos = _vector(sample.get("j") or (), 7), _vector(sample.get("p") or (), 3)
        current = (joints, pos, _vector(sample.get("r") or (), 3)) if joints and pos else None
        if current and previous:
            still_joints = max(abs(a - b) for a, b in zip(current[0], previous[0])) <= stationary_deg
            still_tcp = max(abs(a - b) for a, b in zip(current[1], previous[1])) <= stationary_mm
            if still_joints and still_tcp:
                add(current[0], current[1], current[2], "stationary sample")
        previous = current
    return poses


def load_telemetry_poses(paths, **kwargs):
    """Poses from explicitly given telemetry files/directories (no default location)."""
    if not paths:
        raise ValueError("give at least one telemetry file or directory explicitly")
    poses = []
    for raw in paths:
        path = Path(raw).expanduser()
        if path.is_dir():
            files = cycle_files(path)
        elif path.is_file():
            files = [path]
        else:
            raise FileNotFoundError(f"telemetry path not found: {path}")
        for file in files:
            poses.extend(extract_poses_from_cycle(load_cycle(file), **kwargs))
    return poses
