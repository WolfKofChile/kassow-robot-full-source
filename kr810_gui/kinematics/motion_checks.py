"""Pre-send checks for Cartesian XYZ motion (S3, S4). Pure model computation.

Nothing here sends a command. The application uses these results to *refuse*
or *slow* an operator's XYZ request before anything reaches the robot.

A pure translation with fixed orientation moves every point of the tool by the
same vector, so the flange of the nominal model can stand in for the TCP: the
tool offset is not needed for the straight-line checks. Only the joint-step
model-consistency check (``model_position_error_mm``) uses a tool offset.

Units: joints in degrees, Cartesian values in millimetres at this interface;
the chain works in radians and metres internally.
"""

import math
from dataclasses import dataclass

import numpy as np

from .chain import SINGULAR_CONDITION_NUMBER, WARN_CONDITION_NUMBER
from .ik import rotation_vector, solve_ik


def _joints_rad(chain, joints_deg):
    values = np.asarray([float(v) for v in joints_deg], dtype=float)
    if values.shape != (chain.dof,) or not np.all(np.isfinite(values)):
        raise ValueError(f"expected {chain.dof} finite joint values")
    return np.radians(values)


def _delta_m(delta_mm):
    values = np.asarray([float(v) for v in delta_mm], dtype=float)
    if values.shape != (3,) or not np.all(np.isfinite(values)):
        raise ValueError("expected 3 finite step values")
    return values / 1000.0


def _translated(pose, delta_m, fraction):
    target = pose.copy()
    target[:3, 3] += delta_m * fraction
    return target


def singularity_speed_scale(condition):
    """1 below WARN (17), linearly down to 0 at SINGULAR (30): MoveIt Servo's
    velocity-scaling band (Humble defaults)."""
    try:
        value = float(condition)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(value) or value >= SINGULAR_CONDITION_NUMBER:
        return 0.0
    if value <= WARN_CONDITION_NUMBER:
        return 1.0
    return (SINGULAR_CONDITION_NUMBER - value) / (SINGULAR_CONDITION_NUMBER - WARN_CONDITION_NUMBER)


@dataclass(frozen=True)
class LinearStepCheck:
    ok: bool
    reason: str
    worst_condition: float

    @property
    def near_singular(self):
        return self.worst_condition >= WARN_CONDITION_NUMBER


def check_linear_path(chain, joints_deg, deltas_mm, **kwargs):
    """Consecutive straight lines from ``joints_deg``; the worst condition over all of them.

    Zero-length segments are skipped. The failing segment is named (1-based).
    """
    q_deg = list(joints_deg)
    worst = 0.0
    for n, delta in enumerate(deltas_mm, 1):
        if float(np.linalg.norm(np.asarray(delta, dtype=float))) <= 1e-9:
            continue
        check, q_end = _follow_line(chain, q_deg, delta, **kwargs)
        if not check.ok:
            return LinearStepCheck(False, f"segment {n}: {check.reason}", max(worst, check.worst_condition))
        worst = max(worst, check.worst_condition)
        q_deg = list(np.degrees(q_end))
    return LinearStepCheck(True, "", worst)


def check_linear_step(chain, joints_deg, delta_mm, *, sample_mm=1.0, max_samples=60, max_sample_joint_deg=5.0):
    """S3: follow the straight line in small samples with seeded IK.

    Refuses when the start or any sample is singular (condition >= 30), the
    model cannot follow the line (IK does not converge), the line leaves the
    joint limits, or the joints jump between samples (a singularity sign).
    The redundant arm may choose another elbow pose than the controller; the
    check is an estimate that only ever refuses or flags.
    """
    return _follow_line(chain, joints_deg, delta_mm, sample_mm=sample_mm, max_samples=max_samples,
                        max_sample_joint_deg=max_sample_joint_deg)[0]


def _follow_line(chain, joints_deg, delta_mm, *, sample_mm=1.0, max_samples=60, max_sample_joint_deg=5.0):
    """``(LinearStepCheck, final joints rad)`` for one straight line (see check_linear_step)."""
    try:
        q = _joints_rad(chain, joints_deg)
        delta = _delta_m(delta_mm)
    except (TypeError, ValueError) as exc:
        return LinearStepCheck(False, f"invalid input: {exc}", math.inf), None
    distance_mm = float(np.linalg.norm(delta)) * 1000.0
    if distance_mm <= 1e-9:
        return LinearStepCheck(False, "zero step", math.inf), q
    worst = chain.singularity(q).condition_number
    if worst >= SINGULAR_CONDITION_NUMBER:
        return LinearStepCheck(False, f"start pose is singular (condition {worst:.0f} >= 30)", worst), q
    start = chain.forward(q)
    count = int(min(max_samples, max(1, math.ceil(distance_mm / float(sample_mm)))))
    for i in range(1, count + 1):
        result = solve_ik(chain, _translated(start, delta, i / count), q)
        where = f"{distance_mm * i / count:.1f} mm along the line"
        if not result.converged:
            return LinearStepCheck(False, f"model cannot follow the line at {where} (near singular or out of reach)", worst), q
        if not result.within_limits:
            return LinearStepCheck(False, f"line leaves the joint limits at {where}", worst), q
        jump = math.degrees(float(np.max(np.abs(result.q - q))))
        if jump > max_sample_joint_deg:
            return LinearStepCheck(False, f"joint jump {jump:.1f} deg at {where}: near singular", worst), q
        worst = max(worst, result.singularity.condition_number)
        if worst >= SINGULAR_CONDITION_NUMBER:
            return LinearStepCheck(False, f"line reaches a singular pose (condition {worst:.0f}) at {where}", worst), q
        q = result.q
    return LinearStepCheck(True, "", worst), q


@dataclass(frozen=True)
class JointStepPlan:
    ok: bool
    reason: str
    target_deg: tuple = ()
    worst_condition: float = math.inf
    max_joint_change_deg: float = math.inf
    max_deviation_mm: float = math.inf
    max_rotation_deviation_deg: float = math.inf


def _segment_distance(point, start, delta):
    length_sq = float(delta @ delta)
    t = 0.0 if length_sq <= 0.0 else min(1.0, max(0.0, float((point - start) @ delta) / length_sq))
    return float(np.linalg.norm(point - (start + delta * t)))


def plan_joint_step(
    chain,
    joints_deg,
    delta_mm,
    *,
    max_joint_change_deg=10.0,
    limit_margin_deg=2.0,
    max_deviation_mm=1.0,
    max_rotation_deviation_deg=0.5,
    max_condition=WARN_CONDITION_NUMBER,
    path_samples=20,
):
    """S4: joint target for a translation with fixed orientation, plus gates.

    The robot will interpolate in joint space (MoveJoint), so the path is
    checked as such: every interpolated sample must stay well conditioned
    (below WARN by default, stricter than S3 because this path is ours), close
    to the straight line and close to the start orientation.
    """
    try:
        q = _joints_rad(chain, joints_deg)
        delta = _delta_m(delta_mm)
    except (TypeError, ValueError) as exc:
        return JointStepPlan(False, f"invalid input: {exc}")
    if float(np.linalg.norm(delta)) <= 1e-12:
        return JointStepPlan(False, "zero step")
    margin = math.radians(float(limit_margin_deg))
    lower, upper = chain.lower_limits + margin, chain.upper_limits - margin
    if np.any(q < lower) or np.any(q > upper):
        return JointStepPlan(False, f"start pose is within {limit_margin_deg:.0f} deg of a joint limit")
    start = chain.forward(q)
    result = solve_ik(chain, _translated(start, delta, 1.0), q)
    if not result.converged:
        return JointStepPlan(False, "IK did not converge (out of reach or near singular)")
    target = result.q
    if np.any(target < lower) or np.any(target > upper):
        return JointStepPlan(False, f"target is within {limit_margin_deg:.0f} deg of a joint limit")
    change = math.degrees(float(np.max(np.abs(target - q))))
    if change > max_joint_change_deg:
        return JointStepPlan(False, f"joint change {change:.1f} deg exceeds {max_joint_change_deg:.1f} deg", max_joint_change_deg=change)
    worst = deviation = rotation = 0.0
    p0, R0 = start[:3, 3], start[:3, :3]
    for k in range(int(path_samples) + 1):
        sample = q + (target - q) * (k / int(path_samples))
        worst = max(worst, chain.singularity(sample).condition_number)
        pose = chain.forward(sample)
        deviation = max(deviation, _segment_distance(pose[:3, 3], p0, delta) * 1000.0)
        rotation = max(rotation, math.degrees(float(np.linalg.norm(rotation_vector(pose[:3, :3] @ R0.T)))))
    common = dict(worst_condition=worst, max_joint_change_deg=change, max_deviation_mm=deviation,
                  max_rotation_deviation_deg=rotation)
    if worst >= max_condition:
        return JointStepPlan(False, f"joint path passes near a singular pose (condition {worst:.0f})", **common)
    if deviation > max_deviation_mm:
        return JointStepPlan(False, f"joint path deviates {deviation:.2f} mm from the straight line", **common)
    if rotation > max_rotation_deviation_deg:
        return JointStepPlan(False, f"tool orientation drifts {rotation:.2f} deg along the joint path", **common)
    return JointStepPlan(True, "", tuple(float(v) for v in np.degrees(target)), **common)


def model_position_error_mm(chain, joints_deg, tcp_pos_mm, tool_offset_mm):
    """Distance between the model TCP (flange + tool offset) and the reported TCP."""
    try:
        q = _joints_rad(chain, joints_deg)
        tcp = np.asarray([float(v) for v in tcp_pos_mm], dtype=float)
        tool = np.asarray([float(v) for v in tool_offset_mm], dtype=float)
        if tcp.shape != (3,) or tool.shape != (3,) or not np.all(np.isfinite(np.concatenate([tcp, tool]))):
            return math.inf
    except (TypeError, ValueError):
        return math.inf
    pose = chain.forward(q)
    model = pose[:3, 3] * 1000.0 + pose[:3, :3] @ tool
    return float(np.linalg.norm(model - tcp))
