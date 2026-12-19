"""Manual "Đi tới": checks of the typed numbers and the MoveLinear leg plan.

Pure computation (spec docs/superpowers/specs/2026-12-11-manual-go-to-design.md).
Used by the GUI (to lock the button) and again by the application core, which
never trusts the GUI. Numbers are refused, never clamped. Units: deg, mm.
"""

import math

from ..settings.motion import (
    GO_TO_JOINT_LIMITS_DEG,
    GO_TO_JOINT_SPEED_DEG_S,
    GO_TO_MAX_AXIS_MM,
    GO_TO_MIN_CHANGE_MM,
    GO_TO_MIN_Z_MM,
    GO_TO_XYZ_SPEED_MM_S,
)

_EPS = 1e-6  # float noise at the edges (e.g. 141.9 + 300.0)


def _numbers(values, size):
    """``size`` finite floats, or None."""
    try:
        out = [float(v) for v in values]
    except (TypeError, ValueError):
        return None
    return out if len(out) == size and all(math.isfinite(v) for v in out) else None


def _speed_error(speed, limits, unit):
    low, high = limits
    value = _numbers([speed], 1)
    if value is None or not low <= value[0] <= high:
        return f"tốc độ phải từ {low:g} đến {high:g} {unit}"
    return None


def joint_limit_error(joint, value):
    """Why ``value`` (deg) is not allowed for joint index ``joint``, or None."""
    low, high = GO_TO_JOINT_LIMITS_DEG[joint]
    if not low - _EPS <= float(value) <= high + _EPS:
        return f"J{joint + 1}: giới hạn {low:g}…{high:g}°"
    return None


def xyz_limit_error(axis, current, value):
    """Why ``value`` (mm) is not allowed for axis 0/1/2 from ``current``, or None."""
    name = "XYZ"[axis]
    if axis == 2 and float(value) < GO_TO_MIN_Z_MM - _EPS:
        return f"Z thấp nhất {GO_TO_MIN_Z_MM:g} mm"
    if abs(float(value) - float(current)) > GO_TO_MAX_AXIS_MM + _EPS:
        return f"{name}: xa hơn {GO_TO_MAX_AXIS_MM:g} mm"
    return None


def check_joint_target(target, speed):
    values = _numbers(target, 7) if target is not None else None
    if values is None:
        return False, "cần đúng 7 góc khớp hợp lệ"
    error = next((e for e in (joint_limit_error(i, v) for i, v in enumerate(values)) if e), None)
    error = error or _speed_error(speed, GO_TO_JOINT_SPEED_DEG_S, "°/s")
    return (False, error) if error else (True, "")


def check_xyz_target(current, target, speed):
    now = _numbers(current, 3) if current is not None else None
    goal = _numbers(target, 3) if target is not None else None
    if now is None or goal is None:
        return False, "cần đủ X, Y, Z hợp lệ"
    error = next((e for e in (xyz_limit_error(i, now[i], goal[i]) for i in range(3)) if e), None)
    error = error or _speed_error(speed, GO_TO_XYZ_SPEED_MM_S, "mm/s")
    if error is None and not plan_legs(now, goal):
        error = "đích trùng vị trí hiện tại"
    return (False, error) if error else (True, "")


def plan_legs(current, target):
    """Straight-line targets from ``current`` to ``target`` (0, 1 or 2 absolute XYZ points).

    Going down: sideways first, then straight down. Going up: straight up first.
    """
    now, goal = [float(v) for v in current], tuple(float(v) for v in target)
    xy = math.hypot(goal[0] - now[0], goal[1] - now[1]) >= GO_TO_MIN_CHANGE_MM
    dz = goal[2] - now[2]
    z = abs(dz) >= GO_TO_MIN_CHANGE_MM
    if not xy and not z:
        return []
    if not (xy and z):
        return [goal]
    corner = (goal[0], goal[1], now[2]) if dz < 0 else (now[0], now[1], goal[2])
    return [corner, goal]
