"""Camera pixel -> KR810 BASE pick coordinates for the off-axis camera.

The robot is photographed at a fixed capture pose C; a disc lying exactly at
the nominal pick point N appears at ``reference_pixel``. ``mm_per_px`` maps a
pixel difference to a BASE XY difference (measured by moving the robot
+-10 mm). With the robot at R (same Z and tool orientation as C) and the
disc seen at pixel p:

    d = (R - C) + M @ (ref - p)      disc offset from N (mm)
    verify = C + d  (capture Z)      approach / pick = N + d
"""

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

import numpy as np

from ..settings.camera_pick import HARD_LIMIT_XY_MM

MM_PER_PX_RANGE = (0.2, 0.6)
MIN_BACKGROUND_ROWS = 40  # tray-free strip of fixed machinery used by the background gate


class CalibrationError(ValueError):
    """The calibration file is missing or invalid (message names the field)."""


@dataclass(frozen=True)
class CameraPickCalibration:
    reference_pixel: np.ndarray
    mm_per_px: np.ndarray
    px_per_mm: np.ndarray
    capture_tcp: np.ndarray
    capture_rpy: np.ndarray
    capture_joints: Tuple[float, ...]
    pick_tcp: np.ndarray
    approach_z: float
    limits_xy: Tuple[float, float]       # widest reach per axis (display)
    limits_x: Tuple[float, float]        # allowed disc offset range (min, max) mm
    limits_y: Tuple[float, float]
    focus_absolute: Optional[int]
    created: str
    background_image: Path
    background_rows: Tuple[int, int]
    verified: bool = True  # False after an in-app recalibration until the operator confirms a concentric pick
    image_size: Tuple[int, int] = (1280, 720)  # camera frame size; its middle is the camera centre


@dataclass(frozen=True)
class PickSolution:
    offset_mm: np.ndarray       # d: disc offset from the nominal pick point (limits, pick pose)
    residual_mm: np.ndarray     # M (ref - p): what is left to the reference pixel
    verify_tcp: np.ndarray      # C + d + s: the camera centre straight above the disc (capture Z)
    approach_tcp: np.ndarray
    pick_tcp: np.ndarray
    from_camera_mm: np.ndarray  # r = M (c0 - p): disc seen from the camera centre (verify pass/fail)


def _vector(data, keys, size):
    name = ".".join(keys)
    value = data
    try:
        for key in keys:
            value = value[key]
        arr = np.asarray(value, dtype=float)
    except (KeyError, TypeError, ValueError):
        raise CalibrationError(f"calibration field {name} is missing or not numeric") from None
    if arr.shape != (size,) or not np.all(np.isfinite(arr)):
        raise CalibrationError(f"calibration field {name} must be {size} finite numbers")
    return arr


def _number(data, key):
    try:
        value = float(data[key])
    except (KeyError, TypeError, ValueError):
        raise CalibrationError(f"calibration field {key} is missing or not numeric") from None
    if not math.isfinite(value):
        raise CalibrationError(f"calibration field {key} must be finite")
    return value


def load_calibration(path) -> CameraPickCalibration:
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except OSError as exc:
        raise CalibrationError(f"cannot read calibration {path}: {exc}") from None
    except ValueError as exc:
        raise CalibrationError(f"calibration {path} is not valid JSON: {exc}") from None
    if not isinstance(data, dict):
        raise CalibrationError("calibration must be a JSON object")

    ref = _vector(data, ["reference_pixel"], 2)
    try:
        M = np.asarray(data["mm_per_px"], dtype=float)
    except (KeyError, TypeError, ValueError):
        raise CalibrationError("calibration field mm_per_px is missing or not numeric") from None
    if M.shape != (2, 2) or not np.all(np.isfinite(M)) or abs(np.linalg.det(M)) < 1e-9:
        raise CalibrationError("calibration field mm_per_px must be a non-singular 2x2 matrix")
    scales = np.linalg.norm(M, axis=0)
    if np.any(scales < MM_PER_PX_RANGE[0]) or np.any(scales > MM_PER_PX_RANGE[1]):
        raise CalibrationError(f"calibration field mm_per_px scale {np.round(scales, 3).tolist()} "
                               f"outside {MM_PER_PX_RANGE} mm/px")

    capture_tcp = _vector(data, ["capture_pose", "tcp_mm"], 3)
    capture_rpy = _vector(data, ["capture_pose", "rpy_deg"], 3)
    joints = _vector(data, ["capture_pose", "joints_deg"], 7)
    pick_tcp = _vector(data, ["pick_pose", "tcp_mm"], 3)
    approach_z = _number(data, "approach_z_mm")
    if not pick_tcp[2] < approach_z < capture_tcp[2]:
        raise CalibrationError("calibration field approach_z_mm must lie between pick Z and capture Z")

    limits = data.get("limits_mm")
    ranges = []
    for axis, cap in zip(("x", "y"), HARD_LIMIT_XY_MM):
        try:
            raw = limits[axis]
            lo, hi = (-float(raw), float(raw)) if not isinstance(raw, (list, tuple)) else (float(raw[0]), float(raw[1]))
        except (KeyError, TypeError, ValueError, IndexError):
            raise CalibrationError("calibration field limits_mm needs x and y as a number (±) or [min, max]") from None
        if not (-cap <= lo < 0.0 < hi <= cap) or not (math.isfinite(lo) and math.isfinite(hi)):
            raise CalibrationError(f"calibration field limits_mm {axis} {[lo, hi]} must satisfy "
                                   f"-{cap:g} <= min < 0 < max <= {cap:g}")
        ranges.append((lo, hi))
    limits_xy = tuple(max(-lo, hi) for lo, hi in ranges)

    background = data.get("background")
    try:
        image = Path(background["image"]).expanduser()
        rows = (int(background["rows"][0]), int(background["rows"][1]))
    except (KeyError, TypeError, ValueError, IndexError):
        raise CalibrationError("calibration field background needs image and rows [first, last] "
                               "(reference photo of the fixed machinery at the capture pose)") from None
    if not image.is_absolute():
        image = Path(path).expanduser().resolve().parent / image
    if not image.is_file():
        raise CalibrationError(f"calibration field background image {image} does not exist")
    if not (0 <= rows[0] < rows[1] and rows[1] - rows[0] >= MIN_BACKGROUND_ROWS):
        raise CalibrationError(f"calibration field background rows {list(rows)} must be increasing and span "
                               f">= {MIN_BACKGROUND_ROWS} rows")

    focus = data.get("focus_absolute")
    return CameraPickCalibration(
        reference_pixel=ref, mm_per_px=M, px_per_mm=np.linalg.inv(M),
        capture_tcp=capture_tcp, capture_rpy=capture_rpy, capture_joints=tuple(float(v) for v in joints),
        pick_tcp=pick_tcp, approach_z=approach_z, limits_xy=limits_xy, limits_x=ranges[0], limits_y=ranges[1],
        focus_absolute=int(focus) if isinstance(focus, (int, float)) and math.isfinite(focus) else None,
        created=str(data.get("created", "")),
        background_image=image,
        background_rows=rows,
        verified=bool(data.get("verified", True)),
        image_size=_image_size(data.get("image_size", (1280, 720))),
    )


def _image_size(value):
    try:
        w, h = int(value[0]), int(value[1])
    except (TypeError, ValueError, IndexError):
        raise CalibrationError("calibration field image_size must be [width, height]") from None
    if not (w > 0 and h > 0):
        raise CalibrationError(f"calibration field image_size {[w, h]} must be positive")
    return (w, h)


def camera_centre(cal: CameraPickCalibration) -> np.ndarray:
    """c0: the middle of the camera image (the "TÂM CAMERA" both apps draw)."""
    return np.asarray(cal.image_size, dtype=float) / 2.0


def shift_mm(cal: CameraPickCalibration, shift_px) -> float:
    """Length in mm (belt-plane equivalent, M = mm_per_px) of an image shift in pixels."""
    return float(np.linalg.norm(np.asarray(cal.mm_per_px, dtype=float) @ np.asarray(shift_px, dtype=float)))


def camera_centre_shift(cal: CameraPickCalibration) -> np.ndarray:
    """s = M (c0 - ref): verify pose minus the old reference-pixel verify pose (constant per calibration).

    With the robot at C + d + s the disc sits at the camera centre; the pick is still N + d, i.e. the fixed
    move from "camera centre over the disc" to "gripper concentric" is T = (N - C) - s.
    """
    return cal.mm_per_px @ (camera_centre(cal) - np.asarray(cal.reference_pixel, dtype=float))


def solve(cal: CameraPickCalibration, pixel, robot_xy=None) -> PickSolution:
    """Offset and poses for a disc seen at ``pixel`` with the robot at ``robot_xy`` (None = capture).

    The verify target is the camera centre (spec 2026-12-09 camera-centre target): after the move to
    ``verify_tcp`` the disc should appear at c0, and ``from_camera_mm`` is what is still left.
    """
    R = cal.capture_tcp[:2] if robot_xy is None else np.asarray(robot_xy, dtype=float)
    p = np.asarray(pixel, dtype=float)
    residual = cal.mm_per_px @ (cal.reference_pixel - p)
    d = (R - cal.capture_tcp[:2]) + residual
    return PickSolution(
        offset_mm=d,
        residual_mm=residual,
        verify_tcp=np.array([*(cal.capture_tcp[:2] + d + camera_centre_shift(cal)), cal.capture_tcp[2]]),
        approach_tcp=np.array([*(cal.pick_tcp[:2] + d), cal.approach_z]),
        pick_tcp=np.array([*(cal.pick_tcp[:2] + d), cal.pick_tcp[2]]),
        from_camera_mm=cal.mm_per_px @ (camera_centre(cal) - p),
    )
