"""Operator speeds for "Tới vị trí gắp (camera)" (spec docs/superpowers/specs/2026-12-09-camera-pick-speeds-design.md).

Standard library only. Values outside the ranges are refused, never clamped; a bad
saved value falls back to its default with a warning.
"""

import json
import math
import os
import tempfile
from pathlib import Path

from ..settings.camera_pick import SPEED_LIMITS

KEYS = tuple(SPEED_LIMITS)
LABELS = {"joint_deg_s": "MoveJoint về tư thế chụp", "linear_mm_s": "dịch ngang / tiếp cận",
          "descent_mm_s": "hạ xuống điểm gắp"}
UNITS = {"joint_deg_s": "°/s", "linear_mm_s": "mm/s", "descent_mm_s": "mm/s"}


def defaults():
    return {k: float(v[2]) for k, v in SPEED_LIMITS.items()}


def _check(key, value):
    lo, hi, _ = SPEED_LIMITS[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None, f"tốc độ {LABELS[key]} không phải là số: {value!r}"
    v = float(value)
    if not math.isfinite(v) or not lo <= v <= hi:
        return None, f"tốc độ {LABELS[key]} {v:g} {UNITS[key]} ngoài phạm vi {lo:g}–{hi:g}"
    return round(v, 1), ""


def validate_speeds(d):
    """(dict with exactly KEYS, "") or (None, reason)."""
    if not isinstance(d, dict):
        return None, "tốc độ phải là một bảng giá trị"
    out = {}
    for key in KEYS:
        if key not in d:
            return None, f"thiếu tốc độ {LABELS[key]}"
        out[key], reason = _check(key, d[key])
        if out[key] is None:
            return None, reason
    extra = set(d) - set(KEYS)
    if extra:
        return None, f"khoá tốc độ không biết: {sorted(extra)}"
    return out, ""


def load_speeds(path):
    """(speeds, warnings): missing file = defaults; each bad key falls back to its default."""
    speeds, warnings = defaults(), []
    path = Path(path)
    if not path.exists():
        return speeds, warnings
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        return speeds, [f"không đọc được {path}: {exc}; dùng tốc độ mặc định"]
    if not isinstance(data, dict):
        return speeds, [f"{path} không phải bảng giá trị; dùng tốc độ mặc định"]
    for key in KEYS:
        if key not in data:
            warnings.append(f"{path}: thiếu {key}; dùng mặc định {speeds[key]:g}")
            continue
        value, reason = _check(key, data[key])
        if value is None:
            warnings.append(f"{path}: {reason}; dùng mặc định {speeds[key]:g}")
        else:
            speeds[key] = value
    return speeds, warnings


def save_speeds(path, speeds):
    """Atomic write (temp file + rename) of already validated speeds."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump({k: speeds[k] for k in KEYS}, f, indent=2)
            f.write("\n")
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
