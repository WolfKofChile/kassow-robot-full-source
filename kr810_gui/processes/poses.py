"""A taught pose: seven joints (deg) and the controller TCP (mm, RPY deg)."""

import math

from .files import DataFileError


def finite_list(values, size):
    """``size`` finite floats, or None."""
    if not isinstance(values, (list, tuple)) or len(values) != size:
        return None
    out = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            return None
        out.append(float(value))
    return out


def clean_pose(data, name):
    """``{"joints": [7], "tcp": {"pos": [3], "rot": [3]}}`` or DataFileError."""
    data = data if isinstance(data, dict) else {}
    tcp = data.get("tcp") if isinstance(data.get("tcp"), dict) else {}
    joints = finite_list(data.get("joints"), 7)
    pos, rot = finite_list(tcp.get("pos"), 3), finite_list(tcp.get("rot"), 3)
    if joints is None or pos is None or rot is None:
        raise DataFileError(f"vị trí {name} thiếu góc khớp hoặc TCP hợp lệ")
    return {"joints": joints, "tcp": {"pos": pos, "rot": rot}}
