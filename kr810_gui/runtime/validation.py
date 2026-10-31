"""Pure taught-point geometry validation without persistence dependencies."""

import math


def _validate_number_list(value, length, field):
    if not isinstance(value, list) or len(value) != length:
        raise ValueError(f"{field} must be a {length}-number list")
    for item in value:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise ValueError(f"{field} must contain only finite numbers")
        if not math.isfinite(item):
            raise ValueError(f"{field} must contain only finite numbers")


def _wrapped_diff_deg(first, second):
    return abs((float(first) - float(second) + 180.0) % 360.0 - 180.0)


def validate_vertical_pair(station_name, station_tcp, approach_name, approach_tcp):
    """Validate the existing station/approach geometry without hardware access."""
    try:
        station_pos = station_tcp["pos"]
        approach_pos = approach_tcp["pos"]
        station_rot = station_tcp["rot"]
        approach_rot = approach_tcp["rot"]
        _validate_number_list(station_pos, 3, f"{station_name}.pos")
        _validate_number_list(approach_pos, 3, f"{approach_name}.pos")
        _validate_number_list(station_rot, 3, f"{station_name}.rot")
        _validate_number_list(approach_rot, 3, f"{approach_name}.rot")
    except (KeyError, TypeError, ValueError) as exc:
        return False, f"invalid {station_name}/{approach_name} TCP pair: {exc}"

    xy_delta = max(
        abs(float(approach_pos[0]) - float(station_pos[0])),
        abs(float(approach_pos[1]) - float(station_pos[1])),
    )
    dz = float(approach_pos[2]) - float(station_pos[2])
    rot_delta = max(
        _wrapped_diff_deg(approach_rot[index], station_rot[index]) for index in range(3)
    )
    if dz < 10.0:
        return False, (
            f"{approach_name} must be at least 10 mm above {station_name}; "
            f"current ΔZ={dz:.1f} mm"
        )
    if xy_delta > 8.0:
        return False, (
            f"{approach_name} is not vertically above {station_name}; "
            f"max XY offset={xy_delta:.1f} mm (limit 8 mm)"
        )
    if rot_delta > 5.0:
        return False, (
            f"{approach_name} tool orientation differs too much from {station_name}; "
            f"max RPY difference={rot_delta:.1f}° (limit 5°)"
        )
    return True, (
        f"ΔZ={dz:.1f} mm, XY offset={xy_delta:.1f} mm, "
        f"RPY diff={rot_delta:.1f}°"
    )
