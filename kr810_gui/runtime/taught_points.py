"""Repository and pure validation for Phase-1 taught-point runtime data."""

import json
import math
from pathlib import Path

from ..settings.runtime import PHASE1_POINTS_PATH
from .validation import validate_vertical_pair  # compatibility re-export


JOINT_KEYS = (
    "point_a",
    "point_a_prime",
    "point_b",
    "point_b_prime",
)
TCP_KEYS = (
    "point_a_tcp",
    "point_a_prime_tcp",
    "point_b_tcp",
    "point_b_prime_tcp",
)
READY_KEYS = (
    "point_a_ready",
    "point_a_prime_ready",
    "point_b_ready",
    "point_b_prime_ready",
)
SPEED_KEYS = ("speed_deg_s", "cartesian_speed_mm_s")


class TaughtPointsError(Exception):
    """Base error for taught-point repository operations."""


class TaughtPointsNotFoundError(TaughtPointsError):
    """The configured taught-point file does not exist."""


class TaughtPointsFormatError(TaughtPointsError):
    """The taught-point file is unreadable or is not a JSON object."""


class TaughtPointsValidationError(TaughtPointsError):
    """The taught-point JSON object has an invalid supported field."""


def resolve_taught_points_path(path=None):
    return PHASE1_POINTS_PATH if path is None else Path(path).expanduser()


def _is_number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except (OverflowError, TypeError):
        return False


def _validate_number_list(value, length, field):
    if not isinstance(value, list) or len(value) != length:
        raise TaughtPointsValidationError(f"{field} must be a {length}-number list")
    if not all(_is_number(item) for item in value):
        raise TaughtPointsValidationError(f"{field} must contain only finite numbers")


class TaughtPointRepository:
    """Explicit persistence boundary for the existing Phase-1 JSON format."""

    def __init__(self, path=None):
        self.path = resolve_taught_points_path(path)

    def validate(self, data, *, require_complete=False):
        if not isinstance(data, dict):
            raise TaughtPointsValidationError("taught-point data must be a JSON object")

        for key in JOINT_KEYS:
            if key in data:
                _validate_number_list(data[key], 7, key)

        for key in TCP_KEYS:
            if key not in data:
                continue
            tcp = data[key]
            if not isinstance(tcp, dict):
                raise TaughtPointsValidationError(f"{key} must be an object with pos and rot")
            if "pos" not in tcp or "rot" not in tcp:
                raise TaughtPointsValidationError(f"{key} must contain pos and rot")
            _validate_number_list(tcp["pos"], 3, f"{key}.pos")
            _validate_number_list(tcp["rot"], 3, f"{key}.rot")

        for key in READY_KEYS:
            if key in data and not isinstance(data[key], bool):
                raise TaughtPointsValidationError(f"{key} must be a boolean")

        for key in SPEED_KEYS:
            if key in data and not _is_number(data[key]):
                raise TaughtPointsValidationError(f"{key} must be a finite number")

        if require_complete:
            missing = [key for key in (*JOINT_KEYS, *TCP_KEYS) if key not in data]
            if missing:
                raise TaughtPointsValidationError(
                    "missing required taught-point fields: " + ", ".join(missing)
                )
        return data

    def load(self, *, require_complete=False):
        if not self.path.is_file():
            raise TaughtPointsNotFoundError(f"taught-point file not found: {self.path}")
        try:
            text = self.path.read_text(encoding="utf-8")
        except OSError as exc:
            raise TaughtPointsFormatError(f"could not read taught-point file: {exc}") from exc
        try:
            data = json.loads(text)
        except json.JSONDecodeError as exc:
            raise TaughtPointsFormatError(
                f"malformed taught-point JSON at line {exc.lineno}, column {exc.colno}"
            ) from exc
        if not isinstance(data, dict):
            raise TaughtPointsFormatError("taught-point JSON root must be an object")
        return self.validate(data, require_complete=require_complete)

    def load_optional(self):
        try:
            return self.load()
        except TaughtPointsNotFoundError:
            return {}

    def save(self, data, *, require_complete=False):
        self.validate(data, require_complete=require_complete)
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_suffix(".tmp")
            temporary.write_text(json.dumps(data, indent=2), encoding="utf-8")
            temporary.replace(self.path)
        except OSError as exc:
            raise TaughtPointsError(f"could not save taught-point file: {exc}") from exc
        return True

    def update(
        self,
        *,
        point_a=None,
        point_b=None,
        speed=None,
        ready_a=None,
        ready_b=None,
        point_a_tcp=None,
        point_b_tcp=None,
        point_a_prime=None,
        point_b_prime=None,
        point_a_prime_tcp=None,
        point_b_prime_tcp=None,
        ready_a_prime=None,
        ready_b_prime=None,
        cartesian_speed_mm_s=None,
    ):
        current = self.load_optional()

        joint_updates = {
            "point_a": point_a,
            "point_b": point_b,
            "point_a_prime": point_a_prime,
            "point_b_prime": point_b_prime,
        }
        for key, value in joint_updates.items():
            if value is not None:
                current[key] = [float(item) for item in value]

        tcp_updates = {
            "point_a_tcp": (point_a_tcp, ready_a),
            "point_b_tcp": (point_b_tcp, ready_b),
            "point_a_prime_tcp": (point_a_prime_tcp, ready_a_prime),
            "point_b_prime_tcp": (point_b_prime_tcp, ready_b_prime),
        }
        for key, (value, ready) in tcp_updates.items():
            if value is not None:
                current[key] = {
                    "pos": [float(item) for item in value["pos"]],
                    "rot": [float(item) for item in value["rot"]],
                }
            elif ready is not None:
                current.pop(key, None)

        if speed is not None:
            current["speed_deg_s"] = float(speed)
        if cartesian_speed_mm_s is not None:
            current["cartesian_speed_mm_s"] = float(cartesian_speed_mm_s)

        ready_updates = {
            "point_a_ready": ready_a,
            "point_b_ready": ready_b,
            "point_a_prime_ready": ready_a_prime,
            "point_b_prime_ready": ready_b_prime,
        }
        for key, value in ready_updates.items():
            if value is not None:
                current[key] = bool(value)

        self.save(current)
        return current
