"""Vision (camera + detector) settings — observe-only subsystem.

Read from the environment / ``.env.local`` like the other settings modules.
Vision is disabled unless ``KR810_VISION_SOURCE`` is set. A USB camera needs
the explicit ``KR810_VISION_ALLOW_USB=1``. Invalid values raise ``ValueError``
at startup instead of silently falling back.

YOLO runtimes (Ultralytics, ONNX Runtime) are never imported in the ROS/app
environment; they run in a separate virtualenv (see docs/VISION.md).
"""

import math
import os
from dataclasses import dataclass
from typing import Mapping, Tuple

SOURCE_SCHEMES = ("synthetic", "file", "folder", "usb")
DETECTORS = ("null", "simulated", "ultralytics", "onnx")
MAX_CAPTURE_FPS = 60.0


@dataclass(frozen=True)
class VisionConfig:
    source: str = ""
    allow_usb: bool = False
    capture_fps: float = 15.0
    ui_fps: float = 10.0
    detector: str = "null"
    model_path: str = ""
    classes: Tuple[str, ...] = ()
    confidence: float = 0.25
    loop: bool = True
    worker_python: str = ""

    @property
    def enabled(self):
        return bool(self.source)


def _bool(env, key, default):
    raw = env.get(key)
    if raw is None or raw == "":
        return default
    value = str(raw).strip().lower()
    if value in ("1", "true", "yes", "on"):
        return True
    if value in ("0", "false", "no", "off"):
        return False
    raise ValueError(f"{key} must be 0/1, got {raw!r}")


def _float(env, key, default, low, high, low_inclusive=False):
    raw = env.get(key)
    if raw is None or raw == "":
        return default
    try:
        value = float(raw)
    except ValueError:
        raise ValueError(f"{key} must be a number, got {raw!r}") from None
    if not math.isfinite(value):
        raise ValueError(f"{key} must be a finite number, got {raw!r}")
    too_low = value < low if low_inclusive else value <= low
    if too_low or value > high:
        bound = "[" if low_inclusive else "("
        raise ValueError(f"{key} must be in {bound}{low}, {high}], got {value}")
    return value


def _source(raw):
    source = str(raw or "").strip()
    if not source:
        return ""
    scheme, _, rest = source.partition(":")
    if scheme not in SOURCE_SCHEMES:
        raise ValueError(f"KR810_VISION_SOURCE scheme must be one of {SOURCE_SCHEMES}, got {source!r}")
    if scheme == "synthetic":
        return "synthetic"
    if not rest:
        raise ValueError(f"KR810_VISION_SOURCE {scheme!r} needs a value, e.g. {scheme}:...")
    if scheme == "usb" and not rest.isdigit():
        raise ValueError(f"KR810_VISION_SOURCE usb index must be an integer, got {rest!r}")
    return f"{scheme}:{rest}"


def _classes(raw):
    if raw is None or not str(raw).strip():
        return ()
    names = [part.strip() for part in str(raw).split(",")]
    if any(not name for name in names):
        raise ValueError(f"KR810_VISION_CLASSES has an empty class name: {raw!r}")
    return tuple(names)


def load_vision_config(env: Mapping[str, str]) -> VisionConfig:
    detector = str(env.get("KR810_VISION_DETECTOR") or "null").strip().lower()
    if detector not in DETECTORS:
        raise ValueError(f"KR810_VISION_DETECTOR must be one of {DETECTORS}, got {detector!r}")
    return VisionConfig(
        source=_source(env.get("KR810_VISION_SOURCE")),
        allow_usb=_bool(env, "KR810_VISION_ALLOW_USB", False),
        capture_fps=_float(env, "KR810_VISION_CAPTURE_FPS", 15.0, 0.0, MAX_CAPTURE_FPS),
        ui_fps=_float(env, "KR810_VISION_UI_FPS", 10.0, 0.0, MAX_CAPTURE_FPS),
        detector=detector,
        model_path=str(env.get("KR810_VISION_MODEL") or ""),
        classes=_classes(env.get("KR810_VISION_CLASSES")),
        confidence=_float(env, "KR810_VISION_CONFIDENCE", 0.25, 0.0, 1.0, low_inclusive=True),
        loop=_bool(env, "KR810_VISION_LOOP", True),
        worker_python=str(env.get("KR810_VISION_PYTHON") or ""),
    )


VISION = load_vision_config(os.environ)
