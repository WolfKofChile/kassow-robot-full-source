"""Immutable data types shared by sources, detectors, pipeline and GUI."""

from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np

SNAPSHOT_STATES = ("idle", "running", "ended", "error", "stopped")
_EPS = 1e-9


@dataclass(frozen=True)
class BoundingBox:
    """Axis-aligned box normalized to the frame: x, y top-left; w, h size (0..1)."""

    x: float
    y: float
    w: float
    h: float

    def __post_init__(self):
        if self.w <= 0.0 or self.h <= 0.0:
            raise ValueError("box width and height must be > 0")
        if self.x < -_EPS or self.y < -_EPS or self.x + self.w > 1.0 + _EPS or self.y + self.h > 1.0 + _EPS:
            raise ValueError(f"box must lie inside the frame (0..1): {self}")

    @classmethod
    def from_pixels(cls, x0, y0, x1, y1, width, height):
        """Build from pixel corners, clamped to the frame."""
        x0, x1 = sorted((max(0.0, min(float(width), x0)), max(0.0, min(float(width), x1))))
        y0, y1 = sorted((max(0.0, min(float(height), y0)), max(0.0, min(float(height), y1))))
        return cls(x0 / width, y0 / height, (x1 - x0) / width, (y1 - y0) / height)

    def to_pixels(self, width, height):
        return (
            int(round(self.x * width)), int(round(self.y * height)),
            int(round((self.x + self.w) * width)), int(round((self.y + self.h) * height)),
        )

    def center(self):
        return (self.x + self.w / 2.0, self.y + self.h / 2.0)


@dataclass(frozen=True)
class Detection:
    label: str
    confidence: float
    box: BoundingBox
    class_id: Optional[int] = None
    source: str = ""  # detector name, e.g. "simulated", "ultralytics"

    def __post_init__(self):
        if not 0.0 <= float(self.confidence) <= 1.0:
            raise ValueError("confidence must be within 0..1")


@dataclass(frozen=True)
class Frame:
    """One captured image (BGR uint8, OpenCV convention) with timestamps."""

    image: np.ndarray = field(repr=False)
    seq: int
    captured_at: float  # time.monotonic() at capture
    wall_time: float  # time.time() at capture, for telemetry correlation
    source_id: str
    ground_truth: Tuple[Detection, ...] = ()  # synthetic sources only

    def __post_init__(self):
        image = self.image
        if not isinstance(image, np.ndarray) or image.ndim != 3 or image.shape[2] != 3:
            raise ValueError("frame image must be an HxWx3 array")
        if image.dtype != np.uint8:
            raise ValueError("frame image must be uint8")

    @property
    def width(self):
        return int(self.image.shape[1])

    @property
    def height(self):
        return int(self.image.shape[0])


@dataclass(frozen=True)
class VisionSnapshot:
    """What the GUI receives: latest frame, its detections and pipeline health."""

    state: str
    detector: str
    source_id: str
    frame: Optional[Frame] = None
    detections: Tuple[Detection, ...] = ()
    fps: float = 0.0
    inference_ms: float = 0.0
    latency_ms: float = 0.0
    dropped_frames: int = 0
    message: str = ""
    published_at: float = 0.0

    def __post_init__(self):
        if self.state not in SNAPSHOT_STATES:
            raise ValueError(f"state must be one of {SNAPSHOT_STATES}")


@dataclass(frozen=True)
class ClassCatalog:
    """Configured class names; ids outside the list get a neutral label."""

    names: Tuple[str, ...] = ()

    def label(self, class_id):
        index = int(class_id)
        return self.names[index] if 0 <= index < len(self.names) else f"class_{index}"

    def id_of(self, name):
        return self.names.index(name) if name in self.names else None
