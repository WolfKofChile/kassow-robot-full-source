"""Frame sources: synthetic scene, video file, image folder, USB camera.

All sources share the same small protocol (``open`` / ``read`` / ``close``)
and return :class:`~kr810_gui.vision.types.Frame` objects. ``read()`` returns
``None`` when a non-looping source has ended. Sources never sleep; pacing is
the pipeline's job.

A USB camera is only constructed when the configuration explicitly allows it
(``KR810_VISION_ALLOW_USB=1``) and is only opened by ``open()``.
"""

import time
from pathlib import Path

import cv2
import numpy as np

from .types import BoundingBox, Detection, Frame

IMAGE_SUFFIXES = (".png", ".jpg", ".jpeg", ".bmp")
SYNTHETIC_LABEL = "vật thể (giả lập)"


class _BaseSource:
    source_id = "source"

    def __init__(self, fps, clock=time.monotonic, wall_clock=time.time):
        self.nominal_fps = float(fps)
        self._clock = clock
        self._wall_clock = wall_clock
        self._seq = 0
        self.is_open = False

    def _require_open(self):
        if not self.is_open:
            raise RuntimeError(f"{type(self).__name__} is not open")

    def _frame(self, image, source_id=None, ground_truth=()):
        self._seq += 1
        return Frame(
            image=np.ascontiguousarray(image, dtype=np.uint8),
            seq=self._seq,
            captured_at=self._clock(),
            wall_time=self._wall_clock(),
            source_id=source_id or self.source_id,
            ground_truth=tuple(ground_truth),
        )

    def close(self):
        self.is_open = False


class SyntheticSource(_BaseSource):
    """A drawn cell (table, stations A/B) with one object moving between them.

    The object's true box is attached as ``ground_truth`` so the offline GUI
    can show boxes without a model. It is simulation data, not a detection.
    """

    source_id = "synthetic"

    def __init__(self, width=640, height=360, fps=15.0, period_frames=90, **clocks):
        super().__init__(fps, **clocks)
        self.width, self.height = int(width), int(height)
        self.period_frames = max(2, int(period_frames))

    def open(self):
        self.is_open = True

    def _object_box(self, step):
        phase = (step % self.period_frames) / self.period_frames
        travel = 1.0 - abs(2.0 * phase - 1.0)  # 0 → 1 → 0 (A → B → A)
        w, h = 0.12, 0.2
        x = 0.16 + travel * (0.84 - 0.16 - w)
        return BoundingBox(x, 0.45, w, h)

    def read(self):
        self._require_open()
        width, height = self.width, self.height
        image = np.full((height, width, 3), (38, 34, 29), dtype=np.uint8)  # BGR, dark table
        for x0 in (0.08, 0.72):  # stations A (left) and B (right)
            cv2.rectangle(image, (int(x0 * width), int(0.35 * height)),
                          (int((x0 + 0.2) * width), int(0.75 * height)), (90, 84, 74), 2)
        cv2.putText(image, "A", (int(0.09 * width), int(0.33 * height)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (150, 140, 128), 1, cv2.LINE_AA)
        cv2.putText(image, "B", (int(0.73 * width), int(0.33 * height)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (150, 140, 128), 1, cv2.LINE_AA)
        box = self._object_box(self._seq)
        x0, y0, x1, y1 = box.to_pixels(width, height)
        cv2.rectangle(image, (x0, y0), (x1, y1), (60, 150, 230), -1)
        truth = Detection(SYNTHETIC_LABEL, 1.0, box, class_id=None, source="synthetic")
        return self._frame(image, ground_truth=(truth,))


class VideoFileSource(_BaseSource):
    def __init__(self, path, loop=True, fps=None, **clocks):
        super().__init__(fps or 0.0, **clocks)
        self.path = Path(path)
        self.loop = bool(loop)
        self.source_id = f"file:{self.path.name}"
        self._capture = None

    def open(self):
        if not self.path.is_file():
            raise FileNotFoundError(f"video not found: {self.path}")
        capture = cv2.VideoCapture(str(self.path))
        if not capture.isOpened():
            capture.release()
            raise OSError(f"cannot decode video: {self.path}")
        if not self.nominal_fps:
            reported = capture.get(cv2.CAP_PROP_FPS)
            self.nominal_fps = float(reported) if reported and reported > 0 else 15.0
        self._capture = capture
        self.is_open = True

    def read(self):
        self._require_open()
        ok, image = self._capture.read()
        if not ok and self.loop:
            self._capture.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, image = self._capture.read()
        if not ok:
            return None
        return self._frame(image)

    def close(self):
        if self._capture is not None:
            self._capture.release()
            self._capture = None
        super().close()


class ImageFolderSource(_BaseSource):
    def __init__(self, path, loop=True, fps=5.0, **clocks):
        super().__init__(fps, **clocks)
        self.path = Path(path)
        self.loop = bool(loop)
        self.source_id = f"folder:{self.path.name}"
        self._files = []
        self._index = 0

    def open(self):
        files = sorted(p for p in self.path.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES) \
            if self.path.is_dir() else []
        if not files:
            raise FileNotFoundError(f"no images ({', '.join(IMAGE_SUFFIXES)}) in {self.path}")
        self._files, self._index = files, 0
        self.is_open = True

    def read(self):
        self._require_open()
        if self._index >= len(self._files):
            if not self.loop:
                return None
            self._index = 0
        path = self._files[self._index]
        self._index += 1
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            raise OSError(f"cannot read image: {path}")
        return self._frame(image, source_id=f"folder:{path.name}")


class UsbCameraSource(_BaseSource):
    """A real camera (``/dev/video<index>``). Only built when explicitly allowed."""

    def __init__(self, index, fps=15.0, **clocks):
        super().__init__(fps, **clocks)
        self.index = int(index)
        self.source_id = f"usb:{self.index}"
        self._capture = None

    def open(self):
        capture = cv2.VideoCapture(self.index)
        if not capture.isOpened():
            capture.release()
            raise OSError(f"cannot open camera {self.source_id}")
        capture.set(cv2.CAP_PROP_FPS, self.nominal_fps)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # do not let the driver queue stale frames
        self._capture = capture
        self.is_open = True

    def read(self):
        self._require_open()
        ok, image = self._capture.read()
        if not ok:
            raise OSError(f"camera {self.source_id} returned no frame")
        return self._frame(image)

    def close(self):
        if self._capture is not None:
            self._capture.release()
            self._capture = None
        super().close()


def make_source(config):
    """Build (but do not open) the source named by ``config.source``."""
    if not config.source:
        raise ValueError("vision source is not configured (KR810_VISION_SOURCE is empty)")
    scheme, _, value = config.source.partition(":")
    if scheme == "synthetic":
        return SyntheticSource(fps=config.capture_fps)
    if scheme == "file":
        return VideoFileSource(value, loop=config.loop)
    if scheme == "folder":
        return ImageFolderSource(value, loop=config.loop, fps=config.capture_fps)
    if scheme == "usb":
        if not config.allow_usb:
            raise PermissionError("USB camera refused: set KR810_VISION_ALLOW_USB=1 to allow it")
        return UsbCameraSource(int(value), fps=config.capture_fps)
    raise ValueError(f"unknown vision source: {config.source!r}")
