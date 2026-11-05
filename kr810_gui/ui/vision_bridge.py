"""Bridge from the vision pipeline (worker threads) to the Qt GUI thread.

``VisionController`` builds the source and detector from :class:`VisionConfig`,
runs a :class:`VisionPipeline` and forwards every snapshot through a Qt
signal, so widgets are only touched on the GUI thread. Configuration problems
(USB not allowed, V2 detector requested, missing file) are reported on the
chip and in the log. They never raise into the operator window.

Display only: no vision value reaches the robot or the application.
"""

import numpy as np
from PySide6.QtCore import QObject, Qt, Signal, Slot
from PySide6.QtGui import QImage

from ..vision.detectors import DetectorUnavailable, make_detector
from ..vision.pipeline import VisionPipeline
from ..vision.sources import make_source

STATE_CHIP = {"running": "ok", "ended": "idle", "error": "bad", "stopped": "idle", "idle": "idle"}
STATE_TEXT = {"ended": "Hết nguồn", "error": "Lỗi", "stopped": "Dừng", "idle": "—"}


def bgr_to_qimage(image):
    """Copy an HxWx3 BGR uint8 array into an independent RGB QImage."""
    rgb = np.ascontiguousarray(image[:, :, ::-1])
    height, width, _ = rgb.shape
    return QImage(rgb.data, width, height, 3 * width, QImage.Format_RGB888).copy()


def _is_simulated(snapshot):
    return snapshot.detector == "simulated" or snapshot.source_id == "synthetic"


def chip_value(snapshot, compact=False):
    """``(value, state, tooltip)`` for the header Camera chip.

    ``compact`` drops the "giả lập" word on narrow windows; the warn state,
    the tooltip and the camera overlay still mark simulated data.
    """
    simulated = _is_simulated(snapshot)
    if snapshot.state == "running":
        value = f"{snapshot.fps:.0f} fps" + (" · giả lập" if simulated and not compact else "")
        state = "warn" if simulated else "ok"
    else:
        value, state = STATE_TEXT.get(snapshot.state, snapshot.state), STATE_CHIP.get(snapshot.state, "idle")
    tooltip = (
        ("Dữ liệu giả lập — không phải kết quả nhận dạng thật.\n" if simulated else "")
        + f"Nguồn: {snapshot.source_id} · detector: {snapshot.detector}\n"
        f"Suy luận {snapshot.inference_ms:.1f} ms · độ trễ {snapshot.latency_ms:.0f} ms · "
        f"bỏ {snapshot.dropped_frames} khung\n"
        "Chỉ quan sát — không điều khiển robot."
        + (f"\n{snapshot.message}" if snapshot.message else "")
    )
    return value, state, tooltip


def overlay_state(snapshot):
    """Overlay colour follows the chip, so simulated data never looks healthy-green."""
    return chip_value(snapshot)[1]


def overlay_text(snapshot):
    if snapshot.state != "running":
        return f"{snapshot.source_id} · {STATE_TEXT.get(snapshot.state, snapshot.state)}"
    tag = " · GIẢ LẬP" if _is_simulated(snapshot) else ""
    return (f"{snapshot.source_id} · {snapshot.detector}{tag} · {snapshot.fps:.0f} fps · "
            f"{snapshot.latency_ms:.0f} ms")


class VisionBridge(QObject):
    """Thread-safe hand-off: ``submit((token, snapshot))`` may be called from any thread."""

    snapshot_ready = Signal(object)

    def submit(self, item):
        self.snapshot_ready.emit(item)


class VisionController(QObject):
    def __init__(self, camera_view, set_chip=None, log=None, parent=None):
        super().__init__(parent)
        self.camera_view = camera_view
        # set_chip receives a VisionSnapshot or a ready (value, state, tooltip) tuple
        self._set_chip = set_chip or (lambda _item: None)
        self._log = log or (lambda _text: None)
        self.bridge = VisionBridge(self)
        # Always queued: snapshots keep their order even when "stopped" is
        # published on the GUI thread while worker snapshots are in flight.
        self.bridge.snapshot_ready.connect(self._apply, Qt.QueuedConnection)
        self.pipeline = None
        self.current_token = 0
        self.last_snapshot = None

    @property
    def running(self):
        return self.pipeline is not None and self.pipeline.state == "running"

    def start(self, config):
        """Start the pipeline for ``config``; returns True when it is running."""
        if not config.enabled:
            return False
        self.stop()
        try:
            source = make_source(config)
            detector = make_detector(config)
        except (DetectorUnavailable, PermissionError, ValueError) as exc:
            self._set_chip(("Lỗi", "bad", str(exc)))
            self._log(f"Vision: không khởi động — {exc}")
            return False
        self.current_token += 1
        token = self.current_token
        self.pipeline = VisionPipeline(
            source, detector, lambda snapshot: self.bridge.submit((token, snapshot)), ui_fps=config.ui_fps
        )
        self.pipeline.start()
        self._set_chip(("Đang mở…", "busy", f"Nguồn: {source.source_id} · detector: {detector.name}"))
        self._log(f"Vision (chỉ quan sát): {source.source_id} · detector {detector.name}")
        return True

    def stop(self):
        if self.pipeline is not None:
            self.pipeline.stop()

    @Slot(object)
    def _apply(self, item):
        token, snapshot = item
        if token != self.current_token:
            return  # from a previous pipeline: never overwrite the current state
        self.last_snapshot = snapshot
        if snapshot.frame is not None:
            self.camera_view.set_frame(bgr_to_qimage(snapshot.frame.image))
            self.camera_view.set_detections(snapshot.detections)
        self.camera_view.set_source_status(overlay_text(snapshot), overlay_state(snapshot))
        self._set_chip(snapshot)
        if snapshot.state in ("error", "ended") and snapshot.message:
            self._log(f"Vision: {snapshot.message}")
