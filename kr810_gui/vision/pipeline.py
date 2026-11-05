"""Latest-frame vision pipeline running off the GUI thread.

Two daemon threads:

* **capture** reads the source at its nominal fps and puts each frame into a
  one-slot :class:`LatestSlot`. A frame that was not consumed yet is
  overwritten (counted as dropped), so latency can never accumulate.
* **inference** takes the newest frame, runs the detector, measures timings
  and publishes a :class:`VisionSnapshot` through ``on_snapshot``. Running
  frames are rate-limited to ``ui_fps``; terminal states (ended, error,
  stopped) are always published.

``on_snapshot`` is called on the inference thread. A GUI must hand the
snapshot to its own thread (see ``ui/vision_bridge.py``). The pipeline only
observes: it has no access to the robot or the application.
"""

import threading
import time
from collections import deque

from .types import VisionSnapshot

_END = object()


class _Failure:
    def __init__(self, message):
        self.message = message


class LatestSlot:
    """Thread-safe single-item buffer that keeps only the newest item."""

    def __init__(self):
        self._cond = threading.Condition()
        self._item = None
        self._has_item = False
        self._closed = False
        self.dropped = 0

    def put(self, item):
        with self._cond:
            overwrote = self._has_item
            if overwrote:
                self.dropped += 1
            self._item, self._has_item = item, True
            self._cond.notify()
            return overwrote

    def take(self, timeout):
        with self._cond:
            if not self._has_item and not self._closed:
                self._cond.wait(timeout)
            if not self._has_item:
                return None
            item, self._item, self._has_item = self._item, None, False
            return item

    def close(self):
        with self._cond:
            self._closed = True
            self._cond.notify_all()


class VisionPipeline:
    FPS_WINDOW = 30

    def __init__(self, source, detector, on_snapshot, ui_fps=10.0, clock=time.monotonic):
        self.source = source
        self.detector = detector
        self._on_snapshot = on_snapshot
        self._ui_period = 1.0 / float(ui_fps) if ui_fps and ui_fps > 0 else 0.0
        self._clock = clock
        self._slot = LatestSlot()
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._threads = []
        self._state = "idle"
        self._terminal_published = False
        self._stopped_published = False
        self._last_publish = None
        self._processed_at = deque(maxlen=self.FPS_WINDOW)
        self._counts = {"captured": 0, "processed": 0, "published": 0, "callback_errors": 0}

    # ------------------------------------------------------------------
    @property
    def state(self):
        with self._lock:
            return self._state

    def stats(self):
        with self._lock:
            stats = dict(self._counts)
        stats["dropped"] = self._slot.dropped
        stats["alive"] = any(thread.is_alive() for thread in self._threads)
        return stats

    def start(self):
        with self._lock:
            if self._threads:
                raise RuntimeError("pipeline already started")
            self._state = "running"
        self._threads = [
            threading.Thread(target=self._capture_loop, name="vision-capture", daemon=True),
            threading.Thread(target=self._inference_loop, name="vision-inference", daemon=True),
        ]
        for thread in self._threads:
            thread.start()

    def stop(self, timeout=2.0):
        """Stop both threads (bounded wait), release resources, publish 'stopped' once."""
        self._stop.set()
        self._slot.close()
        deadline = time.monotonic() + max(0.0, float(timeout))
        for thread in self._threads:
            thread.join(max(0.0, deadline - time.monotonic()))
        with self._lock:
            if self._stopped_published:
                return
            self._stopped_published = True
            self._state = "stopped"
        for closer in (self.source.close, self.detector.close):
            try:
                closer()
            except Exception:
                pass
        self._publish(self._snapshot("stopped", message="Đã dừng"), force=True)

    # ------------------------------------------------------------------
    def _snapshot(self, state, frame=None, detections=(), inference_ms=0.0, message=""):
        now = self._clock()
        with self._lock:
            times = list(self._processed_at)
        fps = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else 0.0
        return VisionSnapshot(
            state=state,
            detector=getattr(self.detector, "name", "?"),
            source_id=getattr(self.source, "source_id", "?"),
            frame=frame,
            detections=tuple(detections),
            fps=fps,
            inference_ms=inference_ms,
            latency_ms=(now - frame.captured_at) * 1000.0 if frame is not None else 0.0,
            dropped_frames=self._slot.dropped,
            message=message,
            published_at=now,
        )

    def _publish(self, snapshot, force=False):
        now = snapshot.published_at
        if not force and self._last_publish is not None and now - self._last_publish < self._ui_period:
            return
        self._last_publish = now
        with self._lock:
            self._counts["published"] += 1
        try:
            self._on_snapshot(snapshot)
        except Exception:
            with self._lock:
                self._counts["callback_errors"] += 1

    def _finish(self, state, message):
        with self._lock:
            if self._terminal_published or self._stopped_published:
                return
            self._terminal_published = True
            self._state = state
        self._publish(self._snapshot(state, message=message), force=True)

    def _capture_loop(self):
        try:
            self.source.open()
        except Exception as exc:
            self._slot.put(_Failure(f"Không mở được nguồn ảnh: {exc}"))
            return
        period = 1.0 / self.source.nominal_fps if getattr(self.source, "nominal_fps", 0) else 0.0
        next_due = time.monotonic()
        while not self._stop.is_set():
            try:
                frame = self.source.read()
            except Exception as exc:
                self._slot.put(_Failure(f"Nguồn ảnh lỗi: {exc}"))
                return
            if self._stop.is_set():
                return
            if frame is None:
                self._slot.put(_END)
                return
            with self._lock:
                self._counts["captured"] += 1
            self._slot.put(frame)
            if period:
                next_due += period
                delay = next_due - time.monotonic()
                if delay > 0:
                    self._stop.wait(delay)
                else:
                    next_due = time.monotonic()  # fell behind: do not try to catch up

    def _inference_loop(self):
        try:
            self.detector.load()
        except Exception as exc:
            self._finish("error", f"Không nạp được detector: {exc}")
            return
        while not self._stop.is_set():
            item = self._slot.take(0.1)
            if item is None:
                continue
            if item is _END:
                self._finish("ended", "Hết nguồn ảnh")
                return
            if isinstance(item, _Failure):
                self._finish("error", item.message)
                return
            started = self._clock()
            try:
                detections = self.detector.detect(item)
            except Exception as exc:
                self._finish("error", f"Detector lỗi: {exc}")
                return
            inference_ms = (self._clock() - started) * 1000.0
            with self._lock:
                self._counts["processed"] += 1
                self._processed_at.append(self._clock())
            if self._stop.is_set():
                return
            self._publish(self._snapshot("running", item, detections, inference_ms))
