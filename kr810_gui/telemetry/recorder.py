"""Read-only cycle telemetry recorder (JSONL, one file per cycle).

The recorder observes the application; it never commands hardware and never
influences control flow. All public methods swallow their own errors, and the
file I/O runs on a background writer thread so a slow or full disk cannot
delay a motion loop.

File layout::

    <TELEMETRY_DIR>/<YYYY-MM-DD>/<cycle_id>.jsonl

Each line is one JSON object ``{"v": 1, "kind": ..., "t": <unix s>,
"dt": <s since cycle start>, ...}``. Kinds:

``cycle_start``  metadata: direction, mode, job, speeds, taught points, HOME, backend
``step``         step id + message (PickPlaceTask step_changed)
``motion``       one MoveJoint/MoveLinear result with target, measured feedback,
                 arrival error and duration
``gripper``      grip/release result and duration
``mqtt``         workflow timestamps (armed, trigger_received, done_published)
``sample``       realtime joints + TCP, rate-limited (default 20 Hz)
``cycle_end``    status, failing step, reason, duration
"""

import json
import math
import queue
import threading
import time
from pathlib import Path

SCHEMA_VERSION = 1


def _clean(value):
    """Make a value JSON-safe (finite floats, plain containers)."""
    if isinstance(value, float):
        return round(value, 6) if math.isfinite(value) else None
    if isinstance(value, (list, tuple)):
        return [_clean(item) for item in value]
    if isinstance(value, dict):
        return {str(key): _clean(item) for key, item in value.items()}
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    return str(value)


class NullRecorder:
    """Recorder that records nothing (telemetry disabled)."""

    enabled = False
    directory = None

    def start_cycle(self, **meta):
        return ""

    def event(self, kind, **fields):
        pass

    def sample(self, joints, tcp_pos=None, tcp_rot=None):
        pass

    def end_cycle(self, status, step="", reason=""):
        pass

    @property
    def active_cycle(self):
        return ""

    def close(self):
        pass


class CycleRecorder:
    enabled = True

    def __init__(self, directory, *, sample_hz=20.0, wall_time=time.time, monotonic=time.monotonic):
        self.directory = Path(directory).expanduser()
        self.sample_period = 1.0 / max(0.1, float(sample_hz))
        self._wall_time = wall_time
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._cycle_id = ""
        self._path = None
        self._start_monotonic = 0.0
        self._last_sample = 0.0
        self._sequence = 0
        self.last_error = ""
        self._queue = queue.Queue()
        self._writer = threading.Thread(target=self._write_loop, daemon=True, name="telemetry-writer")
        self._writer.start()

    # ------------------------------------------------------------------
    @property
    def active_cycle(self):
        with self._lock:
            return self._cycle_id

    def _new_cycle_id(self, direction):
        self._sequence += 1
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(self._wall_time()))
        tag = {"A_TO_B": "AB", "B_TO_A": "BA"}.get(str(direction), "XX")
        return f"{stamp}_{tag}_{self._sequence:03d}"

    def _put(self, record):
        path = self._path
        if path is None:
            return
        self._queue.put((path, record))

    def _record(self, kind, fields):
        now = self._wall_time()
        record = {
            "v": SCHEMA_VERSION,
            "kind": kind,
            "cycle": self._cycle_id,
            "t": now,
            "dt": self._monotonic() - self._start_monotonic,
        }
        record.update(fields)
        self._put(_clean(record))

    # ------------------------------------------------------------------
    def start_cycle(self, **meta):
        try:
            with self._lock:
                if self._cycle_id:
                    # A previous cycle never closed (should not happen): close it.
                    self._record("cycle_end", {"status": "unknown", "reason": "superseded"})
                self._cycle_id = self._new_cycle_id(meta.get("direction"))
                day = time.strftime("%Y-%m-%d", time.localtime(self._wall_time()))
                self._path = self.directory / day / f"{self._cycle_id}.jsonl"
                self._start_monotonic = self._monotonic()
                self._last_sample = 0.0
                self._record("cycle_start", dict(meta))
                return self._cycle_id
        except Exception as exc:  # never propagate into the control path
            self.last_error = f"{type(exc).__name__}: {exc}"
            return ""

    def event(self, kind, **fields):
        try:
            with self._lock:
                if self._cycle_id:
                    self._record(kind, fields)
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"

    def sample(self, joints, tcp_pos=None, tcp_rot=None):
        try:
            now = self._monotonic()
            with self._lock:
                if not self._cycle_id or now - self._last_sample < self.sample_period:
                    return
                self._last_sample = now
                fields = {"j": list(joints)}
                if tcp_pos is not None:
                    fields["p"] = list(tcp_pos)
                if tcp_rot is not None:
                    fields["r"] = list(tcp_rot)
                self._record("sample", fields)
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"

    def end_cycle(self, status, step="", reason=""):
        try:
            with self._lock:
                if not self._cycle_id:
                    return
                self._record(
                    "cycle_end",
                    {
                        "status": str(status),
                        "step": str(step),
                        "reason": str(reason),
                        "duration_s": self._monotonic() - self._start_monotonic,
                    },
                )
                self._cycle_id = ""
                self._path = None
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"

    # ------------------------------------------------------------------
    def _write_loop(self):
        handles = {}
        while True:
            item = self._queue.get()
            if item is None:
                break
            path, record = item
            try:
                handle = handles.get(path)
                if handle is None:
                    path.parent.mkdir(parents=True, exist_ok=True)
                    handle = open(path, "a", encoding="utf-8")
                    handles[path] = handle
                handle.write(json.dumps(record, separators=(",", ":")) + "\n")
                if record.get("kind") in {"cycle_end", "cycle_start", "motion"} or self._queue.empty():
                    handle.flush()
                if record.get("kind") == "cycle_end":
                    handle.close()
                    handles.pop(path, None)
            except Exception as exc:
                self.last_error = f"{type(exc).__name__}: {exc}"
            finally:
                self._queue.task_done()
        for handle in handles.values():
            try:
                handle.close()
            except Exception:
                pass

    def flush(self, timeout=5.0):
        """Block until queued records are written (tests, shutdown)."""
        deadline = time.monotonic() + timeout
        while self._queue.unfinished_tasks and time.monotonic() < deadline:
            time.sleep(0.01)

    def close(self):
        self.flush()
        self._queue.put(None)


class RecordingMotion:
    """Proxy around ``MotionController`` that records each result.

    Only ``move_joint`` and ``move_linear`` are recorded; everything else is
    delegated unchanged. Measurement is taken right after the controller
    confirmed arrival (or failed), from the same feedback the controller uses.
    """

    def __init__(self, motion, recorder, *, get_joints, get_tcp_pose, monotonic=time.monotonic):
        self._motion = motion
        self._recorder = recorder
        self._get_joints = get_joints
        self._get_tcp_pose = get_tcp_pose
        self._monotonic = monotonic

    def __getattr__(self, name):
        return getattr(self._motion, name)

    def _measure(self):
        try:
            joints = list(self._get_joints())
        except Exception:
            joints = None
        try:
            pose = self._get_tcp_pose()
        except Exception:
            pose = None
        return joints, pose

    def move_joint(self, target, speed, name="Move"):
        started = self._monotonic()
        ok, reason = self._motion.move_joint(target, speed, name)
        duration = self._monotonic() - started
        joints, pose = self._measure()
        error = None
        if joints is not None and len(joints) >= 7:
            error = max(abs(float(joints[i]) - float(target[i])) for i in range(7))
        self._recorder.event(
            "motion",
            type="joint",
            name=name,
            ok=bool(ok),
            reason=str(reason),
            speed=float(speed),
            target_j=[float(v) for v in target],
            measured_j=joints,
            measured_p=(pose or {}).get("pos"),
            measured_r=(pose or {}).get("rot"),
            error_j_max_deg=error,
            duration_s=duration,
        )
        return ok, reason

    def move_linear(self, target_pos, target_rot, speed_mm_s, name="MoveLinear", no_progress_timeout_sec=None):
        started = self._monotonic()
        ok, reason = self._motion.move_linear(
            target_pos, target_rot, speed_mm_s, name, no_progress_timeout_sec
        )
        duration = self._monotonic() - started
        joints, pose = self._measure()
        pos_error = rot_error = None
        if pose is not None:
            pos_error = math.sqrt(
                sum((float(pose["pos"][i]) - float(target_pos[i])) ** 2 for i in range(3))
            )
            rot_error = max(
                abs((float(pose["rot"][i]) - float(target_rot[i]) + 180.0) % 360.0 - 180.0)
                for i in range(3)
            )
        self._recorder.event(
            "motion",
            type="linear",
            name=name,
            ok=bool(ok),
            reason=str(reason),
            speed=float(speed_mm_s),
            target_p=[float(v) for v in target_pos],
            target_r=[float(v) for v in target_rot],
            measured_j=joints,
            measured_p=(pose or {}).get("pos"),
            measured_r=(pose or {}).get("rot"),
            error_p_mm=pos_error,
            error_r_max_deg=rot_error,
            duration_s=duration,
        )
        return ok, reason


class RecordingGripper:
    def __init__(self, gripper, recorder, *, monotonic=time.monotonic):
        self._gripper = gripper
        self._recorder = recorder
        self._monotonic = monotonic

    def __getattr__(self, name):
        return getattr(self._gripper, name)

    def _run(self, action, call):
        started = self._monotonic()
        ok, reason = call()
        self._recorder.event(
            "gripper",
            action=action,
            ok=bool(ok),
            reason=str(reason),
            duration_s=self._monotonic() - started,
        )
        return ok, reason

    def grip(self):
        return self._run("grip", self._gripper.grip)

    def release(self):
        return self._run("release", self._gripper.release)
