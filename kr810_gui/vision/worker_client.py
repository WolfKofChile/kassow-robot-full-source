"""Client for the camera-pick vision worker (separate process, separate venv).

The worker owns the camera and the model and only returns pixels. Every
request carries an id; a reply with another id, or from a previous worker
process, is never returned. A request that times out kills the worker:
the caller must ``start()`` it again explicitly (no silent restarts).

No Qt, ROS or robot imports: usable from a task thread.
"""

import json
import queue
import subprocess
import threading
import time
from pathlib import Path


class WorkerError(RuntimeError):
    """The worker is not running, timed out, or reported an error."""


class VisionWorkerClient:
    def __init__(self, python, worker_script, args=(), *, env=None, log_path=None):
        self._cmd = [str(python), "-I", str(worker_script), *[str(a) for a in args]]
        self._env = env
        self._log_path = Path(log_path) if log_path else None
        self._proc = None
        self._queue = None
        self._next_id = 1
        self._lock = threading.Lock()
        self._preview = None
        self._preview_pick = None   # display only: newest whole disc the worker saw while previewing
        self._preview_place = None  # display only: newest whole mold
        self.info = None

    # ------------------------------------------------------------------ lifecycle
    @property
    def alive(self):
        return self._proc is not None and self._proc.poll() is None

    def start(self, timeout=120.0):
        """(Re)start the worker and return its ``hello`` reply."""
        self.stop()
        stderr = subprocess.DEVNULL
        if self._log_path is not None:
            self._log_path.parent.mkdir(parents=True, exist_ok=True)
            stderr = open(self._log_path, "a", encoding="utf-8")
        try:
            proc = subprocess.Popen(self._cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=stderr,
                                    text=True, bufsize=1, env=self._env)
        except OSError as exc:
            raise WorkerError(f"cannot start vision worker: {exc}") from None
        finally:
            if stderr is not subprocess.DEVNULL:
                stderr.close()
        q = queue.Queue()  # one queue per process: replies of a killed worker can never leak
        threading.Thread(target=self._read, args=(proc, q), daemon=True, name="vision-worker-reader").start()
        self._proc, self._queue, self.info = proc, q, None
        self.info = self._request("hello", {}, timeout)
        return self.info

    def stop(self):
        proc, self._proc = self._proc, None
        if proc is None:
            return
        if proc.poll() is not None:
            self._close_pipes(proc)
            return
        try:
            proc.stdin.write(json.dumps({"id": 0, "cmd": "quit"}) + "\n")
            proc.stdin.flush()
            proc.wait(2.0)
        except Exception:  # noqa: BLE001 - a stuck worker is killed below
            pass
        if proc.poll() is None:
            proc.kill()
            proc.wait(2.0)
        self._close_pipes(proc)

    def _kill(self):
        proc, self._proc = self._proc, None
        if proc is None:
            return
        if proc.poll() is None:
            proc.kill()
            try:
                proc.wait(2.0)
            except subprocess.TimeoutExpired:
                pass
        self._close_pipes(proc)

    @staticmethod
    def _close_pipes(proc):
        for pipe in (proc.stdin, proc.stdout):
            try:
                pipe.close()
            except Exception:  # noqa: BLE001 - the reader thread may still hold stdout
                pass

    def _read(self, proc, q):
        for line in proc.stdout:
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            if "id" not in msg and "preview" in msg:
                self._preview = msg["preview"]
                self._preview_pick = msg.get("pick")
                self._preview_place = msg.get("place")
                continue
            q.put(msg)

    # ------------------------------------------------------------------ requests
    def _request(self, cmd, payload, timeout):
        with self._lock:
            if not self.alive:
                raise WorkerError("vision worker is not running")
            rid, self._next_id = self._next_id, self._next_id + 1
            q = self._queue
            try:
                self._proc.stdin.write(json.dumps({"id": rid, "cmd": cmd, **payload}) + "\n")
                self._proc.stdin.flush()
            except OSError as exc:
                self._kill()
                raise WorkerError(f"vision worker pipe closed: {exc}") from None
            deadline = time.monotonic() + float(timeout)
            while True:
                left = deadline - time.monotonic()
                if left <= 0:
                    self._kill()
                    raise WorkerError(f"vision worker timeout after {timeout:.1f} s on {cmd!r} (worker stopped)")
                try:
                    msg = q.get(timeout=min(left, 0.2))
                except queue.Empty:
                    if not self.alive:
                        raise WorkerError(f"vision worker exited during {cmd!r}") from None
                    continue
                if msg.get("id") != rid:
                    continue  # stale or foreign reply: never used
                if not msg.get("ok"):
                    if cmd == "hello":
                        self._kill()
                    raise WorkerError(str(msg.get("error", f"{cmd} failed")))
                return msg

    def measure(self, not_before, frames, timeout=5.0, background=None):
        """Frames captured at/after ``not_before`` (wall clock), as the worker reports them.

        ``background`` = {"image": reference photo, "rows": [first, last]} asks the worker to
        compare the fixed-machinery strip of the saved (middle) frame with the reference; the
        result is that frame's ``background`` = {"shift_px": [dx, dy], "match": r}.
        """
        payload = {"not_before": float(not_before), "frames": int(frames)}
        if background:
            payload["background"] = {"image": str(background["image"]), "rows": [int(v) for v in background["rows"]]}
        return self._request("measure", payload, timeout)

    def set_preview(self, on, fps=15.0, detect=True):
        if not on:
            self._preview_pick = self._preview_place = None
        return self._request("preview", {"on": bool(on), "fps": float(fps), "detect": bool(detect)}, 5.0)

    def latest_preview(self):
        return self._preview

    def latest_preview_pick(self):
        """Display only (never a robot target): {"x", "y", ..., "captured_at"} or None."""
        return self._preview_pick

    def latest_preview_place(self):
        """Display only (never a robot target): newest whole mold {"x", "y", "cup_radius_px", ...} or None."""
        return self._preview_place

    def compare(self, reference, images, rows, timeout=30.0):
        """Fixed-background shift of each saved photo against ``reference`` (pixels only)."""
        reply = self._request("compare", {"reference": str(reference), "images": [str(i) for i in images],
                                          "rows": [int(v) for v in rows]}, timeout)
        return reply["results"]
