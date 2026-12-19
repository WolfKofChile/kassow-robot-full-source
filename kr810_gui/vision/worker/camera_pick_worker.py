"""Camera-pick vision worker - runs in the VISION venv (torch/ultralytics), never in the ROS python.

    <venv>/bin/python -I camera_pick_worker.py --code-dir ../webserver/code [--replay DIR] [--focus 0]

Owns the camera (found by NAME, focus locked, MJPG 1280x720, one-frame
driver buffer) and the model (GraspPredictor from --code-dir). A reader
thread keeps the newest frame with its capture time. JSON lines on
stdin/stdout, one reply per request id; everything else goes to stderr.

    {"id":1,"cmd":"hello"}
    {"id":2,"cmd":"measure","not_before":<wall time>,"frames":15}
    {"id":3,"cmd":"preview","on":true,"fps":15,"detect":true}
                                                      -> unsolicited {"preview": path, "t": ..., "pick": {...}|null,
                                                                      "place": {...}|null}
       "pick" / "place" (display only) are the newest whole disc / mold the model saw while previewing; the
       model is paused while a "measure" runs, so preview detection never delays or mixes into a measurement.
    {"id":5,"cmd":"compare","reference":path,"images":[path,...],"rows":[0,105]}
                                                      -> {"results": [{"shift_px": [dx, dy], "match": r} | {"error": ...}]}
       fixed-background comparison of saved photos (no camera, no model).
    {"id":4,"cmd":"quit"}

Pixels only: this process knows nothing about the robot.
Standalone on purpose (no kr810_gui imports): it runs with ``python -I``.
"""
import argparse
import contextlib
import json
import os
import sys
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np

_OUT_LOCK = threading.Lock()
_MODEL_LOCK = threading.Lock()   # the predictor is not thread-safe: measure holds it for a whole measurement
PREVIEW_DETECT_MIN_PERIOD_S = 0.1


def send(obj):
    with _OUT_LOCK:
        sys.stdout.write(json.dumps(obj) + "\n")
        sys.stdout.flush()


class _Source:
    """Reader thread keeping the newest (frame, wall time, seq)."""

    def __init__(self):
        self._cond = threading.Condition()
        self._latest = None  # (image, t, seq)
        self._stop = threading.Event()
        self._error = None
        self.description = ""

    def start(self):
        threading.Thread(target=self._run, daemon=True, name="camera-reader").start()

    def _publish(self, image):
        with self._cond:
            seq = self._latest[2] + 1 if self._latest else 1
            self._latest = (image, time.time(), seq)
            self._cond.notify_all()

    def wait_newer(self, seq, not_before, timeout):
        deadline = time.monotonic() + timeout
        with self._cond:
            while True:
                if self._error:
                    raise RuntimeError(self._error)
                latest = self._latest
                if latest and latest[2] > seq and latest[1] >= not_before:
                    return latest
                left = deadline - time.monotonic()
                if left <= 0:
                    raise TimeoutError("no new camera frame")
                self._cond.wait(min(left, 0.1))

    def latest(self):
        with self._cond:
            return self._latest

    def stop(self):
        self._stop.set()


class CameraSource(_Source):
    def __init__(self, webserver_dir, name, focus, width, height):
        super().__init__()
        sys.path.insert(0, str(webserver_dir))
        from camera_device import CameraNotFound, camera_index  # webserver helper: find the C920 by NAME

        try:
            self.index = camera_index(name)
        except CameraNotFound as exc:
            raise RuntimeError(str(exc)) from None
        self.cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera '{name}' (/dev/video{self.index}); is another app using it?")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cap.read()  # some drivers ignore focus before streaming
        self.focus = None
        if focus is not None:
            from camera_focus import CID_FOCUS_ABSOLUTE, CID_FOCUS_AUTO, get_ctrl, set_ctrl

            fd = os.open(f"/dev/video{self.index}", os.O_RDWR)
            try:
                set_ctrl(fd, CID_FOCUS_AUTO, 0)
                set_ctrl(fd, CID_FOCUS_ABSOLUTE, int(focus))
                self.focus = get_ctrl(fd, CID_FOCUS_ABSOLUTE)
            finally:
                os.close(fd)
            if self.focus != int(focus):
                raise RuntimeError(f"focus lock failed: asked {focus}, camera reports {self.focus}")
        self.description = f"{name} /dev/video{self.index} {width}x{height} focus={self.focus}"

    def _run(self):
        failures = 0
        while not self._stop.is_set():
            ok, image = self.cap.read()
            if not ok:
                failures += 1
                if failures >= 50:
                    self._error = "camera stopped sending frames"
                    return
                time.sleep(0.02)
                continue
            failures = 0
            self._publish(image)
        self.cap.release()


class ReplaySource(_Source):
    """Saved photos instead of the camera (offline demo and tests)."""

    def __init__(self, folder, fps=15.0):
        super().__init__()
        self.files = sorted(p for p in Path(folder).iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
        if not self.files:
            raise RuntimeError(f"no images in replay folder {folder}")
        self.images = [cv2.imread(str(p)) for p in self.files]
        self.period = 1.0 / fps
        self.focus = None
        self.description = f"replay {Path(folder).name} ({len(self.files)} images)"

    def _run(self):
        i = 0
        while not self._stop.is_set():
            self._publish(self.images[i % len(self.images)].copy())
            i += 1
            time.sleep(self.period)


def load_predictor(code_dir):
    sys.path.insert(0, str(code_dir))
    model_dir = Path(code_dir).parent / "model"
    with contextlib.redirect_stdout(sys.stderr):
        from grasp_predict import GraspPredictor

        weights, device, label = model_dir / "metal_disc_seg.onnx", "cpu", "CPU ONNX"
        try:
            import torch

            if torch.cuda.is_available() and (model_dir / "metal_disc_seg.pt").exists():
                weights, device, label = model_dir / "metal_disc_seg.pt", 0, f"GPU {torch.cuda.get_device_name(0)}"
        except Exception:  # noqa: BLE001 - CPU ONNX fallback
            pass
        predictor = GraspPredictor(str(weights), device=device)
        predictor(np.zeros((720, 1280, 3), np.uint8))  # warm-up
    return predictor, label


_REFERENCE_CACHE = {}


def background_check(image, reference_path, rows):
    """Phase correlation of the fixed-machinery strip against the reference photo.

    The strip is cached per file *version*: the in-app wizard overwrites the photo under the same name,
    and a cache keyed on the name alone kept comparing with the old photo until the worker restarted
    ("fixed background differs ... recalibrate" right after a recalibration).
    """
    try:
        st = os.stat(reference_path)
    except OSError as exc:
        raise RuntimeError(f"cannot read background reference {reference_path}: {exc}") from None
    key = (str(reference_path), tuple(rows), st.st_mtime_ns, st.st_size)
    if key not in _REFERENCE_CACHE:
        _REFERENCE_CACHE.clear()   # only the newest version of a photo is ever needed
        ref = cv2.imread(str(reference_path), cv2.IMREAD_GRAYSCALE)
        if ref is None:
            raise RuntimeError(f"cannot read background reference {reference_path}")
        _REFERENCE_CACHE[key] = ref[rows[0]:rows[1], :].astype(np.float32)
    ref = _REFERENCE_CACHE[key]
    cur = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)[rows[0]:rows[1], :].astype(np.float32)
    if cur.shape != ref.shape:
        raise RuntimeError(f"background strip size {cur.shape} differs from the reference {ref.shape}")
    window = cv2.createHanningWindow((ref.shape[1], ref.shape[0]), cv2.CV_32F)
    (dx, dy), match = cv2.phaseCorrelate(ref, cur, window)
    return {"shift_px": [float(dx), float(dy)], "match": float(match), "reference": str(reference_path)}


def _clean(item, keys):
    return {k: (float(item[k]) if isinstance(item[k], (int, float)) and not isinstance(item[k], bool) else item[k])
            for k in keys}


def detect(predictor, image):
    """``(picks, places)`` of one image: discs to grip, molds to fill (see grasp_predict)."""
    with contextlib.redirect_stdout(sys.stderr):
        res = predictor(image)
    picks = [_clean(p, ("x", "y", "source", "conf", "partial", "disc_radius_px")) for p in res["picks"]]
    places = [_clean(p, ("x", "y", "source", "conf", "partial", "occupied", "cup_radius_px"))
              for p in res.get("places", [])]
    # A disc whose hub is seen but whose body is not still fills the mold.
    hubs = [o["circle"] for o in res.get("objects", []) if o["cls"] == "metal_center" and "circle" in o]
    for place in places:
        radius = place["cup_radius_px"]
        if radius and any(np.hypot(h["cx"] - place["x"], h["cy"] - place["y"]) < 0.6 * radius for h in hubs):
            place["occupied"] = True
    return picks, places


def picks_of(predictor, image):
    return detect(predictor, image)[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--code-dir", required=True)
    ap.add_argument("--replay")
    ap.add_argument("--focus", type=int)
    ap.add_argument("--camera-name", default="C920")
    ap.add_argument("--out-dir", default=str(Path(tempfile.gettempdir()) / "kr810_camera_pick"))
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    a = ap.parse_args()
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)

    source = predictor = label = None
    init_error = None
    try:
        source = ReplaySource(a.replay) if a.replay else CameraSource(
            Path(a.code_dir).parent, a.camera_name, a.focus, a.width, a.height)
        source.start()
        predictor, label = load_predictor(a.code_dir)
    except Exception as exc:  # noqa: BLE001 - reported on hello, never crashes silently
        init_error = f"{type(exc).__name__}: {exc}"

    preview = {"on": False, "period": 1.0 / 15.0, "detect": False, "pick": None, "place": None}

    def preview_loop():
        n = 0
        while True:
            time.sleep(preview["period"])
            if not preview["on"] or source is None:
                continue
            latest = source.latest()
            if latest is None:
                continue
            n += 1
            path = out / f"preview_{n % 3}.jpg"   # 3 files: the GUI never reads one being rewritten
            cv2.imwrite(str(path), latest[0], [cv2.IMWRITE_JPEG_QUALITY, 85])
            msg = {"preview": str(path), "t": latest[1]}
            if preview["detect"]:
                msg["pick"] = preview["pick"]
                msg["place"] = preview["place"]
            send(msg)

    def detect_loop():
        """Display only: the newest whole disc and mold on the newest frame, while the preview wants them."""
        seq = 0
        while True:
            if not (preview["on"] and preview["detect"]) or source is None or predictor is None:
                preview["pick"] = preview["place"] = None
                time.sleep(0.2)
                continue
            started = time.monotonic()
            latest = source.latest()
            if latest is not None and latest[2] != seq and _MODEL_LOCK.acquire(blocking=False):
                try:
                    seq = latest[2]
                    picks, places = detect(predictor, latest[0])
                    whole = [p for p in picks if not p.get("partial")]
                    molds = sorted((p for p in places if not p.get("partial") and p.get("source") == "cup_circle"),
                                   key=lambda p: -float(p.get("conf", 0.0)))
                    preview["pick"] = dict(whole[0], captured_at=latest[1]) if whole else None
                    preview["place"] = dict(molds[0], captured_at=latest[1]) if molds else None
                except Exception as exc:  # noqa: BLE001 - display only: never kill the worker
                    print(f"preview detection failed: {exc!r}", file=sys.stderr)
                    preview["pick"] = preview["place"] = None
                finally:
                    _MODEL_LOCK.release()
            time.sleep(max(0.0, PREVIEW_DETECT_MIN_PERIOD_S - (time.monotonic() - started)))

    threading.Thread(target=preview_loop, daemon=True, name="preview").start()
    threading.Thread(target=detect_loop, daemon=True, name="preview-detect").start()

    for line in sys.stdin:
        try:
            req = json.loads(line)
        except ValueError:
            continue
        rid, cmd = req.get("id"), req.get("cmd")
        if cmd == "quit":
            break
        try:
            if init_error:
                raise RuntimeError(init_error)
            if cmd == "hello":
                send({"id": rid, "ok": True, "model": label, "camera": source.description,
                      "focus": source.focus, "pid": os.getpid()})
            elif cmd == "preview":
                preview["on"] = bool(req.get("on"))
                preview["period"] = 1.0 / max(0.5, min(20.0, float(req.get("fps", 15.0))))
                preview["detect"] = bool(req.get("detect", False))
                send({"id": rid, "ok": True})
            elif cmd == "compare":
                results = []
                for path in req.get("images", []):
                    try:
                        image = cv2.imread(str(path))
                        if image is None:
                            raise RuntimeError(f"cannot read {path}")
                        r = background_check(image, req["reference"], req["rows"])
                        results.append({"shift_px": r["shift_px"], "match": r["match"]})
                    except Exception as exc:  # noqa: BLE001 - one bad photo is reported, the rest still compare
                        results.append({"error": f"{type(exc).__name__}: {exc}"})
                send({"id": rid, "ok": True, "results": results})
            elif cmd == "measure":
                not_before, count = float(req["not_before"]), int(req.get("frames", 15))
                seq, frames, middle = 0, [], None
                latest = source.latest()
                seq = latest[2] if latest and latest[1] < not_before else 0
                with _MODEL_LOCK:   # preview detection pauses for the whole measurement
                    for i in range(count):
                        image, t, seq = source.wait_newer(seq, not_before, timeout=2.0)
                        picks, places = detect(predictor, image)
                        frame = {"captured_at": t, "picks": picks, "places": places}
                        if i == count // 2:
                            middle = out / f"measure_{rid}.jpg"
                            cv2.imwrite(str(middle), image)
                            frame["image"] = str(middle)
                            if req.get("background"):
                                bg = req["background"]
                                frame["background"] = background_check(image, bg["image"], bg["rows"])
                        frames.append(frame)
                send({"id": rid, "ok": True, "frames": frames, "pid": os.getpid()})
            else:
                raise ValueError(f"unknown command {cmd!r}")
        except Exception as exc:  # noqa: BLE001
            send({"id": rid, "ok": False, "error": f"{type(exc).__name__}: {exc}" if not init_error else str(exc)})
    if source is not None:
        source.stop()


if __name__ == "__main__":
    main()
