"""Fake camera-pick worker (same JSON-lines protocol as the real one).

FAKE_WORKER_MODE: normal | hang | wrong_id | camera_missing | slow_once
(slow_once: the first measure of the first process sleeps 1 s; the marker
file FAKE_WORKER_MARKER makes later processes normal).
FAKE_WORKER_PIXEL: "x,y" disc pixel to report (default 749.5,321.9).
"""
import json
import os
import sys
import time

MODE = os.environ.get("FAKE_WORKER_MODE", "normal")
MARKER = os.environ.get("FAKE_WORKER_MARKER", "")
PX = [float(v) for v in os.environ.get("FAKE_WORKER_PIXEL", "749.5,321.9").split(",")]


def send(obj):
    print(json.dumps(obj), flush=True)


def main():
    for line in sys.stdin:
        req = json.loads(line)
        rid, cmd = req.get("id"), req.get("cmd")
        if cmd == "quit":
            break
        if cmd == "hello":
            if MODE == "camera_missing":
                send({"id": rid, "ok": False, "error": "camera 'C920' not found (have: /dev/video2 = laptop)"})
            else:
                send({"id": rid, "ok": True, "model": "fake", "camera": "fake C920", "focus": 0, "pid": os.getpid()})
            continue
        if cmd == "preview":
            send({"id": rid, "ok": True})
            continue
        if cmd == "measure":
            if MODE == "hang":
                time.sleep(3600)
            if MODE == "slow_once" and MARKER and not os.path.exists(MARKER):
                open(MARKER, "w").close()
                time.sleep(1.0)
            if MODE == "wrong_id":
                send({"id": rid + 1000, "ok": True, "frames": [], "pid": os.getpid()})
            now = max(time.time(), float(req.get("not_before", 0.0)) + 0.001)
            frames = [{"captured_at": now + 0.03 * i,
                       "picks": [{"x": PX[0], "y": PX[1], "source": "hub", "conf": 0.9, "partial": False,
                                  "disc_radius_px": 84.0}]} for i in range(int(req.get("frames", 15)))]
            if req.get("background"):
                bad = MODE == "bg_bad"
                frames[len(frames) // 2]["background"] = {"shift_px": [50.0, 3.0] if bad else [0.2, 0.1],
                                                          "match": 0.3 if bad else 0.95,
                                                          "reference": req["background"]["image"]}
            send({"id": rid, "ok": True, "frames": frames, "pid": os.getpid()})
            continue
        send({"id": rid, "ok": False, "error": f"unknown command {cmd!r}"})


if __name__ == "__main__":
    main()
