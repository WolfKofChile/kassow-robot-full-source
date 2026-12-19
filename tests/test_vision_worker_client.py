"""VisionWorkerClient against a fake worker process (no camera, no model)."""

import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

from kr810_gui.vision.worker_client import VisionWorkerClient, WorkerError

FAKE = Path(__file__).resolve().parent / "fixtures" / "fake_camera_pick_worker.py"


class ClientTests(unittest.TestCase):
    def client(self, mode="normal", **env):
        e = dict(os.environ, FAKE_WORKER_MODE=mode, **env)
        c = VisionWorkerClient(sys.executable, FAKE, (), env=e)
        self.addCleanup(c.stop)
        return c

    def test_normal_measure(self):
        c = self.client()
        hello = c.start(timeout=10)
        self.assertEqual(hello["model"], "fake")
        not_before = time.time()
        reply = c.measure(not_before, 15, timeout=5)
        self.assertEqual(len(reply["frames"]), 15)
        self.assertTrue(all(f["captured_at"] >= not_before for f in reply["frames"]))
        self.assertTrue(c.alive)

    def test_hang_times_out_and_kills(self):
        c = self.client("hang")
        c.start(timeout=10)
        t0 = time.monotonic()
        with self.assertRaises(WorkerError) as ctx:
            c.measure(time.time(), 15, timeout=0.5)
        self.assertIn("timeout", str(ctx.exception))
        self.assertLess(time.monotonic() - t0, 3.0)
        self.assertFalse(c.alive)
        with self.assertRaises(WorkerError):
            c.measure(time.time(), 15, timeout=0.5)  # dead worker: refused, not restarted silently

    def test_wrong_id_ignored(self):
        c = self.client("wrong_id")
        c.start(timeout=10)
        reply = c.measure(time.time(), 15, timeout=5)
        self.assertEqual(len(reply["frames"]), 15)

    def test_camera_missing_on_start(self):
        c = self.client("camera_missing")
        with self.assertRaises(WorkerError) as ctx:
            c.start(timeout=10)
        self.assertIn("C920", str(ctx.exception))
        self.assertFalse(c.alive)

    def test_stale_reply_after_restart_ignored(self):
        with tempfile.TemporaryDirectory() as tmp:
            c = self.client("slow_once", FAKE_WORKER_MARKER=str(Path(tmp) / "marker"))
            first = c.start(timeout=10)
            with self.assertRaises(WorkerError):
                c.measure(time.time(), 15, timeout=0.3)
            second = c.start(timeout=10)
            self.assertNotEqual(first["pid"], second["pid"])
            time.sleep(1.2)  # the killed worker's late reply would have arrived by now
            reply = c.measure(time.time(), 15, timeout=5)
            self.assertEqual(reply["pid"], second["pid"])

    def test_worker_error_reply(self):
        c = self.client()
        c.start(timeout=10)
        with self.assertRaises(WorkerError) as ctx:
            c._request("bogus", {}, timeout=5)
        self.assertIn("unknown command", str(ctx.exception))

    def test_background_request_passed_to_worker(self):
        c = self.client()
        c.start(timeout=10)
        reply = c.measure(time.time(), 15, timeout=5, background={"image": "/tmp/ref.jpg", "rows": [0, 105]})
        bg = [f["background"] for f in reply["frames"] if "background" in f]
        self.assertEqual(len(bg), 1)
        self.assertEqual(bg[0]["reference"], "/tmp/ref.jpg")
        plain = c.measure(time.time(), 15, timeout=5)
        self.assertFalse(any("background" in f for f in plain["frames"]))


if __name__ == "__main__":
    unittest.main()
