"""The real worker in replay mode (real model on a saved photo, no camera).

Skipped unless KR810_TEST_VISION_PYTHON points to the vision venv python
(webserver/.venv/bin/python): the model needs torch/ultralytics, which are
never installed in the ROS/app environment.
"""

import os
import tempfile
import time
import unittest
from pathlib import Path

from kr810_gui.vision.worker_client import VisionWorkerClient

ROOT = Path(__file__).resolve().parents[1]
WEBSERVER = ROOT.parent / "webserver"
WORKER = ROOT / "kr810_gui" / "vision" / "worker" / "camera_pick_worker.py"
PHOTO = WEBSERVER / "results" / "raw_20261207_185221.jpg"
PY = os.environ.get("KR810_TEST_VISION_PYTHON", "")


@unittest.skipUnless(PY and Path(PY).exists() and PHOTO.exists(), "vision venv / photo not available")
class ReplayWorkerTests(unittest.TestCase):
    def test_replay_measures_the_saved_photo(self):
        with tempfile.TemporaryDirectory() as tmp:
            replay = Path(tmp) / "replay"
            replay.mkdir()
            (replay / PHOTO.name).symlink_to(PHOTO)
            c = VisionWorkerClient(PY, WORKER, ["--code-dir", WEBSERVER / "code", "--replay", replay,
                                                "--out-dir", Path(tmp) / "out"])
            self.addCleanup(c.stop)
            hello = c.start(timeout=180)
            self.assertIn("replay", hello["camera"])
            not_before = time.time()
            reply = c.measure(not_before, 3, timeout=60)
            self.assertEqual(len(reply["frames"]), 3)
            for f in reply["frames"]:
                self.assertGreaterEqual(f["captured_at"], not_before)
                whole = [p for p in f["picks"] if not p["partial"]]
                self.assertEqual(len(whole), 1)
                self.assertAlmostEqual(whole[0]["x"], 608.0, delta=1.0)
                self.assertAlmostEqual(whole[0]["y"], 360.5, delta=1.0)
            self.assertTrue(any(Path(f.get("image", "")).exists() for f in reply["frames"] if f.get("image")))

    def test_preview_detection_is_display_only_and_pauses_for_measure(self):
        with tempfile.TemporaryDirectory() as tmp:
            replay = Path(tmp) / "replay"
            replay.mkdir()
            (replay / PHOTO.name).symlink_to(PHOTO)
            c = VisionWorkerClient(PY, WORKER, ["--code-dir", WEBSERVER / "code", "--replay", replay,
                                                "--out-dir", Path(tmp) / "out"])
            self.addCleanup(c.stop)
            c.start(timeout=180)
            c.set_preview(True)
            deadline = time.time() + 30
            while time.time() < deadline and not c.latest_preview_pick():
                time.sleep(0.1)
            pick = c.latest_preview_pick()
            self.assertIsNotNone(pick, "no preview detection within 30 s")
            self.assertAlmostEqual(pick["x"], 608.0, delta=1.0)
            self.assertAlmostEqual(pick["y"], 360.5, delta=1.0)
            self.assertFalse(pick["partial"])
            reply = c.measure(time.time(), 5, timeout=60)     # the model is shared: measure still gets all frames
            self.assertEqual(len(reply["frames"]), 5)
            c.set_preview(False)
            self.assertIsNone(c.latest_preview_pick())

    def test_background_gate_values(self):
        other = WEBSERVER / "results" / "raw_20261208_151306.jpg"  # same robot pose, camera view moved
        if not other.exists():
            self.skipTest("second photo missing")
        with tempfile.TemporaryDirectory() as tmp:
            replay = Path(tmp) / "replay"
            replay.mkdir()
            (replay / PHOTO.name).symlink_to(PHOTO)
            c = VisionWorkerClient(PY, WORKER, ["--code-dir", WEBSERVER / "code", "--replay", replay,
                                                "--out-dir", Path(tmp) / "out"])
            self.addCleanup(c.stop)
            c.start(timeout=180)
            same = c.measure(time.time(), 3, timeout=60, background={"image": str(PHOTO), "rows": [0, 105]})
            bg = next(f["background"] for f in same["frames"] if "background" in f)
            self.assertLess(abs(bg["shift_px"][0]) + abs(bg["shift_px"][1]), 1.0)
            self.assertGreater(bg["match"], 0.9)
            moved = c.measure(time.time(), 3, timeout=60, background={"image": str(other), "rows": [0, 105]})
            bg = next(f["background"] for f in moved["frames"] if "background" in f)
            self.assertTrue(abs(bg["shift_px"][0]) > 50 or bg["match"] < 0.5, bg)


if __name__ == "__main__":
    unittest.main()
