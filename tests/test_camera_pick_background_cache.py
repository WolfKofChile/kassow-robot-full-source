"""The worker's fixed-background check follows a photo overwritten under the same name (no camera)."""

import os
import tempfile
import unittest
from pathlib import Path

import numpy as np

try:
    import cv2
    from kr810_gui.vision.worker.camera_pick_worker import background_check
except ImportError:   # cv2 is only in some environments
    cv2 = None


def scene(shift):
    rng = np.random.default_rng(7)
    base = (rng.random((720, 1400)) * 255).astype(np.uint8)
    base = cv2.GaussianBlur(base, (9, 9), 3)
    return cv2.cvtColor(np.ascontiguousarray(base[:, shift:shift + 1280]), cv2.COLOR_GRAY2BGR)


@unittest.skipIf(cv2 is None, "OpenCV not installed")
class BackgroundCacheTests(unittest.TestCase):
    def test_recalibrated_photo_is_used_without_restarting_the_worker(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "camera_pick_background.jpg"
            old, new = scene(0), scene(60)          # camera mount moved by 60 px
            cv2.imwrite(str(path), old)
            first = background_check(old, path, [0, 105])
            self.assertLess(np.hypot(*first["shift_px"]), 1.0)
            moved = background_check(new, path, [0, 105])
            self.assertGreater(np.hypot(*moved["shift_px"]), 3.0, moved)   # the run's gate refuses this
            cv2.imwrite(str(path), new)            # the wizard saves the new photo under the same name
            st = path.stat()
            os.utime(path, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000))
            again = background_check(new, path, [0, 105])
            self.assertLess(np.hypot(*again["shift_px"]), 1.0, again)
            self.assertGreater(again["match"], 0.7, again)

    def test_missing_photo_is_an_error(self):
        with self.assertRaises(RuntimeError):
            background_check(scene(0), "/nonexistent/photo.jpg", [0, 105])


if __name__ == "__main__":
    unittest.main()
