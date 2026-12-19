"""Calibration history from backups (spec 2026-12-16 §5.5): read only, temp files."""

import json
import tempfile
import unittest
from pathlib import Path

from kr810_gui.camera_pick.history import calibration_history


def cal(created, verified=False, ref=(500.0, 300.0)):
    return {"created": created, "reference_pixel": list(ref), "px_per_mm_robot_move": [[2.6, 0], [0, -2.7]],
            "verified": verified, "background": {"image": "camera_pick_background.jpg", "rows": [0, 105]},
            "wizard": {"scale_residual_px": 0.3}}


class HistoryTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.path = self.dir / "camera_pick.json"

    def put(self, name, data):
        (self.dir / name).write_text(json.dumps(data) if isinstance(data, dict) else data)

    def test_one_row_per_calibration_with_its_photo_and_last_verified(self):
        self.put("camera_pick.json.bak-20261214_100000", cal("A"))                 # A replaced by "confirm"
        self.put("camera_pick.json.bak-20261214_110000", cal("A", verified=True))  # A replaced by B's save
        self.put("camera_pick_background.jpg.bak-20261214_110000", "photo A")
        self.put("camera_pick.json.bak-20261214_120000", cal("B"))                 # B replaced by C (no photo backup)
        self.put("camera_pick.json.bak-20261214_120500", "{ broken")               # unreadable: skipped
        self.put("camera_pick.json", cal("C", ref=(542.0, 355.0)))
        self.put("camera_pick_background.jpg", "photo C")
        rows = calibration_history(self.path)
        self.assertEqual([r["created"] for r in rows], ["A", "B", "C"])
        self.assertTrue(rows[0]["verified"])
        self.assertTrue(rows[0]["background"].endswith("bak-20261214_110000"))
        self.assertIsNone(rows[1]["background"])
        self.assertTrue(rows[2]["current"])
        self.assertTrue(rows[2]["background"].endswith("camera_pick_background.jpg"))
        self.assertEqual(rows[2]["reference_pixel"], [542.0, 355.0])
        self.assertEqual(rows[2]["residual_px"], 0.3)

    def test_current_confirmed_after_backups_stays_last(self):
        self.put("camera_pick.json.bak-20261214_100000", cal("C"))                 # before "confirm verified"
        self.put("camera_pick.json", cal("C", verified=True))
        rows = calibration_history(self.path)
        self.assertEqual(len(rows), 1)
        self.assertTrue(rows[0]["verified"] and rows[0]["current"])

    def test_missing_folder_is_empty(self):
        self.assertEqual(calibration_history(self.dir / "none" / "camera_pick.json"), [])


if __name__ == "__main__":
    unittest.main()
