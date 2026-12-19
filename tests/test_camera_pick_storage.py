"""Writing camera-pick calibrations (validated, backed up) and the verified flag."""

import json
import tempfile
import time
import unittest
from pathlib import Path

from kr810_gui.camera_pick.calibration import CalibrationError, load_calibration
from kr810_gui.camera_pick.storage import install_calibration, set_verified
from tests.test_camera_pick_calibration import CAL


class StorageTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.photo = self.dir / "photo.jpg"
        self.photo.write_bytes(b"jpeg")
        self.dest = self.dir / "cfg" / "camera_pick.json"
        self.data = {k: v for k, v in CAL.items() if k != "background"}
        self.data["background"] = {"rows": [0, 105]}

    def test_install_writes_json_and_photo(self):
        install_calibration(self.data, self.dest, self.photo, force=False)
        cal = load_calibration(self.dest)
        self.assertEqual(cal.background_image.name, "camera_pick_background.jpg")
        self.assertEqual((self.dest.parent / "camera_pick_background.jpg").read_bytes(), b"jpeg")

    def test_install_refuses_existing_without_force_and_backs_up_with_force(self):
        install_calibration(self.data, self.dest, self.photo, force=False)
        with self.assertRaises(FileExistsError):
            install_calibration(self.data, self.dest, self.photo, force=False)
        install_calibration(dict(self.data, created="new"), self.dest, self.photo, force=True)
        self.assertEqual(len(list(self.dest.parent.glob("camera_pick.json.bak-*"))), 1)
        self.assertEqual(json.loads(self.dest.read_text())["created"], "new")

    def test_install_refuses_invalid_data_and_keeps_dest(self):
        install_calibration(self.data, self.dest, self.photo, force=False)
        before = self.dest.read_text()
        with self.assertRaises(CalibrationError):
            install_calibration(dict(self.data, reference_pixel=[1.0]), self.dest, self.photo, force=True)
        self.assertEqual(self.dest.read_text(), before)

    def test_verified_default_and_set_verified(self):
        install_calibration(self.data, self.dest, self.photo, force=False)
        self.assertTrue(load_calibration(self.dest).verified)  # missing field = verified (older files)
        set_verified(self.dest, False)
        self.assertFalse(load_calibration(self.dest).verified)
        time.sleep(1.1)  # distinct backup timestamp
        set_verified(self.dest, True)
        data = json.loads(self.dest.read_text())
        self.assertTrue(data["verified"])
        for key in ("reference_pixel", "mm_per_px", "capture_pose", "pick_pose", "limits_mm", "background"):
            self.assertIn(key, data)
        self.assertGreaterEqual(len(list(self.dest.parent.glob("camera_pick.json.bak-*"))), 2)

    def test_set_verified_writes_only_that_field_of_the_current_file(self):
        install_calibration(self.data, self.dest, self.photo, force=False)
        replaced = json.loads(self.dest.read_text())
        replaced["created"] = "replaced on disk"
        self.dest.write_text(json.dumps(replaced))
        set_verified(self.dest, True)
        self.assertEqual(json.loads(self.dest.read_text())["created"], "replaced on disk")


if __name__ == "__main__":
    unittest.main()
