"""Empty-mold calibration wizard on the offline backend (fake camera, temp files only)."""

import json
import unittest
from pathlib import Path

import numpy as np

from kr810_gui.camera_pick.calibration import load_calibration
from tests.test_camera_pick_calibration import CAL
from tests.test_offline_backend import wait_until
from tests.test_process_offline import ProcessTestCase


class MoldWizardTests(ProcessTestCase):
    def setUp(self):
        super().setUp()
        b = self.backend
        (self.dir / "camera_pick_mold.json").unlink()
        b.camera_pick_worker_info = lambda: {"state": "ready", "detail": ""}
        self.camera.mode = "mold"
        real = self.camera

        def with_photo(not_before, frames, background=None):
            out = real(not_before, frames, background)
            photo = self.dir / f"measure_{real.calls}.jpg"
            photo.write_bytes(b"photo")
            out[len(out) // 2]["image"] = str(photo)
            return out
        b.camera_pick_measure = with_photo
        from tests.test_camera_pick_wizard_core import fast_reach
        fast_reach(b)
        # the robot grips the item at the bottom of the mold, under the calibrated disc position
        self.camera.offset = np.zeros(2)
        b.robot.register_pose([33.0] * 7, [142.0, -783.0, 95.0], CAL["capture_pose"]["rpy_deg"])
        self.assertTrue(b.move_point([33.0] * 7, 30.0, "test pose"))
        self.assertTrue(wait_until(lambda: abs(b.get_current_tcp_pose()["pos"][2] - 95.0) < 0.1, 30))
        self.idle()

    def wait_idle(self):
        self.assertTrue(wait_until(lambda: not self.backend.camera_mold_wizard.busy
                                   and not self.backend._task_thread_active(), 90))
        return self.backend.camera_mold_wizard.state()

    def test_whole_wizard(self):
        b = self.backend
        self.assertEqual(b.camera_pick_wizard_start("mold"), (True, ""))
        self.assertFalse(b.camera_pick_wizard_start()[0])               # one wizard at a time
        self.assertFalse(b.camera_pick_wizard_set_capture_pose("mold")[0])
        self.assertTrue(b.camera_mold_wizard.state()["needs_scale"])
        self.assertEqual(b.camera_pick_wizard_set_pick_pose("mold"), (True, ""))
        self.assertFalse(b.camera_pick_wizard_capture_reference("mold"))    # not at the capture pose yet
        b.processes.cell.set_holding("test")
        self.assertFalse(b.camera_pick_wizard_to_capture())             # never lifts an item out by accident
        b.processes.cell.clear_holding()
        self.assertTrue(b.camera_pick_wizard_to_capture(), self.gui.text()[-500:])
        st = self.wait_idle()
        self.assertTrue(st["draft"]["at_capture"], st["message"])
        motions = self.motions()
        self.camera.occupied = True                                     # the item is still inside
        self.assertTrue(b.camera_pick_wizard_capture_reference("mold"))
        st = self.wait_idle()
        self.assertIsNone(st["draft"]["reference"])
        self.camera.occupied = False
        self.assertTrue(b.camera_pick_wizard_capture_reference("mold"))
        st = self.wait_idle()
        self.assertIsNotNone(st["draft"]["reference"], st["message"])
        self.assertEqual(self.motions(), motions)                       # the photo moves nothing
        self.assertFalse(b.camera_pick_wizard_save(target="mold")[0])   # the scale is compulsory
        self.assertTrue(b.camera_pick_wizard_measure_scale("mold"))
        st = self.wait_idle()
        self.assertFalse(st["needs_scale"], st["message"])
        self.assertTrue(wait_until(lambda: b.camera_mold_wizard.state()["suggested_limits"] is not None, 30))
        disc = Path(b.camera_pick_calibration_path).read_text()
        self.assertEqual(b.camera_pick_wizard_save(target="mold"), (True, ""))
        data = json.loads((self.dir / "camera_pick_mold.json").read_text())
        self.assertEqual(data["drop_clearance_mm"], 3.0)
        cal = load_calibration(self.dir / "camera_pick_mold.json")
        self.assertFalse(cal.verified)
        self.assertEqual(cal.background_image.name, "camera_pick_mold_background.jpg")
        self.assertAlmostEqual(cal.approach_z - cal.pick_tcp[2], 100.0, places=3)
        self.assertEqual(Path(b.camera_pick_calibration_path).read_text(), disc)    # the disc's file is untouched
        self.assertEqual(self.gripper, [])


if __name__ == "__main__":
    unittest.main()
