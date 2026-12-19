"""One-pass disc + mold calibration (spec 2026-12-16 §5.2) on the offline backend (fake camera, temp files)."""

import json
import time
import unittest

import numpy as np

from kr810_gui.camera_pick.calibration import load_calibration
from tests.test_camera_pick_calibration import CAL
from tests.test_offline_backend import wait_until
from tests.test_process_offline import ProcessTestCase

MOLD_SCALE = 0.91              # the mold mouth is lower than the disc face: it looks smaller
MOLD_SHIFT_PX = np.array([7.0, 3.0])


class PairCamera:
    """Disc in the mold ("pair"), the empty mold ("empty") or nothing, under the simulated camera."""

    def __init__(self, backend, cal, directory):
        self.backend, self.cal, self.dir = backend, cal, directory
        self.mode, self.calls = "pair", 0

    def pixels(self):
        R = np.asarray(self.backend.robot.snapshot()[1][:2], float)
        move = R - self.cal.capture_tcp[:2]
        disc = self.cal.reference_pixel + self.cal.px_per_mm @ move
        mold = self.cal.reference_pixel + MOLD_SHIFT_PX + MOLD_SCALE * self.cal.px_per_mm @ move
        return disc, mold

    def __call__(self, not_before, frames, background=None):
        self.calls += 1
        disc, mold = self.pixels()
        d = {"x": disc[0], "y": disc[1], "source": "hub", "conf": 0.9, "partial": False}
        m = {"x": mold[0], "y": mold[1], "source": "cup_circle", "conf": 0.97, "partial": False,
             "occupied": self.mode == "pair", "cup_radius_px": 110.0}
        out = [{"captured_at": max(time.time(), not_before) + 0.001 * i,
                "picks": [dict(d)] if self.mode == "pair" else [],
                "places": [dict(m)] if self.mode in ("pair", "empty") else []} for i in range(frames)]
        photo = self.dir / f"measure_{self.calls}_{self.mode}.jpg"
        photo.write_bytes(self.mode.encode())
        out[frames // 2]["image"] = str(photo)
        return out


class CombinedWizardTests(ProcessTestCase):
    def setUp(self):
        super().setUp()
        b = self.backend
        b.camera_pick_worker_info = lambda: {"state": "ready", "detail": ""}
        self.cal = load_calibration(self.dir / "camera_pick.json")
        self.camera = PairCamera(b, self.cal, self.dir)
        b.camera_pick_measure = self.camera
        from tests.test_camera_pick_wizard_core import fast_reach
        fast_reach(b)
        b.robot.register_pose([33.0] * 7, [142.0, -783.0, 95.0], CAL["capture_pose"]["rpy_deg"])
        self.assertTrue(b.move_point([33.0] * 7, 30.0, "test pose"))
        self.assertTrue(wait_until(lambda: abs(b.get_current_tcp_pose()["pos"][2] - 95.0) < 0.1, 30))
        self.idle()

    def wait_idle(self):
        w = self.backend.camera_combined_wizard
        self.assertTrue(wait_until(lambda: not w.busy and not self.backend._task_thread_active(), 90))
        return w.state()

    def run_to_empty_mold(self):
        b = self.backend
        self.assertEqual(b.camera_combined_start(), (True, ""))
        self.assertFalse(b.camera_pick_wizard_start("mold")[0])           # one calibration at a time
        self.assertEqual(b.camera_combined_set_pick_pose(), (True, ""))
        b.processes.cell.set_holding("test")
        self.assertFalse(b.camera_combined_capture_reference())          # never lifts the item out
        b.processes.cell.clear_holding()
        self.assertTrue(b.camera_combined_capture_reference(), self.gui.text()[-500:])
        st = self.wait_idle()
        self.assertIsNotNone(st["draft"]["reference"], st["message"])
        disc, mold = self.camera.pixels()
        np.testing.assert_allclose(st["draft"]["reference"]["pixel"], disc, atol=0.01)
        np.testing.assert_allclose(st["draft"]["mold_occupied"]["pixel"], mold, atol=0.01)
        plan = b.camera_combined_scale_plan()
        self.assertTrue(plan["moves"], plan["reason"])
        self.assertTrue(b.camera_combined_measure_scale())
        st = self.wait_idle()
        self.assertIsNotNone(st["draft"]["mold_scale"], st["message"])
        np.testing.assert_allclose(st["draft"]["scale"]["px_per_mm"], self.cal.px_per_mm, atol=0.01)
        np.testing.assert_allclose(st["draft"]["mold_scale"]["px_per_mm"], MOLD_SCALE * self.cal.px_per_mm, atol=0.01)
        self.camera.mode = "empty"
        motions = self.motions()
        self.assertTrue(b.camera_combined_capture_empty_mold())
        st = self.wait_idle()
        self.assertIsNotNone(st["draft"]["mold_reference"], st["message"])
        self.assertEqual(self.motions(), motions)                        # the photo moves nothing
        self.assertTrue(wait_until(lambda: b.camera_combined_wizard.limits_state not in ("computing", ""), 30))
        return st

    def test_one_pass_writes_both_calibrations(self):
        b = self.backend
        st = self.run_to_empty_mold()
        self.assertEqual(b.camera_combined_wizard.limits_state, "ok")
        self.assertEqual(b.camera_combined_save(), (True, ""))
        disc = load_calibration(self.dir / "camera_pick.json")
        mold = load_calibration(self.dir / "camera_pick_mold.json")
        self.assertEqual(disc.created, mold.created)
        self.assertFalse(disc.verified or mold.verified)
        np.testing.assert_allclose(disc.pick_tcp, mold.pick_tcp)
        np.testing.assert_allclose(disc.capture_joints, self.cal.capture_joints)
        self.assertAlmostEqual(mold.approach_z - mold.pick_tcp[2], 100.0, places=3)
        np.testing.assert_allclose(mold.reference_pixel, st["draft"]["mold_reference"]["pixel"])
        np.testing.assert_allclose(mold.px_per_mm, MOLD_SCALE * self.cal.px_per_mm, atol=0.01)
        self.assertEqual(disc.background_image.read_bytes(), b"pair")      # disc photo: item in the mold
        self.assertEqual(mold.background_image.read_bytes(), b"empty")
        self.assertEqual(self.gripper, [])
        self.assertFalse(b.camera_combined_wizard.active)

    def test_invalid_mold_writes_neither_file(self):
        b = self.backend
        self.run_to_empty_mold()
        before = {p.name: p.read_bytes() for p in self.dir.glob("camera_pick*")}
        b.camera_combined_wizard.draft["mold_scale"]["mm_per_px"] = [[1.0, 0.0], [0.0, 1.0]]   # 1 mm/px: refused
        ok, reason = b.camera_combined_save()
        self.assertFalse(ok)
        self.assertIn("lưu thất bại", reason)
        self.assertEqual({p.name: p.read_bytes() for p in self.dir.glob("camera_pick*")}, before)
        self.assertTrue(b.camera_combined_wizard.active)                  # the draft is kept

    def test_reference_needs_disc_and_mold_in_view(self):
        b = self.backend
        self.assertEqual(b.camera_combined_start(), (True, ""))
        self.assertEqual(b.camera_combined_set_pick_pose(), (True, ""))
        self.camera.mode = "empty"
        self.assertTrue(b.camera_combined_capture_reference())
        st = self.wait_idle()
        self.assertIsNone(st["draft"]["reference"])
        self.assertIn("disc and one whole mold", st["message"])
        self.assertEqual(json.loads((self.dir / "camera_pick.json").read_text())["created"], self.cal.created)


if __name__ == "__main__":
    unittest.main()
