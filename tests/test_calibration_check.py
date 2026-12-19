"""Calibration check (spec 2026-12-16 §5.4) on the offline backend: fake camera, temp files, no real robot."""

import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from kr810_gui.camera_pick.calibration import load_calibration
from kr810_gui.settings import camera_pick as cps
from tests.test_offline_backend import wait_until
from tests.test_process_offline import ProcessTestCase


class CheckTestCase(ProcessTestCase):
    def setUp(self):
        super().setUp()
        b = self.backend
        b.camera_pick_worker_info = lambda: {"state": "ready", "detail": ""}
        b._camera_pick_path_check = lambda joints, deltas: SimpleNamespace(ok=True, reason="", worst_condition=5.0)
        self.logdir = self.dir / "checks"
        p = patch.object(cps, "CALIBRATION_CHECK_DIR", self.logdir)
        p.start()
        self.addCleanup(p.stop)
        real = self.camera
        self.bg_shift = [0.1, 0.0]

        def with_photo(not_before, frames, background=None):
            out = real(not_before, frames, background)
            photo = self.dir / f"measure_{real.calls}.jpg"
            photo.write_bytes(b"photo")
            out[len(out) // 2]["image"] = str(photo)
            if background:
                out[frames // 2]["background"] = {"shift_px": list(self.bg_shift), "match": 0.95}
            return out
        b.camera_pick_measure = with_photo
        self.compared = []
        self.compare_shift = 0.2

        def compare(reference, images, rows):
            self.compared.append((reference, list(images), list(rows)))
            return [{"shift_px": [self.compare_shift, 0.0], "match": 0.95} for _ in images]
        b.camera_pick_compare = compare
        self.cal = load_calibration(self.dir / "camera_pick.json")

    def to_capture(self):
        b = self.backend
        self.assertTrue(b.camera_pick_to_capture(25.0))
        self.assertTrue(wait_until(lambda: b._command_owner is None and b.reached(list(self.cal.capture_joints)), 30))
        self.idle()

    def wait_check(self):
        b = self.backend
        self.assertTrue(wait_until(lambda: not b.calibration_check.busy and not b._task_thread_active(), 90))
        return b.calibration_check.state()

    def log(self):
        lines = []
        for f in sorted(self.logdir.glob("*.jsonl")):
            lines += [json.loads(line) for line in f.read_text().splitlines()]
        return lines


class OnSiteTests(CheckTestCase):
    def test_needs_the_capture_pose_and_moves_nothing(self):
        b = self.backend
        ok, reason = b.calibration_check_on_site()
        self.assertFalse(ok)
        self.assertIn("Về tư thế chụp", reason)
        self.to_capture()
        motions = self.motions()
        self.assertEqual(b.calibration_check_on_site(), (True, ""))
        st = self.wait_check()
        r = st["results"]["disc"]["on_site"]
        self.assertTrue(r["passed"], st["message"])
        self.assertEqual(r["background"]["shift"], 0.04)               # 0.1 px x 0.38 mm/px
        np.testing.assert_allclose(r["target_seen"]["from_reference_mm"], -self.camera.offset, atol=0.05)
        self.assertLess(r["pose_error_mm"], 0.5)
        self.assertEqual(self.motions(), motions)                     # a photo only
        self.assertEqual(self.gripper, [])
        logged = self.log()
        self.assertEqual([x["kind"] for x in logged], ["on_site"])
        self.assertTrue(logged[0]["photos"][0].startswith(str(self.logdir)))
        self.assertEqual(logged[0]["calibration"], self.cal.created)

    def test_nothing_in_view_still_reports_the_background(self):
        b = self.backend
        self.to_capture()
        self.camera.mode = "nothing"
        self.bg_shift = [4.0, 0.0]
        self.assertTrue(b.calibration_check_on_site()[0])
        r = self.wait_check()["results"]["disc"]["on_site"]
        self.assertIn("reason", r["target_seen"])
        self.assertFalse(r["passed"])                                  # 4 px = 1.5 mm > 1 mm
        self.assertIn("TRƯỢT", r["summary"])

    def test_calibration_files_are_never_written(self):
        b = self.backend
        before = {p.name: p.read_bytes() for p in self.dir.glob("camera_pick*")}
        self.to_capture()
        self.assertTrue(b.calibration_check_on_site()[0])
        self.wait_check()
        self.assertTrue(b.calibration_check_scale()[0])
        self.wait_check()
        self.assertEqual({p.name: p.read_bytes() for p in self.dir.glob("camera_pick*")}, before)


class ScaleTests(CheckTestCase):
    def test_scale_passes_then_fails_when_the_view_scale_changed(self):
        b = self.backend
        self.to_capture()
        motions = self.motions()
        self.assertEqual(b.calibration_check_scale(), (True, ""))
        st = self.wait_check()
        r = st["results"]["disc"]["scale"]
        self.assertTrue(r["passed"], st["message"])
        self.assertLess(max(m["error_mm"] for m in r["moves"]), 0.05)
        log = b.robot.motion_log[motions:]
        self.assertEqual(len(log), 4)                                  # +X, back, +Y, back
        self.assertTrue(b.reached(list(self.cal.capture_joints)) or
                        np.linalg.norm(np.subtract(b.get_current_tcp_pose()["pos"], self.cal.capture_tcp)) < 0.5)
        # the camera now sees 10 % larger moves (e.g. its height changed)
        cal = self.camera.cal
        self.camera.cal = SimpleNamespace(reference_pixel=cal.reference_pixel, capture_tcp=cal.capture_tcp,
                                          px_per_mm=cal.px_per_mm * 1.1)
        self.assertTrue(b.calibration_check_scale()[0])
        r = self.wait_check()["results"]["disc"]["scale"]
        self.assertFalse(r["passed"])
        self.assertAlmostEqual(max(m["error_mm"] for m in r["moves"]), 2.0, delta=0.1)
        self.assertEqual(self.gripper, [])

    def test_refused_while_holding_or_app_disabled(self):
        b = self.backend
        self.to_capture()
        b.processes.cell.set_holding("test")
        ok, reason = b.calibration_check_scale()
        self.assertFalse(ok)
        self.assertIn("cầm vật", reason)
        b.processes.cell.clear_holding()
        b.set_app_enabled(False)
        self.assertFalse(b.calibration_check_scale()[0])
        self.assertFalse(b.calibration_check_repeat()[0])


class RepeatTests(CheckTestCase):
    def test_repeat_good_then_camera_mount_moving(self):
        b = self.backend
        self.to_capture()
        motions = self.motions()
        self.assertEqual(b.calibration_check_repeat(speed_deg_s=25.0), (True, ""))
        st = self.wait_check()
        r = st["results"]["disc"]["repeat"]
        self.assertTrue(r["passed"], st["message"])
        self.assertIn("lặp lại tốt", r["verdict"])
        self.assertEqual(len(r["runs"]), 5)
        self.assertEqual(len(b.robot.motion_log) - motions, 10)        # HOME + capture, 5 times
        self.assertEqual(len(self.compared[-1][1]), 4)                 # runs 2..5 against run 1
        self.compare_shift = 2.5
        self.assertTrue(b.calibration_check_repeat(speed_deg_s=25.0)[0])
        r = self.wait_check()["results"]["disc"]["repeat"]
        self.assertFalse(r["passed"])
        self.assertIn("gá camera xê dịch", r["verdict"])
        self.assertEqual(self.gripper, [])

    def test_repeat_needs_home_or_capture_pose(self):
        b = self.backend
        b.robot.register_pose([33.0] * 7, [142.0, -783.0, 95.0], self.cal.capture_rpy.tolist())
        self.assertTrue(b.move_point([33.0] * 7, 30.0, "test pose"))
        self.assertTrue(wait_until(lambda: b._command_owner is None and b.reached([33.0] * 7), 30))
        ok, reason = b.calibration_check_repeat()
        self.assertFalse(ok)
        self.assertIn("HOME hoặc tư thế chụp", reason)


class HistoryCoreTests(CheckTestCase):
    def test_refresh_compares_older_photos_with_the_current_one(self):
        b = self.backend
        live = self.dir / "camera_pick.json"
        data = json.loads(live.read_text())
        (self.dir / "camera_pick.json.bak-20261214_100000").write_text(json.dumps(dict(data, created="old")))
        (self.dir / f"{self.cal.background_image.name}.bak-20261214_100000").write_bytes(b"old photo")
        self.assertTrue(b.camera_calibration_history_refresh())
        self.assertTrue(wait_until(lambda: b.camera_calibration_history()["state"] == "ok", 10))
        rows = b.camera_calibration_history()["rows"]
        self.assertEqual([r["created"] for r in rows], ["old", self.cal.created])
        self.assertEqual(rows[0]["vs_current"]["shift_px"], [0.2, 0.0])
        self.assertEqual(self.compared[-1][0], str(self.cal.background_image))


if __name__ == "__main__":
    unittest.main()
