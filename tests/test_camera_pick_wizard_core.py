"""In-app camera-pick calibration wizard on the offline backend (fake camera, temp files only)."""

import json
import time
import unittest
from pathlib import Path

import numpy as np

from kr810_gui.camera_pick.calibration import load_calibration
from tests.test_camera_pick_calibration import CAL
from tests import test_camera_pick_core as core_tests
from tests.test_offline_backend import wait_until


class PhotoCamera(core_tests.FakeCamera):
    """FakeCamera that also saves the middle frame like the worker does."""

    def __init__(self, *a, directory, **k):
        super().__init__(*a, **k)
        self.directory = Path(directory)

    def __call__(self, not_before, frames, background=None):
        out = super().__call__(not_before, frames, background)
        photo = self.directory / f"measure_{self.calls}.jpg"
        photo.write_bytes(b"photo %d" % self.calls)
        out[frames // 2]["image"] = str(photo)
        return out


def fast_reach(app):
    """Replace the (slow, real) reach check by a box on the first (sideways) line: +X 30, -Y 10, else the caps."""
    app._camera_pick_path_check = lambda joints, deltas: type("R", (), {
        "ok": deltas[0][0] <= 30.0 and deltas[0][1] >= -10.0, "worst_condition": 20.0, "reason": ""})()


class CameraPickWizardCoreTests(unittest.TestCase):
    # reuse build()/run_to_end() of the phase-1 core tests, not their test methods
    build = core_tests.CameraPickCoreTests.build
    run_to_end = core_tests.CameraPickCoreTests.run_to_end

    def setUp(self):
        b = self.build((0.0, 0.0))
        self.cal_path = b.camera_pick_calibration_path
        self.camera = PhotoCamera(b, load_calibration(self.cal_path), (0.0, 0.0), directory=self.cal_path.parent)
        b.camera_pick_measure = self.camera
        fast_reach(b)

    def wait_idle(self):
        # "busy" ends a moment before the task thread does
        self.assertTrue(wait_until(lambda: not self.backend.camera_pick_wizard_state()["busy"]
                                   and not self.backend._task_thread_active(), 60))
        return self.backend.camera_pick_wizard_state()

    def go_to_pick(self):
        state = self.run_to_end()
        self.assertEqual(state["state"], "done", state)

    def test_full_wizard_saves_unverified_then_confirm(self):
        b = self.backend
        self.go_to_pick()  # the gripper is now concentric with the (fake) disc
        self.assertEqual(b.camera_pick_wizard_start(), (True, ""))
        self.assertEqual(b.camera_pick_wizard_set_pick_pose(), (True, ""))
        self.assertTrue(b.camera_pick_wizard_capture_reference())
        st = self.wait_idle()
        self.assertIsNotNone(st["draft"]["reference"], st["message"])
        np.testing.assert_allclose(st["draft"]["reference"]["pixel"], CAL["reference_pixel"], atol=0.1)
        plan = b.camera_pick_wizard_scale_plan()   # the reach box allows +X 30 and -Y 10 only
        self.assertEqual(plan["moves"], [(30.0, 0.0), (-40.0, 0.0), (0.0, 40.0), (0.0, -10.0)], plan)
        self.assertGreater(plan["duration_s"], 30.0)
        self.assertTrue(b.camera_pick_wizard_measure_scale())
        st = self.wait_idle()
        self.assertIsNotNone(st["draft"]["scale"], st["message"])
        np.testing.assert_allclose(st["draft"]["scale"]["px_per_mm"], np.linalg.inv(CAL["mm_per_px"]), atol=0.01)
        self.assertTrue(wait_until(lambda: b.camera_pick_wizard_state()["suggested_limits"] is not None, 30))
        lim = b.camera_pick_wizard_state()["suggested_limits"]
        # the sideways line now ends at C + d + s (camera centre over the disc): the box applies to d + s
        shift = np.asarray(CAL["mm_per_px"]) @ (np.array([640.0, 360.0]) - CAL["reference_pixel"])
        self.assertEqual(lim["x"][1], 5.0 * np.floor((30.0 - shift[0]) / 5.0))
        self.assertEqual(lim["y"][0], 5.0 * np.ceil((-10.0 - shift[1]) / 5.0))
        self.assertEqual(b.camera_pick_wizard_save(), (True, ""))

        data = json.loads(self.cal_path.read_text())
        self.assertFalse(data["verified"])
        self.assertEqual(data["image_size"], [1280, 720])
        self.assertEqual(data["wizard"]["scale_moves_mm"], [[30.0, 0.0], [-40.0, 0.0], [0.0, 40.0], [0.0, -10.0]])
        self.assertEqual(len(list(self.cal_path.parent.glob("camera_pick.json.bak-*"))), 1)
        cal = load_calibration(self.cal_path)
        self.assertEqual(cal.background_image.name, "camera_pick_background.jpg")
        self.assertTrue(cal.background_image.read_bytes().startswith(b"photo"))
        self.assertFalse(b.camera_pick_wizard_state()["active"])
        self.assertFalse(b._status_dict()["camera_pick_verified"])

        ok, reason = b.camera_pick_confirm_verified()
        self.assertFalse(ok)
        self.assertIn("run", reason)
        self.assertEqual(self.run_to_end()["state"], "done")  # runs are allowed while unverified
        self.assertEqual(b.camera_pick_confirm_verified(), (True, ""))
        self.assertTrue(load_calibration(self.cal_path).verified)
        self.assertTrue(b._status_dict()["camera_pick_verified"])

    def test_reference_refused_when_robot_left_the_pick_pose(self):
        b = self.backend
        self.go_to_pick()
        b.camera_pick_wizard_start()
        self.assertEqual(b.camera_pick_wizard_set_pick_pose(), (True, ""))
        pose = b.get_current_tcp_pose()
        b.get_current_tcp_pose = lambda: {"pos": [pose["pos"][0] + 2.0, *pose["pos"][1:]], "rot": pose["rot"]}
        self.assertTrue(b.camera_pick_wizard_capture_reference())
        st = self.wait_idle()
        self.assertIsNone(st["draft"]["reference"])
        self.assertIn("pick pose", st["message"])

    def test_capture_pose_refused_when_tool_tilted(self):
        b = self.backend
        b.camera_pick_wizard_start()
        b.get_current_tcp_pose = lambda: {"pos": [142.0, -708.0, 390.0], "rot": [177.0, 0.0, -107.0]}
        ok, reason = b.camera_pick_wizard_set_capture_pose()
        self.assertFalse(ok)
        self.assertIn("vertical", reason)

    def test_new_capture_pose_requires_scale_before_save(self):
        b = self.backend
        self.go_to_pick()
        b.camera_pick_wizard_start()
        ok, reason = b.camera_pick_wizard_save()
        self.assertFalse(ok)
        self.assertIn("pick", reason)
        self.assertEqual(b.camera_pick_wizard_set_pick_pose(), (True, ""))
        ok, reason = b.camera_pick_wizard_save()
        self.assertFalse(ok)
        self.assertIn("reference", reason)
        # a capture pose set "here" (simulated as the calibrated capture pose)
        cal = load_calibration(self.cal_path)
        b.get_current_tcp_pose = lambda: {"pos": cal.capture_tcp.tolist(), "rot": cal.capture_rpy.tolist()}
        b.get_current_joint = lambda: list(cal.capture_joints)
        self.assertEqual(b.camera_pick_wizard_set_capture_pose(), (True, ""))
        st = self.wait_idle()
        self.assertTrue(st["needs_scale"], st["message"])
        self.assertIsNone(st["draft"]["pick"])  # a new capture pose resets the pick and reference
        self.assertFalse(b.camera_pick_wizard_save()[0])
        self.assertTrue(self.cal_path.exists())
        self.assertEqual(list(self.cal_path.parent.glob("camera_pick.json.bak-*")), [])

    def test_scale_plan_shortens_moves_that_leave_the_view(self):
        b = self.backend
        self.go_to_pick()
        b.camera_pick_wizard_start()
        self.assertEqual(b.camera_pick_wizard_set_pick_pose(), (True, ""))
        b._camera_pick_path_check = lambda joints, deltas: type("R", (), {"ok": True, "worst_condition": 12.0,
                                                                          "reason": ""})()
        self.assertTrue(b.camera_pick_wizard_capture_reference())
        st = self.wait_idle()
        self.assertIsNotNone(st["draft"]["reference"], st["message"])
        wiz = b.camera_pick_wizard
        wiz.draft["reference"]["pixel"] = [640.0, 640.0 - 90.0 - 30.0]   # 120 px above the bottom margin...
        moves, _ = wiz.scale_plan()
        A = np.linalg.inv(CAL["mm_per_px"])
        # robot -Y moves the disc down by ~2.73 px/mm: 40 mm (109 px) still fits, robot +Y moves it up
        for (dx, dy) in moves:
            p = np.array([640.0, 520.0]) + A @ (dx, dy)
            self.assertGreaterEqual(p[1], 90.0)
            self.assertLessEqual(p[1], 720.0 - 90.0)
        wiz.draft["reference"]["pixel"] = [640.0, 720.0 - 90.0 - 15.0]     # only ~5 mm of room downwards
        moves, reason = wiz.scale_plan()
        self.assertIsNone(moves)
        self.assertIn("in view", reason)
        b._camera_pick_path_check = lambda joints, deltas: type("R", (), {"ok": False, "worst_condition": 31.0,
                                                                          "reason": "singular"})()
        wiz.draft["reference"]["pixel"] = [640.0, 360.0]
        moves, reason = wiz.scale_plan()
        self.assertIsNone(moves)                                       # reach refuses even 10 mm: nothing moves
        self.assertFalse(b.camera_pick_wizard_measure_scale())

    def test_wizard_refused_while_camera_pick_runs_and_cancel(self):
        b = self.backend
        b.camera_pick_state = {"state": "running", "step": "CAM_2_MEASURE", "reason": "", "last": None}
        ok, reason = b.camera_pick_wizard_start()
        self.assertFalse(ok)
        b.camera_pick_state = {"state": "idle", "step": "", "reason": "", "last": None}
        self.assertTrue(b.camera_pick_wizard_start()[0])
        b.camera_pick_wizard_cancel()
        self.assertFalse(b.camera_pick_wizard_state()["active"])

    def test_motion_steps_need_app_enable(self):
        b = self.backend
        self.go_to_pick()
        b.camera_pick_wizard_start()
        b.camera_pick_wizard_set_pick_pose()
        b.set_app_enabled(False)
        self.assertFalse(b.camera_pick_wizard_capture_reference())
        self.assertFalse(b.camera_pick_wizard_state()["busy"])


class SuggestedLimitsTests(unittest.TestCase):
    def test_v4_geometry_is_one_sided(self):
        """Real reach model (slow, ~15 s): the 09/12 v4 pick point is near the +X / -Y reach edge."""
        build = core_tests.CameraPickCoreTests.build
        b = build(self, (0.0, 0.0))
        t = time.time()
        lim = b.camera_pick_wizard.suggest_limits(
            capture_joints=list(CAL["capture_pose"]["joints_deg"]), capture_tcp=[142.03, -707.97, 390.03],
            pick_tcp=[177.31, -798.52, 95.0], approach_z=195.0, reference_pixel=[533.6, 286.8],
            px_per_mm=[[2.6844, 0.0226], [-0.028, -2.7587]])
        self.assertLess(time.time() - t, 60)
        self.assertLessEqual(lim["x"][1], 60.0)
        self.assertLessEqual(-lim["y"][0], 20.0)
        self.assertGreater(-lim["x"][0], 3 * lim["x"][1])  # far more room towards -X
        self.assertGreater(lim["y"][1], -lim["y"][0])


if __name__ == "__main__":
    unittest.main()
