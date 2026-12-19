"""RobotApplication.camera_pick_* gates on the offline backend (fake camera, temp files).

The fake camera renders the disc pixel from the simulated robot position and a
true disc position with the calibration itself; nothing touches the robot,
camera or broker.
"""

import json
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

from kr810_gui.camera_pick.calibration import load_calibration
from kr810_gui.runtime.mqtt_flow_config import MqttFlowConfigRepository
from kr810_gui.offline.backend import OfflineBackend
from kr810_gui.vision.worker_client import WorkerError
from tests.test_camera_pick_calibration import CAL, write
from tests.test_offline_backend import FakeGui, wait_until


class FakeCamera:
    def __init__(self, backend, cal, disc_offset):
        self.backend, self.cal = backend, cal
        self.W = cal.pick_tcp[:2] + np.asarray(disc_offset, float)
        self.calls = 0
        self.background_requests = []
        self.background = {"shift_px": [0.1, 0.0], "match": 0.96}

    def __call__(self, not_before, frames, background=None):
        self.calls += 1
        self.background_requests.append(background)
        R = np.asarray(self.backend.robot.snapshot()[1][:2], float)
        residual = (self.W - self.cal.pick_tcp[:2]) - (R - self.cal.capture_tcp[:2])
        p = self.cal.reference_pixel - self.cal.px_per_mm @ residual
        out = [{"captured_at": max(time.time(), not_before) + 0.001 * i,
                "picks": [{"x": p[0], "y": p[1], "source": "hub", "conf": 0.9, "partial": False,
                           "disc_radius_px": 84.0}]} for i in range(frames)]
        if background:
            out[frames // 2]["background"] = dict(self.background)
        return out


class CameraPickCoreTests(unittest.TestCase):
    def build(self, offset=(10.0, 0.0), *, enabled=True, calibration=CAL, measure=True, worker_factory=None):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        cal_path = write(calibration, tmp.name)
        self.backend = OfflineBackend(
            time_scale=50.0, joint_noise_deg=0.0, tcp_noise_mm=0.0,
            mqtt_flow_repository=MqttFlowConfigRepository(Path(tmp.name) / "mqtt_flow.json"),
            camera_pick_enabled=enabled, camera_pick_calibration_path=cal_path,
            camera_pick_measure=None, camera_pick_worker_factory=worker_factory)
        self.addCleanup(self.backend.shutdown)
        self.gui = FakeGui()
        self.backend.set_gui(self.gui)
        self.assertTrue(wait_until(lambda: self.backend.kord_feedback_live() and self.backend.has_fresh_state(), 5.0))
        self.camera = None
        if measure and calibration is CAL:
            self.camera = FakeCamera(self.backend, load_calibration(cal_path), offset)
            self.backend.camera_pick_measure = self.camera
        self.backend.set_app_enabled(True)
        return self.backend

    def run_to_end(self):
        self.assertTrue(self.backend.camera_pick_to_grip(), self.gui.text())
        self.assertTrue(wait_until(lambda: self.backend.camera_pick_state["state"] in ("done", "error", "aborted"), 60))
        return self.backend.camera_pick_state

    def test_to_capture_is_one_movejoint_and_nothing_else(self):
        b = self.build()
        cal = load_calibration(b.camera_pick_calibration_path)
        b.set_app_enabled(False)
        self.assertFalse(b.camera_pick_to_capture())
        self.assertIn("APP is disabled", self.gui.text())
        b.set_app_enabled(True)
        joints = []
        mj = b.motion_controller.move_joint
        b.motion_controller.move_joint = lambda t, speed, *a, **k: (joints.append((list(t), speed)), mj(t, speed, *a, **k))[1]
        self.assertTrue(b.camera_pick_to_capture(12.0), self.gui.text())
        self.assertTrue(wait_until(lambda: b._command_owner is None and b.reached(list(cal.capture_joints)), 30))
        self.assertEqual(joints, [(list(cal.capture_joints), 12.0)])
        self.assertEqual(self.camera.calls, 0)                    # no photo
        self.assertEqual(b.camera_pick_state["state"], "idle")    # not a camera run
        self.assertIn("CAPTURE POSE arrived", self.gui.text())

    def test_live_mold_overlay_mm_only_at_the_capture_height(self):
        b = self.build()
        mold_path = b.camera_calibration_path("mold")
        out = b.camera_pick_mold_overlay((600.0, 300.0))
        self.assertIsNone(out["mold_from_camera_mm"])
        self.assertIn("chưa hiệu chuẩn khuôn", out["mold_note"])
        Path(mold_path).write_text(Path(b.camera_pick_calibration_path).read_text())
        cal = load_calibration(mold_path)
        out = b.camera_pick_mold_overlay((600.0, 300.0))                      # robot at HOME: not the photo height
        self.assertIsNone(out["mold_from_camera_mm"])
        self.assertIn("độ cao/hướng chụp", out["mold_note"])
        self.assertTrue(b.camera_pick_to_capture(25.0))
        self.assertTrue(wait_until(lambda: b._command_owner is None and b.reached(list(cal.capture_joints)), 30))
        out = b.camera_pick_mold_overlay((600.0, 300.0), disc_pixel=(610.0, 300.0))
        expected = cal.mm_per_px @ (np.array([640.0, 360.0]) - [600.0, 300.0])
        np.testing.assert_allclose(out["mold_from_camera_mm"], expected, atol=1e-6)
        self.assertAlmostEqual(out["disc_gap_mm"], float(np.linalg.norm(cal.mm_per_px @ [10.0, 0.0])), places=6)

    def test_to_capture_needs_a_calibration(self):
        b = self.build(calibration={"broken": True}, measure=False)
        self.assertFalse(b.camera_pick_to_capture())
        self.assertIn("CAPTURE POSE rejected: no calibration", self.gui.text())

    def test_speeds_saved_used_and_checked_again(self):
        b = self.build((-30.0, 5.0))
        self.assertEqual(b.camera_pick_speeds(), {"joint_deg_s": 20.0, "linear_mm_s": 40.0, "descent_mm_s": 20.0})
        self.assertEqual(b.camera_pick_speeds_path.parent, b.camera_pick_calibration_path.parent)   # not ~/.config
        ok, reason = b.camera_pick_set_speeds({"joint_deg_s": 15.0, "linear_mm_s": 30.0, "descent_mm_s": 10.0})
        self.assertTrue(ok, reason)
        self.assertEqual(json.loads(b.camera_pick_speeds_path.read_text())["linear_mm_s"], 30.0)
        ok, reason = b.camera_pick_set_speeds({"joint_deg_s": 15.0, "linear_mm_s": 130.0, "descent_mm_s": 10.0})
        self.assertFalse(ok)
        self.assertEqual(b.camera_pick_speeds()["linear_mm_s"], 30.0)
        # refused before any motion: out of range, NaN, not a dict
        for bad in ({"joint_deg_s": 15.0, "linear_mm_s": 30.0, "descent_mm_s": 60.0},
                    {"joint_deg_s": float("nan"), "linear_mm_s": 30.0, "descent_mm_s": 10.0}, [15, 30, 10]):
            with self.subTest(bad=bad):
                self.assertFalse(b.camera_pick_to_grip(bad))
                self.assertEqual(self.camera.calls, 0)
        self.assertIn("ngoài phạm vi", self.gui.text())
        # the confirmed values run; changing the saved ones mid-run does not touch this run
        joint_speeds, linear_speeds = [], []
        motion = b._camera_pick_recording_motion

        def recording():
            m = motion()
            mj, ml = m.move_joint, m.move_linear
            m.move_joint = lambda t, speed, *a, **k: (joint_speeds.append(speed), mj(t, speed, *a, **k))[1]
            m.move_linear = lambda p, r, speed, *a, **k: (linear_speeds.append(speed), ml(p, r, speed, *a, **k))[1]
            return m
        b._camera_pick_recording_motion = recording
        self.assertTrue(b.camera_pick_to_grip({"joint_deg_s": 25.0, "linear_mm_s": 50.0, "descent_mm_s": 12.0}))
        b.camera_pick_set_speeds({"joint_deg_s": 5.0, "linear_mm_s": 5.0, "descent_mm_s": 5.0})
        self.assertTrue(wait_until(lambda: b.camera_pick_state["state"] in ("done", "error", "aborted"), 60))
        self.assertEqual(b.camera_pick_state["state"], "done", b.camera_pick_state)
        self.assertEqual(joint_speeds, [25.0])
        self.assertTrue(linear_speeds and all(v in (50.0, 12.0, 10.0) for v in linear_speeds), linear_speeds)
        self.assertEqual(linear_speeds[-1], 12.0)
        # a new backend reads the saved values back
        again = OfflineBackend(time_scale=50.0, camera_pick_enabled=True,
                               camera_pick_calibration_path=b.camera_pick_calibration_path,
                               mqtt_flow_repository=MqttFlowConfigRepository(
                                   b.camera_pick_calibration_path.parent / "mqtt_flow2.json"))
        self.addCleanup(again.shutdown)
        self.assertEqual(again.camera_pick_speeds(), {"joint_deg_s": 5.0, "linear_mm_s": 5.0, "descent_mm_s": 5.0})

    def test_refused_when_flag_off(self):
        b = self.build(enabled=False)
        ok, reason = b.camera_pick_available()
        self.assertFalse(ok)
        self.assertIn("KR810_CAMERA_PICK", reason)
        self.assertFalse(b.camera_pick_to_grip())

    def test_refused_when_app_disabled(self):
        b = self.build()
        b.set_app_enabled(False)
        self.assertFalse(b.camera_pick_to_grip())
        self.assertEqual(self.camera.calls, 0)

    def test_refused_with_invalid_calibration(self):
        bad = dict(CAL, reference_pixel=[1.0])
        b = self.build(calibration=bad)
        ok, reason = b.camera_pick_available()
        self.assertFalse(ok)
        self.assertIn("reference_pixel", reason)
        self.assertFalse(b.camera_pick_to_grip())

    def test_refused_when_mqtt_job_armed(self):
        b = self.build()
        self.assertTrue(b.start_mqtt_pick_place_process("export", *self.demo_points()))
        self.assertFalse(b.camera_pick_to_grip())
        self.assertEqual(self.camera.calls, 0)

    def demo_points(self):
        from kr810_gui.offline.sandbox import demo_task_kwargs
        kw = demo_task_kwargs()
        return (kw["point_a"], kw["point_b"], kw["speed"], kw["point_a_tcp"], kw["point_b_tcp"],
                kw["point_a_prime"], kw["point_b_prime"], kw["point_a_prime_tcp"], kw["point_b_prime_tcp"],
                kw["cartesian_speed_mm_s"])

    def test_refused_when_jog_active(self):
        b = self.build()
        b.jog_joint(0, 1.0)
        self.assertFalse(b.camera_pick_to_grip())
        b.stop_jog()

    def test_refused_when_far_from_home_and_capture(self):
        b = self.build()
        b.get_current_joint = lambda: [10.0, 10.0, 10.0, 100.0, 10.0, 100.0, 10.0]
        self.assertFalse(b.camera_pick_to_grip())
        self.assertIn("start pose", self.gui.text())
        self.assertEqual(self.camera.calls, 0)

    def test_refused_when_worker_not_ready(self):
        class BadClient:
            alive = False

            def start(self, timeout=0):
                raise WorkerError("camera 'C920' not found (have: /dev/video2 = laptop)")

            def stop(self):
                pass
        b = self.build(measure=False, worker_factory=lambda cal: BadClient())
        b.start_camera_pick_worker(block=True)
        ok, reason = b.camera_pick_available()
        self.assertFalse(ok)
        self.assertIn("C920", reason)
        self.assertFalse(b.camera_pick_to_grip())

    def test_abort_epoch_refuses_late_start(self):
        b = self.build()
        original = b._start_task_thread

        def abort_then_start(worker, name, **kw):
            b.request_abort()
            return original(worker, name, **kw)
        b._start_task_thread = abort_then_start
        self.assertFalse(b.camera_pick_to_grip())
        self.assertEqual(self.camera.calls, 0)

    def test_offline_run_reaches_the_pick(self):
        b = self.build((-55.9, -16.4))
        state = self.run_to_end()
        self.assertEqual(state["state"], "done", state)
        pos = np.asarray(b.get_current_tcp_pose()["pos"])
        np.testing.assert_allclose(pos[:2], self.camera.W, atol=0.5)
        self.assertAlmostEqual(pos[2], 95.0, delta=0.5)
        self.assertLessEqual(state["last"]["residual_mm"], 1.0)
        self.assertIn("camera_pick_state", b._status_dict())

    def test_offline_limit_stops_at_capture_pose(self):
        b = self.build((130.0, 0.0))
        state = self.run_to_end()
        self.assertEqual((state["state"], state["step"]), ("error", "CAM_3_LIMITS"))
        pos = np.asarray(b.get_current_tcp_pose()["pos"])
        np.testing.assert_allclose(pos, CAL["capture_pose"]["tcp_mm"], atol=0.5)

    def test_preview_and_overlay_helpers(self):
        b = self.build()
        overlay = b.camera_pick_overlay()
        np.testing.assert_allclose(overlay["reference_pixel"], CAL["reference_pixel"])
        np.testing.assert_allclose(overlay["px_per_mm"], np.linalg.inv(CAL["mm_per_px"]), rtol=1e-6)
        self.assertIsNone(b.camera_pick_preview_path())  # injected camera: no live preview
        b.camera_pick_set_preview(True)  # no worker: harmless no-op

    def test_live_overlay_only_shows_mm_at_the_capture_height_and_orientation(self):
        b = self.build()
        cal = load_calibration(b.camera_pick_calibration_path)
        here = {"pos": [cal.capture_tcp[0] - 20.0, cal.capture_tcp[1] + 5.0, cal.capture_tcp[2]],
                "rot": cal.capture_rpy.tolist()}
        b.get_current_tcp_pose = lambda: here
        o = b.camera_pick_overlay((700.0, 340.0), live=True)
        self.assertIsNone(o.get("pose_note"))
        np.testing.assert_allclose(o["disc_from_camera_mm"], cal.mm_per_px @ (np.array([640.0, 360.0]) - [700.0, 340.0]))
        # the pick point uses where the robot really is (verify-pose formula), not the capture XY
        expected = cal.pick_tcp[:2] + (np.array(here["pos"][:2]) - cal.capture_tcp[:2]) \
            + cal.mm_per_px @ (cal.reference_pixel - [700.0, 340.0])
        np.testing.assert_allclose(o["pick_tcp"][:2], expected, atol=1e-6)
        for pose in ({"pos": [*here["pos"][:2], cal.capture_tcp[2] + 30.0], "rot": here["rot"]},   # lower / higher
                     {"pos": here["pos"], "rot": (cal.capture_rpy + [0.0, 0.0, 2.0]).tolist()},     # turned tool
                     None):                                                                       # no pose
            with self.subTest(pose=pose):
                b.get_current_tcp_pose = lambda pose=pose: pose
                o = b.camera_pick_overlay((700.0, 340.0), live=True)
                self.assertTrue(o["pose_note"])
                np.testing.assert_allclose(o["disc"], [700.0, 340.0])
                self.assertIsNone(o["disc_from_camera_mm"])
                self.assertIsNone(o["pick_tcp"])
        self.assertIsNone(b.camera_pick_preview_pick())   # injected camera: no worker, no preview detection

    def test_overlay_none_with_invalid_calibration(self):
        b = self.build(calibration=dict(CAL, reference_pixel=[1.0]))
        self.assertIsNone(b.camera_pick_overlay())

    def test_worker_restart_stops_the_old_worker_first(self):
        log = []

        class Client:
            def __init__(self, n):
                self.n, self.alive = n, False

            def start(self, timeout=0):
                log.append(("start", self.n))
                self.alive = True
                return {"model": "fake", "camera": "fake"}

            def stop(self):
                log.append(("stop", self.n))
                self.alive = False
        made = []
        b = self.build(measure=False, worker_factory=lambda cal: made.append(Client(len(made))) or made[-1])
        b.start_camera_pick_worker(block=True)
        b.start_camera_pick_worker(block=True)
        self.assertEqual(log, [("start", 0), ("stop", 0), ("start", 1)])

    def test_worker_restart_refused_while_running(self):
        b = self.build()
        b.camera_pick_state = {"state": "running", "step": "CAM_2_MEASURE", "reason": "", "last": None}
        b.camera_pick_measure = None
        b.start_camera_pick_worker(block=True)
        self.assertIn("running", self.gui.text())

    def test_background_reference_sent_at_capture_only(self):
        self.build((20.0, 0.0))
        state = self.run_to_end()
        self.assertEqual(state["state"], "done", state)
        first = self.camera.background_requests[0]
        self.assertEqual(Path(first["image"]).name, "background.jpg")
        self.assertEqual(list(first["rows"]), [0, 105])
        self.assertTrue(all(r is None for r in self.camera.background_requests[1:]))

    def test_offline_background_mismatch_stops_at_capture_pose(self):
        b = self.build((20.0, 0.0))
        self.camera.background = {"shift_px": [286.4, -14.3], "match": 0.25}  # the 09/12 morning view
        state = self.run_to_end()
        self.assertEqual((state["state"], state["step"]), ("error", "CAM_2_MEASURE"))
        self.assertIn("background", state["reason"])
        pos = np.asarray(b.get_current_tcp_pose()["pos"])
        np.testing.assert_allclose(pos, CAL["capture_pose"]["tcp_mm"], atol=0.5)


if __name__ == "__main__":
    unittest.main()
