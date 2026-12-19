"""Camera-pick calibration model (pure math, temp files only).

The numbers are the real robot tests of 2026-12-07 (capture pose 142/-708/390,
reference pixel from the concentric photo): the solver must reproduce the
poses at which the gripper was found concentric.
"""

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

from kr810_gui.camera_pick.calibration import (
    CalibrationError,
    camera_centre,
    camera_centre_shift,
    load_calibration,
    solve,
)

ROOT = Path(__file__).resolve().parents[1]

CAL = {
    "created": "2026-12-07 19:55",
    "reference_pixel": [606.5, 361.2],
    "px_per_mm_robot_move": [[2.60927, -0.06098], [-0.02996, -2.72971]],
    "mm_per_px": [[0.38315, -0.008559], [-0.004205, -0.366245]],
    "capture_pose": {"tcp_mm": [142.0, -708.0, 390.0], "rpy_deg": [179.85, 0.02, -106.99],
                     "joints_deg": [-83.411, 45.458, -7.413, 67.058, 5.582, 68.155, -163.632]},
    "pick_pose": {"tcp_mm": [142.0, -783.0, 95.0], "rpy_deg": [179.0, 0.0, -107.0]},
    "approach_z_mm": 195.0,
    "limits_mm": {"x": 120.0, "y": 25.0},
    "focus_absolute": 0,
    "background": {"image": "background.jpg", "rows": [0, 105]},
}


def write(data, directory):
    path = Path(directory) / "camera_pick.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    (Path(directory) / "background.jpg").write_bytes(b"not really a jpeg")  # loader only checks it exists
    return path


class SolveTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.cal = load_calibration(write(CAL, self.tmp.name))

    def test_solve_reproduces_robot_test_2059(self):
        s = solve(self.cal, (749.5, 321.9), None)
        np.testing.assert_allclose(s.offset_mm, [-55.1, -13.8], atol=0.05)
        # verify target = camera centre over the disc: the 07/12 verify pose shifted by s (pick unchanged)
        np.testing.assert_allclose(s.verify_tcp, [*(np.array([86.9, -721.8]) + camera_centre_shift(self.cal)), 390.0],
                                   atol=0.05)
        np.testing.assert_allclose(s.approach_tcp, [86.9, -796.8, 195.0], atol=0.05)
        np.testing.assert_allclose(s.pick_tcp, [86.9, -796.8, 95.0], atol=0.05)

    def test_solve_verify_iteration_2112(self):
        s = solve(self.cal, (609.0, 354.2), (86.9, -721.8))
        self.assertAlmostEqual(float(np.linalg.norm(s.residual_mm)), 2.75, delta=0.05)
        np.testing.assert_allclose(s.offset_mm, [-56.1, -16.4], atol=0.06)

    def test_solve_verify_pass_2114(self):
        s = solve(self.cal, (605.9, 361.2), (85.9, -724.4))
        self.assertLessEqual(float(np.linalg.norm(s.residual_mm)), 0.3)
        np.testing.assert_allclose(s.pick_tcp[:2], [86.1, -799.4], atol=0.06)

    def test_camera_centre_target(self):
        """Spec 2026-12-09 camera-centre target: same pick, verify shifted by s, r = M (c0 - p)."""
        np.testing.assert_allclose(camera_centre(self.cal), [640.0, 360.0])
        shift = camera_centre_shift(self.cal)
        np.testing.assert_allclose(shift, self.cal.mm_per_px @ (np.array([640.0, 360.0]) - [606.5, 361.2]))
        for pixel, robot in (((749.5, 321.9), None), ((609.0, 354.2), (86.9, -721.8)), ((640.0, 360.0), None)):
            s = solve(self.cal, pixel, robot)
            R = self.cal.capture_tcp[:2] if robot is None else np.array(robot)
            old_d = (R - self.cal.capture_tcp[:2]) + self.cal.mm_per_px @ (self.cal.reference_pixel - pixel)
            np.testing.assert_allclose(s.pick_tcp[:2], self.cal.pick_tcp[:2] + old_d, atol=0.01)
            np.testing.assert_allclose(s.verify_tcp[:2] - self.cal.capture_tcp[:2] - s.offset_mm, shift, atol=1e-9)
            np.testing.assert_allclose(s.from_camera_mm, self.cal.mm_per_px @ (np.array([640.0, 360.0]) - pixel))
        # disc at the camera centre: nothing left to move at the verify pose
        self.assertLess(float(np.linalg.norm(solve(self.cal, (640.0, 360.0)).from_camera_mm)), 1e-9)

    def test_verify_converges_on_the_camera_centre(self):
        """Robot at C + d + s with an exact model: the disc shows at c0 and the next d is unchanged."""
        s = solve(self.cal, (749.5, 321.9))
        R = s.verify_tcp[:2]
        true_d = s.offset_mm
        p = self.cal.reference_pixel - self.cal.px_per_mm @ (true_d - (R - self.cal.capture_tcp[:2]))
        np.testing.assert_allclose(p, camera_centre(self.cal), atol=1e-6)
        again = solve(self.cal, p, R)
        np.testing.assert_allclose(again.offset_mm, true_d, atol=1e-6)
        np.testing.assert_allclose(again.verify_tcp, s.verify_tcp, atol=1e-6)

    def test_replay_run_1532(self):
        """The 15:32 run (calibration 15:29): old targets + s, pick and final offset unchanged."""
        data = json.loads(json.dumps(CAL))
        data.update(reference_pixel=[639.3895, 346.7847],
                    px_per_mm_robot_move=[[2.652, 0.0379], [0.0422, -2.7336]],
                    mm_per_px=[[0.376995, 0.00523], [0.005816, -0.365733]])
        data["capture_pose"]["tcp_mm"] = [141.8951, -708.0702, 390.0064]
        data["pick_pose"]["tcp_mm"] = [141.895, -775.7524, 94.9849]
        data["limits_mm"] = {"x": [-200, 100], "y": [-20, 40]}
        with tempfile.TemporaryDirectory() as tmp:
            cal = load_calibration(write(data, tmp))
        shift = camera_centre_shift(cal)
        np.testing.assert_allclose(shift, [0.30, -4.83], atol=0.01)
        np.testing.assert_allclose((cal.pick_tcp[:2] - cal.capture_tcp[:2]) - shift, [-0.30, -62.85], atol=0.01)  # T
        photos = (((929.838745, 326.514038), None, [32.50, -717.17]),
                  ((634.35, 349.49), (32.50, -717.17), [34.39, -716.16]))
        for pixel, robot, old_verify in photos:
            np.testing.assert_allclose(solve(cal, pixel, robot).verify_tcp[:2], np.array(old_verify) + shift, atol=0.02)
        last = solve(cal, (639.3, 346.43), (34.39, -716.16))
        np.testing.assert_allclose(last.pick_tcp, [34.43, -783.97, 94.9849], atol=0.02)
        np.testing.assert_allclose(last.from_camera_mm, [0.33, -4.96], atol=0.02)   # what the screen showed

    def test_image_size_field(self):
        self.assertEqual(self.cal.image_size, (1280, 720))   # missing: the worker's 1280x720
        data = json.loads(json.dumps(CAL))
        data["image_size"] = [1920, 1080]
        cal = load_calibration(write(data, self.tmp.name))
        np.testing.assert_allclose(camera_centre(cal), [960.0, 540.0])
        data["image_size"] = [0, 720]
        with self.assertRaises(CalibrationError):
            load_calibration(write(data, self.tmp.name))

    def test_background_reference_fields(self):
        self.assertEqual(self.cal.background_rows, (0, 105))
        self.assertTrue(self.cal.background_image.is_absolute())
        self.assertEqual(self.cal.background_image.name, "background.jpg")

    def test_symmetric_limits_become_ranges(self):
        self.assertEqual(self.cal.limits_x, (-120.0, 120.0))
        self.assertEqual(self.cal.limits_y, (-25.0, 25.0))

    def test_asymmetric_limits(self):
        data = json.loads(json.dumps(CAL))
        data["limits_mm"] = {"x": [-150, 30], "y": [-8, 25]}
        cal = load_calibration(write(data, self.tmp.name))
        self.assertEqual((cal.limits_x, cal.limits_y), ((-150.0, 30.0), (-8.0, 25.0)))
        self.assertEqual(cal.limits_xy, (150.0, 25.0))  # widest reach per axis, for display

    def test_calibration_fields(self):
        self.assertEqual(self.cal.limits_xy, (120.0, 25.0))
        self.assertEqual(len(self.cal.capture_joints), 7)
        self.assertEqual(self.cal.approach_z, 195.0)
        np.testing.assert_allclose(self.cal.capture_rpy, [179.85, 0.02, -106.99])


class RejectTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def broken(self, mutate, field):
        data = json.loads(json.dumps(CAL))
        mutate(data)
        with self.assertRaises(CalibrationError) as ctx:
            load_calibration(write(data, self.tmp.name))
        self.assertIn(field, str(ctx.exception))

    def test_rejects_bad_files(self):
        self.broken(lambda d: d.pop("reference_pixel"), "reference_pixel")
        self.broken(lambda d: d.update(mm_per_px=[[1.0, 2.0], [2.0, 4.0]]), "mm_per_px")
        self.broken(lambda d: d.update(mm_per_px=[[0.9, 0.0], [0.0, -0.9]]), "mm_per_px")
        self.broken(lambda d: d["capture_pose"].update(joints_deg=[0, 1, 2]), "joints_deg")
        self.broken(lambda d: d["capture_pose"].update(joints_deg=[0, 1, 2, 3, 4, 5, float("nan")]), "joints_deg")
        self.broken(lambda d: d.update(limits_mm={"x": 250.0, "y": 25.0}), "limits_mm")
        self.broken(lambda d: d.update(limits_mm={"x": 120.0, "y": 41.0}), "limits_mm")
        self.broken(lambda d: d.update(limits_mm={"x": [30, -150], "y": 8}), "limits_mm")
        self.broken(lambda d: d.update(limits_mm={"x": [-250, 30], "y": 8}), "limits_mm")
        self.broken(lambda d: d.update(limits_mm={"x": [5, 30], "y": 8}), "limits_mm")
        self.broken(lambda d: d.update(approach_z_mm="high"), "approach_z_mm")
        self.broken(lambda d: d["pick_pose"].update(tcp_mm=[1.0, 2.0]), "pick_pose")
        self.broken(lambda d: d.pop("background"), "background")
        self.broken(lambda d: d.update(background={"image": "missing.jpg", "rows": [0, 105]}), "background")
        self.broken(lambda d: d.update(background={"image": "background.jpg", "rows": [100, 50]}), "background")
        self.broken(lambda d: d.update(background={"image": "background.jpg", "rows": [0, 10]}), "background")

    def test_missing_file_is_calibration_error(self):
        with self.assertRaises(CalibrationError):
            load_calibration(Path(self.tmp.name) / "nope.json")


class ImportScriptTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        data = {k: v for k, v in CAL.items() if k != "background"}  # source without a background
        self.src = Path(self.tmp.name) / "src.json"
        self.src.write_text(json.dumps(data), encoding="utf-8")
        self.photo = Path(self.tmp.name) / "photo_at_capture.jpg"
        self.photo.write_bytes(b"jpeg bytes")
        self.dest = Path(self.tmp.name) / "cfg" / "camera_pick.json"

    def run_script(self, *extra, background=True):
        bg = ["--background", str(self.photo)] if background else []
        return subprocess.run([sys.executable, str(ROOT / "scripts" / "import_camera_pick_calibration.py"),
                               str(self.src), "--dest", str(self.dest), *bg, *extra],
                              capture_output=True, text=True, timeout=60)

    def test_import_script_copies_the_background_photo(self):
        result = self.run_script()
        self.assertEqual(result.returncode, 0, result.stderr)
        installed = json.loads(self.dest.read_text(encoding="utf-8"))
        self.assertEqual(installed["background"]["image"], "camera_pick_background.jpg")
        self.assertEqual(installed["background"]["rows"], [0, 105])
        self.assertEqual((self.dest.parent / "camera_pick_background.jpg").read_bytes(), b"jpeg bytes")
        load_calibration(self.dest)

    def test_import_script_refuses_without_background(self):
        result = self.run_script(background=False)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("background", result.stderr)
        self.assertFalse(self.dest.exists())

    def test_import_script_refuses_overwrite_without_force(self):
        self.assertEqual(self.run_script().returncode, 0)
        self.assertTrue(self.dest.exists())
        again = self.run_script()
        self.assertNotEqual(again.returncode, 0)
        self.assertIn("--force", again.stderr + again.stdout)

    def test_import_script_writes_backup_with_force(self):
        self.assertEqual(self.run_script().returncode, 0)
        self.assertEqual(self.run_script("--force").returncode, 0)
        backups = list(self.dest.parent.glob("camera_pick.json.bak-*"))
        self.assertEqual(len(backups), 1)

    def test_import_script_refuses_invalid_source(self):
        self.src.write_text(json.dumps({"reference_pixel": [1, 2]}), encoding="utf-8")
        result = self.run_script()
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(self.dest.exists())


if __name__ == "__main__":
    unittest.main()
