"""Tab "Camera gắp" (Qt offscreen, recording fake backend; no robot, no camera)."""

import inspect
import unittest
from unittest.mock import patch

from PySide6.QtWidgets import QApplication, QMessageBox

from kr810_gui.ui import main_window
from kr810_gui.ui.camera_pick_panel import CameraPickPanel


class FakeRos:
    camera_pick_enabled = True

    def __init__(self, available=(True, "")):
        self.available = available
        self.started = 0
        self.worker_starts = 0
        self.preview = []
        self.calls = []

    def camera_pick_available(self):
        return self.available

    def camera_pick_to_grip(self, speeds=None):
        self.started += 1
        self.run_speeds = speeds
        return True

    speeds = None
    speed_sets = None

    def camera_pick_to_capture(self, speed=None, target="disc"):
        self.calls.append(("to_capture", speed, target))
        return True

    def camera_pick_speeds(self):
        if self.speeds is None:
            self.speeds = {"joint_deg_s": 20.0, "linear_mm_s": 40.0, "descent_mm_s": 20.0}
        return dict(self.speeds)

    def camera_pick_set_speeds(self, speeds):
        if self.speed_sets is None:
            self.speed_sets = []
        self.speed_sets.append(dict(speeds))
        self.speeds = dict(speeds)
        return True, ""

    def camera_pick_worker_info(self):
        return {"state": "ready", "detail": "GPU · C920"}

    def start_camera_pick_worker(self, block=False):
        self.worker_starts += 1

    def camera_pick_set_preview(self, on):
        self.preview.append(bool(on))

    def camera_pick_preview_path(self):
        return self.preview_path

    overlay_calls = None
    preview_pick = None
    preview_path = None

    def camera_pick_overlay(self, disc_pixel=None, live=False):
        if self.overlay_calls is not None:
            self.overlay_calls.append((disc_pixel, live))
        return None

    def camera_pick_preview_pick(self):
        return self.preview_pick

    # calibration check (records calls)
    check_calls = None
    history = {"rows": [], "state": ""}

    def _check(self, name, *args):
        if self.check_calls is None:
            self.check_calls = []
        self.check_calls.append((name, *args))
        return True, ""

    def calibration_check_on_site(self, target="disc"):
        return self._check("on_site", target)

    def calibration_check_scale_plan(self, target="disc"):
        return {"moves": [(20.0, 0.0), (0.0, 20.0)], "reason": ""}

    def calibration_check_scale(self, target="disc"):
        return self._check("scale", target)

    def calibration_check_repeat(self, target="disc", speed=None):
        return self._check("repeat", target, speed)

    def camera_calibration_history(self, target="disc"):
        return self.history

    history_reads = ()

    def camera_calibration_history_refresh(self, target="disc"):
        self.history_reads = (*self.history_reads, target)
        return True

    def camera_combined_start(self):
        return self._check("combined_start")

    def camera_combined_set_pick_pose(self):
        return self._check("combined_pick")

    def camera_combined_capture_reference(self):
        return bool(self._check("combined_reference"))

    def camera_combined_scale_plan(self):
        return {"moves": [(40.0, 0.0), (-40.0, 0.0), (0.0, 30.0), (0.0, -30.0)], "reason": "", "duration_s": 30.0}

    def camera_combined_measure_scale(self):
        return bool(self._check("combined_scale"))

    def camera_combined_capture_empty_mold(self):
        return bool(self._check("combined_empty"))

    def camera_combined_save(self):
        return self._check("combined_save")

    def camera_combined_cancel(self):
        return self._check("combined_cancel")

    def gripper_close(self):
        return bool(self._check("gripper_close"))

    def gripper_open(self):
        return bool(self._check("gripper_open"))

    preview_place = None
    mold_calls = None

    def camera_pick_preview_place(self):
        return self.preview_place

    def camera_pick_mold_overlay(self, mold, disc=None):
        if self.mold_calls is None:
            self.mold_calls = []
        self.mold_calls.append((tuple(mold), disc))
        return {"mold": list(mold), "mold_from_camera_mm": [37.3, 0.1], "mold_note": None, "disc_gap_mm": None}

    # wizard (records calls)
    def _call(self, name, result=(True, "")):
        self.calls.append(name)
        return result

    def camera_pick_wizard_start(self):
        return self._call("start")

    def camera_pick_wizard_cancel(self):
        return self._call("cancel")

    def camera_pick_wizard_set_capture_pose(self):
        return self._call("capture_pose")

    def camera_pick_wizard_set_pick_pose(self):
        return self._call("pick_pose")

    scale_plan = {"moves": [(40.0, 0.0), (-30.0, 0.0), (0.0, 40.0), (0.0, -20.0)], "reason": "", "duration_s": 44.0}

    def camera_pick_wizard_scale_plan(self):
        return dict(self.scale_plan)

    def camera_pick_wizard_capture_reference(self):
        return self._call("reference", True)

    def camera_pick_wizard_measure_scale(self):
        return self._call("scale", True)

    def camera_pick_wizard_save(self, limits=None):
        return self._call("save")

    def camera_pick_confirm_verified(self):
        return self._call("confirm")


IDLE = {"app_enabled": True, "motion_busy": False, "command_owner": None, "camera_pick_state": "idle",
        "camera_pick_step": "", "camera_pick_reason": "", "camera_pick_last": None}


class PanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def make(self, ros=None):
        self.ros = ros or FakeRos()
        panel = CameraPickPanel(self.ros)
        self.addCleanup(panel.widget.deleteLater)
        return panel

    def test_button_disabled_with_reason(self):
        panel = self.make(FakeRos(available=(False, "vision worker error: camera 'C920' not found")))
        panel.render(IDLE)
        self.assertFalse(panel.run_button.isEnabled())
        self.assertIn("C920", panel.reason_label.text())

    def test_button_enabled_only_when_idle_and_enabled(self):
        panel = self.make()
        panel.render(IDLE)
        self.assertTrue(panel.run_button.isEnabled())
        for change in ({"app_enabled": False}, {"motion_busy": True}, {"command_owner": "task"}):
            with self.subTest(change=change):
                panel.render({**IDLE, **change})
                self.assertFalse(panel.run_button.isEnabled())

    def test_capture_pose_button_asks_then_moves_only_there(self):
        panel = self.make()
        panel.render(IDLE)
        self.assertTrue(panel.capture_button.isEnabled())
        with patch.object(QMessageBox, "question", return_value=QMessageBox.No):
            panel.capture_button.click()
        self.assertEqual(self.ros.calls, [])
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes) as ask:
            panel.capture_button.click()
        self.assertEqual(self.ros.calls, [("to_capture", 20.0, "disc")])
        self.assertEqual(self.ros.started, 0)                   # never the camera run
        self.assertIn("nâng lên trước", ask.call_args[0][2])
        for change in ({"app_enabled": False}, {"motion_busy": True}, {"camera_pick_state": "running"}):
            with self.subTest(change=change):
                panel.render({**IDLE, **change})
                self.assertFalse(panel.capture_button.isEnabled())

    def test_confirm_no_does_not_start(self):
        panel = self.make()
        panel.render(IDLE)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.No):
            panel.confirm_and_run()
        self.assertEqual(self.ros.started, 0)

    def test_confirm_yes_starts_once(self):
        panel = self.make()
        panel.render(IDLE)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes) as ask:
            panel.confirm_and_run()
        self.assertEqual(self.ros.started, 1)
        text = ask.call_args[0][2]
        self.assertIn("gripper", text)
        self.assertIn("DỪNG", text)

    def test_run_dialog_shows_and_passes_the_speeds_in_the_boxes(self):
        self.ros = FakeRos()
        self.ros.speeds = {"joint_deg_s": 12.0, "linear_mm_s": 25.0, "descent_mm_s": 8.0}   # saved values
        panel = self.make(self.ros)
        self.assertEqual(panel.current_speeds(), self.ros.speeds)
        panel.speed_boxes["linear_mm_s"].setValue(20.0)
        panel.speed_boxes["descent_mm_s"].setValue(10.0)
        self.assertEqual(self.ros.speed_sets[-1], {"joint_deg_s": 12.0, "linear_mm_s": 20.0, "descent_mm_s": 10.0})
        panel.render(IDLE)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes) as ask:
            panel.confirm_and_run()
        text = ask.call_args[0][2]
        self.assertIn("(12°/s)", text)
        self.assertIn("đo (20 mm/s)", text)
        self.assertIn("điểm gắp (10 mm/s)", text)
        self.assertIn("điểm gắp (10 mm/s)", text)
        self.assertEqual(self.ros.run_speeds, {"joint_deg_s": 12.0, "linear_mm_s": 20.0, "descent_mm_s": 10.0})

    def test_speed_boxes_ranges_and_lock_while_running(self):
        panel = self.make()
        ranges = {k: (b.minimum(), b.maximum()) for k, b in panel.speed_boxes.items()}
        self.assertEqual(ranges, {"joint_deg_s": (1.0, 30.0), "linear_mm_s": (1.0, 100.0), "descent_mm_s": (1.0, 50.0)})
        panel.render(IDLE)
        self.assertTrue(all(b.isEnabled() for b in panel.speed_boxes.values()))
        for state in ("starting", "running"):
            panel.render({**IDLE, "camera_pick_state": state})
            self.assertFalse(any(b.isEnabled() for b in panel.speed_boxes.values()), state)
        panel.render({**IDLE, "camera_pick_state": "done"})
        self.assertTrue(all(b.isEnabled() for b in panel.speed_boxes.values()))

    def test_steps_and_last_measurement_rendered(self):
        panel = self.make()
        panel.render({**IDLE, "camera_pick_state": "running", "camera_pick_step": "CAM_4_VERIFY_2",
                      "camera_pick_last": {"offset_mm": [-55.9, -16.4], "residual_mm": 0.24,
                                           "pick_tcp": [86.1, -799.4, 95.0]}})
        self.assertEqual(panel.step_text.text(), "4/6  Căn tâm camera")
        colors = [seg.styleSheet().split(";")[0] for seg in panel.step_bar]
        self.assertEqual(len(set(colors[:3])), 1)   # done
        self.assertNotIn(colors[3], colors[:3])     # running
        self.assertEqual(len(set(colors[4:])), 1)   # still to do
        self.assertNotIn(colors[4], colors[:4])
        self.assertIn("-55.9", panel.result_label.text())
        self.assertIn("0.24", panel.result_label.text())
        panel.render({**IDLE, "camera_pick_state": "error", "camera_pick_step": "CAM_3_LIMITS",
                      "camera_pick_reason": "outside the limits"})
        self.assertEqual(panel.step_text.text(), "DỪNG ở 3/6  Kiểm tra giới hạn")
        self.assertIn("outside the limits", panel.result_label.text())

    def test_worker_restart_button(self):
        panel = self.make()
        panel.restart_button.click()
        self.assertEqual(self.ros.worker_starts, 1)

    def wizard(self, **draft):
        base = {"capture": {"tcp": [142.0, -708.0, 390.0]}, "pick": None, "reference": None, "scale": None}
        base.update(draft)
        return {"active": True, "busy": False, "message": "", "needs_scale": False, "draft": base,
                "suggested_limits": None, "limits_state": "",
                "comparison": {"current": {"reference_pixel": [533.6, 286.8], "pick_tcp": [177.3, -798.5, 95.0],
                                           "capture_tcp": [142.0, -708.0, 390.0],
                                           "px_per_mm": [[2.68, 0.02], [-0.03, -2.76]],
                                           "limits": {"x": [-150, 30], "y": [-8, 25]}},
                               "new": {"reference_pixel": None, "pick_tcp": None, "capture_tcp": [142.0, -708.0, 390.0],
                                       "px_per_mm": None, "limits": None}}}

    def test_wizard_buttons_follow_the_steps(self):
        panel = self.make()
        panel.render({**IDLE, "camera_pick_wizard": {"active": False, "busy": False, "draft": {}}})
        self.assertTrue(panel.wizard_start_button.isEnabled())
        self.assertFalse(panel.wizard_buttons["reference"].isEnabled())
        panel.render({**IDLE, "camera_pick_wizard": self.wizard()})
        self.assertFalse(panel.wizard_start_button.isEnabled())
        self.assertTrue(panel.wizard_buttons["pick"].isEnabled())
        self.assertFalse(panel.wizard_buttons["reference"].isEnabled())
        self.assertFalse(panel.wizard_buttons["save"].isEnabled())
        panel.render({**IDLE, "camera_pick_wizard": self.wizard(pick={"tcp": [1, 2, 3]})})
        self.assertTrue(panel.wizard_buttons["reference"].isEnabled())
        self.assertFalse(panel.wizard_buttons["scale"].isEnabled())
        ref = {"pixel": [533.0, 287.0], "spread_mm": 0.1}
        w = self.wizard(pick={"tcp": [1, 2, 3]}, reference=ref, scale={"px_per_mm": [[2.7, 0], [0, -2.7]]})
        w["suggested_limits"] = {"x": [-150.0, 30.0], "y": [-5.0, 25.0]}
        panel.render({**IDLE, "camera_pick_wizard": w})
        self.assertTrue(panel.wizard_buttons["scale"].isEnabled())
        self.assertTrue(panel.wizard_buttons["save"].isEnabled())
        self.assertIn("533.6", panel.review_label.text())  # old value in the review table
        w["needs_scale"] = True
        panel.render({**IDLE, "camera_pick_wizard": w})
        self.assertFalse(panel.wizard_buttons["save"].isEnabled())
        w["needs_scale"], w["busy"] = False, True
        panel.render({**IDLE, "camera_pick_wizard": w})
        self.assertFalse(any(b.isEnabled() for b in panel.wizard_buttons.values()))
        panel.render({**IDLE, "app_enabled": False, "camera_pick_wizard": self.wizard(pick={"tcp": [1, 2, 3]})})
        self.assertFalse(panel.wizard_buttons["reference"].isEnabled())

    def test_wizard_motion_steps_ask_first(self):
        panel = self.make()
        for key in ("reference", "scale", "save"):
            with self.subTest(key=key):
                with patch.object(QMessageBox, "question", return_value=QMessageBox.No):
                    panel.wizard_action(key)
                self.assertNotIn(key, self.ros.calls)
                with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes) as ask:
                    panel.wizard_action(key)
                self.assertIn(key, self.ros.calls)
                if key != "save":
                    self.assertIn("Chạy?", ask.call_args[0][2])
        panel.wizard_action("pick")  # no motion: no dialog
        self.assertIn("pick_pose", self.ros.calls)

    def test_live_preview_draws_the_smoothed_disc(self):
        import tempfile
        import time as _time
        from PySide6.QtGui import QColor, QImage
        panel = self.make()
        frames = []
        panel.on_frame = frames.append
        self.ros.overlay_calls = []
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        now = _time.time()

        def frame(i, pick):
            path = f"{tmp.name}/preview_{i}.jpg"
            img = QImage(64, 36, QImage.Format_RGB32)
            img.fill(QColor(0, 0, 0))
            img.save(path)
            self.ros.preview_path, self.ros.preview_pick = path, pick
            panel.preview_tick()

        frame(0, {"x": 700.0, "y": 340.0, "captured_at": now})
        frame(1, {"x": 702.0, "y": 341.0, "captured_at": now})
        frame(2, {"x": 701.0, "y": 346.0, "captured_at": now})      # 5 px jump: restarts the median
        frame(3, {"x": 703.0, "y": 346.0, "captured_at": now})
        frame(4, {"x": 702.0, "y": 346.4, "captured_at": now})
        frame(5, {"x": 702.0, "y": 346.4, "captured_at": now - 5.0})  # stale (e.g. during a measurement)
        frame(6, None)
        self.assertEqual(len(frames), 7)
        calls = self.ros.overlay_calls
        self.assertEqual(calls[0], ((700.0, 340.0), True))
        self.assertEqual(calls[1], ((701.0, 340.5), True))
        self.assertEqual(calls[2], ((701.0, 346.0), True))
        self.assertEqual(calls[4], ((702.0, 346.0), True))           # median of the last 3
        self.assertEqual(calls[5], (None, False))
        self.assertEqual(calls[6], (None, False))

    def test_live_preview_draws_the_mold(self):
        import tempfile
        import time as _time
        from PySide6.QtGui import QColor, QImage
        panel = self.make()
        frames = []
        panel.on_frame = frames.append
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        for i, place in enumerate(({"x": 640.0, "y": 360.0, "cup_radius_px": 98.0, "captured_at": _time.time()}, None)):
            path = f"{tmp.name}/preview_{i}.jpg"
            img = QImage(1280, 720, QImage.Format_RGB32)
            img.fill(QColor(0, 0, 0))
            img.save(path)
            self.ros.preview_path, self.ros.preview_place = path, place
            panel.preview_tick()
        self.assertEqual(self.ros.mold_calls, [((640.0, 360.0), None)])       # only while a mold is seen
        ring = frames[0].pixelColor(640 + 98, 360)
        self.assertGreater(ring.blue(), 150)                                   # cyan circle on the mouth
        self.assertGreater(ring.green(), 150)
        self.assertEqual(frames[1].pixelColor(640 + 98, 360).blue(), 0)

    def test_calibration_check_buttons_ask_before_moving(self):
        panel = self.make()
        status = {"app_enabled": True, "command_owner": None, "camera_pick_state": "idle"}
        panel.render(status)
        panel.render(status)
        self.assertEqual(self.ros.history_reads, ("disc",))                  # read once when first shown
        check = panel.check_panel
        check.buttons["on_site"].click()                                   # no motion: no question
        self.assertEqual(self.ros.check_calls, [("on_site", "disc")])
        with patch.object(QMessageBox, "question", return_value=QMessageBox.No) as asked:
            check.buttons["scale"].click()
            check.buttons["repeat"].click()
        self.assertEqual(asked.call_count, 2)
        self.assertEqual(len(self.ros.check_calls), 1)                      # "No" moves nothing
        check._target = lambda: "mold"
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            check.buttons["scale"].click()
            check.buttons["repeat"].click()
        self.assertEqual(self.ros.check_calls[1], ("scale", "mold"))
        self.assertEqual(self.ros.check_calls[2][:2], ("repeat", "mold"))
        panel.render(dict(status, calibration_check={"busy": True}))
        self.assertFalse(check.buttons["scale"].isEnabled())

    def test_check_results_history_and_method(self):
        import tempfile
        from PySide6.QtGui import QColor, QImage
        panel = self.make()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        paths = []
        for i, colour in enumerate((QColor(200, 200, 200), QColor(90, 90, 90))):
            img = QImage(1280, 720, QImage.Format_RGB32)
            img.fill(colour)
            paths.append(f"{tmp.name}/p{i}.jpg")
            img.save(paths[-1])
        self.ros.history = {"state": "ok", "rows": [
            {"created": "2026-12-14 19:21:39 (in-app wizard)", "reference_pixel": [491.7, 311.2],
             "px_per_mm": [[2.65, 0], [0, -2.70]], "mm_per_px": [[0.377, 0], [0, -0.370]], "verified": True,
             "residual_px": 0.25, "current": False, "rows": [0, 105], "pick_tcp": [1, 2, 3], "source": "bak",
             "vs_current": {"shift_px": [9.0, 1.0], "match": 0.8}},
            {"created": "2026-12-14 20:34:57 (in-app wizard)", "reference_pixel": [542.2, 355.7],
             "px_per_mm": [[2.67, 0], [0, -2.697]], "mm_per_px": [[0.3745, 0], [0, -0.3708]], "verified": False,
             "residual_px": 0.43, "current": True, "rows": [0, 105], "pick_tcp": [142.0, -783.0, 100.75],
             "source": "live", "vs_current": {"shift_px": [0.0, 0.0], "match": 1.0}}]}
        result = {"passed": False, "summary": "TRƯỢT: nền lệch 4.0 px", "at": "t1", "target": "disc",
                  "calibration_photo": paths[0], "photos": [paths[1]], "rows": [0, 105],
                  "background": {"shift_px": [4.0, 0.0], "shift": 1.5, "match": 0.9, "ok": False}}
        panel.render({"app_enabled": True, "calibration_check": {"results": {"disc": {"on_site": result}}}})
        check = panel.check_panel
        self.assertIn("TRƯỢT", check.result_labels["on_site"].text())
        self.assertEqual(check.result_chips["on_site"].property("state"), "bad")
        self.assertIn("lệch 1.50 mm", check.compare_label.text())
        strip = check.strip.pixmap().toImage()
        self.assertEqual(strip.width(), check.strip.width())                # fitted to the card (no fixed 340)
        px = strip.pixelColor(10, 5)
        self.assertGreater(px.red(), px.green())                             # calibration brighter: red wins
        self.assertTrue(check.full_button.isEnabled())
        self.assertEqual(check.table.rowCount(), 2)
        self.assertTrue(check.table.item(0, 0).text().endswith("●"))         # current first
        self.assertEqual(self.ros.history_reads, ())                         # history already read: no re-read
        self.assertEqual(check.table.item(1, 4).text(), "3.39 mm")     # with the current calibration's M
        self.assertEqual(check.table.item(0, 0).text(), "12-14 20:34 ●")
        self.assertIn("542.2, 355.7", check.method_label.text())
        self.assertIn("N = (142.0, -783.0, 100.8)", check.method_label.text())

    def test_one_pass_card_steps_follow_the_draft_and_ask_before_moving(self):
        panel = self.make()
        card = panel.combined_card
        base = {"app_enabled": True, "command_owner": None, "camera_pick_state": "idle", "cell": {"holding": False}}
        panel.render(base)
        self.assertTrue(card.start_button.isEnabled())
        self.assertFalse(card.steps.isVisible() and card.steps.isVisibleTo(panel.widget))
        draft = {"pick": None, "reference": None, "mold_occupied": None, "mold_reference": None,
                 "scale": {"measured": False}, "mold_scale": None, "at_capture": False}
        w = {"active": True, "busy": False, "message": "bắt đầu", "draft": draft, "suggested_limits": {}}
        panel.render(dict(base, camera_combined_wizard=w))
        enabled = {k for k, b in card.buttons.items() if b.isEnabled()}
        self.assertEqual(enabled, {"close", "pick", "cancel"})
        with patch.object(QMessageBox, "question", return_value=QMessageBox.No) as asked:
            card.buttons["close"].click()
        self.assertEqual(asked.call_count, 1)
        draft["pick"] = {"tcp": [142.0, -783.0, 95.0]}
        panel.render(dict(base, camera_combined_wizard=w, cell={"holding": True}))
        self.assertFalse(card.buttons["reference"].isEnabled())                 # still holding: open first
        self.assertTrue(card.buttons["open"].isEnabled())
        panel.render(dict(base, camera_combined_wizard=w))
        self.assertTrue(card.buttons["reference"].isEnabled())
        with patch.object(QMessageBox, "question", return_value=QMessageBox.No) as asked:
            for key in ("open", "reference"):
                card.buttons[key].click()
        self.assertEqual(asked.call_count, 2)
        self.assertIsNone(self.ros.check_calls)                                 # "No" does nothing
        card.buttons["pick"].click()                                            # no motion: no question
        self.assertEqual(self.ros.check_calls, [("combined_pick",)])
        draft.update(reference={"pixel": [542.0, 356.0]}, mold_occupied={"pixel": [550.0, 359.0]}, at_capture=True,
                     scale={"measured": True, "scales_mm_per_px": [0.37, 0.37], "residual_px": 0.3},
                     mold_scale={"measured": True, "scales_mm_per_px": [0.41, 0.41], "residual_px": 0.2},
                     mold_reference={"pixel": [549.6, 358.9]})
        w["suggested_limits"] = {"disc": {"x": [-30, 30]}, "mold": {"x": [-30, 30]}}
        panel.render(dict(base, camera_combined_wizard=w))
        self.assertTrue(card.buttons["save"].isEnabled())
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes) as asked:
            card.buttons["scale"].click()
            card.buttons["save"].click()
        self.assertIn("+40 X / +0 Y", asked.call_args_list[0][0][2])
        self.assertEqual(self.ros.check_calls[1:], [("combined_scale",), ("combined_save",)])
        self.assertIn("khuôn rỗng: [549.6, 358.9]".lower(), card.summary.text().lower())

    def test_separate_wizard_is_collapsed_unless_open(self):
        panel = self.make()
        panel.render({"app_enabled": True})
        self.assertFalse(panel.separate_body.isVisibleTo(panel.widget))
        panel.render({"app_enabled": True, "camera_pick_wizard": {"active": True, "draft": {}}})
        self.assertTrue(panel.separate_body.isVisibleTo(panel.widget))

    def test_scale_dialog_shows_the_planned_moves(self):
        panel = self.make()
        with patch.object(QMessageBox, "question", return_value=QMessageBox.No) as ask:
            panel.wizard_action("scale")
        text = ask.call_args[0][2]
        self.assertIn("+40 X, -30 X, +40 Y, -20 Y mm", text)
        self.assertIn("~44 s", text)
        self.ros.scale_plan = {"moves": None, "reason": "no scale move toward -Y", "duration_s": None}
        with patch.object(QMessageBox, "question") as ask:
            panel.wizard_action("scale")
        ask.assert_not_called()                      # nothing to confirm: refused before any motion
        self.assertNotIn("scale", self.ros.calls)
        self.assertIn("no scale move toward -Y", panel.wizard_label.text())

    def test_unverified_run_button_and_confirm(self):
        panel = self.make()
        panel.render({**IDLE, "camera_pick_verified": False})
        self.assertIn("CHƯA KIỂM CHỨNG", panel.run_button.text())
        self.assertFalse(panel.verify_button.isEnabled())
        panel.render({**IDLE, "camera_pick_verified": False, "camera_pick_state": "done"})
        self.assertTrue(panel.verify_button.isEnabled())
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            panel.confirm_verified()
        self.assertIn("confirm", self.ros.calls)
        panel.render({**IDLE, "camera_pick_verified": True, "camera_pick_state": "done"})
        self.assertNotIn("CHƯA", panel.run_button.text())
        self.assertFalse(panel.verify_button.isVisible() and panel.verify_button.isEnabled())

    def test_overlay_robot_axes_cross_the_whole_image(self):
        import numpy as np
        from PySide6.QtGui import QColor, QImage
        from kr810_gui.camera_pick.overlay import axes_tilt_deg, axis_segment
        from kr810_gui.ui.camera_pick_panel import draw_overlay
        A = np.array([[2.6844, 0.0226], [-0.0280, -2.7587]])
        c, x_dir, y_dir = np.array([640.0, 360.0]), -A[:, 0], -A[:, 1]
        disc, rel = np.array([735.0, 352.0]), [-35.4, 2.9]   # whole pixels: crisp anti-aliased ring
        overlay = {"camera_centre": c.tolist(), "gripper_axis": [633.1, 564.0], "reference": [905.6, 330.5],
                   "x_dir": x_dir.tolist(), "y_dir": y_dir.tolist(), "fixed_move_mm": [-100.8, -83.6],
                   "x_axis": axis_segment(c, x_dir, (1280, 720)).tolist(),
                   "y_axis": axis_segment(c, y_dir, (1280, 720)).tolist(),
                   "axes_tilt_deg": list(axes_tilt_deg(x_dir, y_dir)),
                   "gripper_from_camera_mm": [2.6, 73.9], "disc": disc.tolist(), "disc_from_camera_mm": rel,
                   "disc_on_x": (c + rel[0] * x_dir).tolist(), "disc_on_y": (c + rel[1] * y_dir).tolist(),
                   "offset_mm": [63.1, 7.4], "pick_tcp": [104.3, -784.2, 95.0], "verified": False}
        image = QImage(1280, 720, QImage.Format_RGB32)
        image.fill(QColor(0, 0, 0))
        draw_overlay(image, overlay)
        px = lambda p: QColor(image.pixel(int(round(p[0])), int(round(p[1]))))  # noqa: E731
        for k in (-200.0, 150.0):          # the X line runs far past the old 40 mm arrow, both ways
            col = px(c + x_dir * k)
            self.assertGreater(col.red(), 200, k)
            self.assertLess(col.green(), 120, k)
        col = px(c + y_dir * 120.0)        # the Y line reaches the bottom of the image
        self.assertGreater(col.green(), 200)
        self.assertLess(col.red(), 120)
        mid = (c + disc) / 2.0 + [0.0, 6.0]   # no line from the camera centre to the disc any more
        self.assertEqual(px(mid).rgb() & 0xFFFFFF, 0)
        for p in ((633.1, 564.0), (905.6, 330.5)):  # no gripper marker, no reference marker
            self.assertEqual(px(p).rgb() & 0xFFFFFF, 0, p)
        ring = px(disc + [5.0, 0.0])                 # small disc marker (radius 5 px)
        self.assertGreater(ring.red(), 200)
        self.assertGreater(ring.blue(), 200)
        self.assertEqual(px(disc + [10.0, 0.0]).rgb() & 0xFFFFFF, 0)   # no larger ring around it

    def test_main_window_tab_only_when_enabled(self):
        source = inspect.getsource(main_window.RobotGUI)
        self.assertIn("CameraPickPanel(self.ros", source)
        self.assertIn('getattr(self.ros, "camera_pick_enabled", False)', source)
        self.assertIn("self.camera_pick_panel.render(status)", source)


if __name__ == "__main__":
    unittest.main()
