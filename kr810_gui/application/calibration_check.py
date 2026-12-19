"""Calibration check (spec 2026-12-16 §5.4): three checks that never write a calibration.

    on_site  no motion: robot standing at the capture pose; 15 frames with the background check
    scale    confirmed motion: +20 X / +20 Y at the capture Z; measured shift vs the calibration's A
    repeat   confirmed motion: 5 x HOME -> capture pose; background and TCP spread -> where a shift comes from

Each finished check is appended to ``CALIBRATION_CHECK_DIR/<date>.jsonl`` with its photos copied next to it.
"""

import json
import shutil
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from ..camera_pick.calibration import shift_mm
from ..camera_pick.measurement import MeasurementRejected, summarize, summarize_mold
from ..settings import camera_pick as cps
from ..settings.camera_pick import (
    BACKGROUND_MAX_SHIFT_MM,
    BACKGROUND_MIN_MATCH,
    CHECK_REPEAT_CAMERA_SHIFT_MM,
    CHECK_REPEAT_TCP_DEG,
    CHECK_REPEAT_TCP_MM,
    CHECK_REPEATS,
    CHECK_SCALE_MOVE_MM,
    CHECK_SCALE_PASS_MM,
    FRAMES,
    POSE_TOL_DEG,
    POSE_TOL_MM,
)
from ..settings.motion import HOME_JOINTS_DEG, START_POSE_TOLERANCE_DEG
from ..tasks.calibration_check import NAME, CheckMotions, WizardStop
from ..tasks.pick_place import check_start_pose
from .camera_pick_wizard import IMAGE_SIZE, VISIBLE_MARGIN_PX, _tilt_deg

KIND_VI = {"on_site": "tại chỗ", "scale": "tỉ lệ", "repeat": "lặp lại"}


def _wrapped(a, b):
    return (np.asarray(a, float) - np.asarray(b, float) + 180.0) % 360.0 - 180.0


def _background(frames, cal):
    """The worker's background result; ``shift`` is in mm (belt-plane equivalent, the run's gate unit)."""
    bg = next((f["background"] for f in frames if isinstance(f.get("background"), dict)), None)
    if bg is None:
        return None
    shift = shift_mm(cal, bg["shift_px"])
    match = float(bg["match"])
    return {"shift_px": [round(float(v), 2) for v in bg["shift_px"]], "shift": round(shift, 2),
            "match": round(match, 3), "ok": shift <= BACKGROUND_MAX_SHIFT_MM and match >= BACKGROUND_MIN_MATCH}


def _photo(frames):
    return next((f["image"] for f in frames if f.get("image")), None)


class CalibrationCheck:
    def __init__(self, app):
        self.app = app
        self.busy = False
        self.kind = ""
        self.target = "disc"
        self.message = ""
        self.results = {"disc": {}, "mold": {}}    # target -> kind -> last result

    def state(self):
        return {"busy": self.busy, "kind": self.kind, "target": self.target, "message": self.message,
                "results": {t: dict(r) for t, r in self.results.items()}}

    # ------------------------------------------------------------------ helpers
    def _set(self, message, busy=None):
        self.message = message
        if busy is not None:
            self.busy = busy
        self.app._gui_log(f"{NAME}: {message}")
        self.app._emit_status(force=True)

    def _refuse(self, reason):
        self.app._gui_log(f"{NAME} bị từ chối: {reason}")
        return False, reason

    def _summarizer(self, target):
        return summarize_mold if target == "mold" else summarize

    def _base_gate(self, target):
        """``(cal, reason)``: calibration present and the camera free for a check."""
        app = self.app
        if not app.camera_pick_enabled:
            return None, "chưa bật camera gắp (KR810_CAMERA_PICK=1)"
        cal, why = app._camera_pick_calibration(target)
        if cal is None:
            return None, f"chưa có hiệu chuẩn {'khuôn' if target == 'mold' else 'vật'}: {why}"
        if self.busy:
            return None, "một phép kiểm tra đang chạy"
        if app.camera_pick_wizard_busy() or app.camera_pick_state["state"] in ("starting", "running"):
            return None, "một bước camera đang chạy"
        if app._task_thread_active() or app._command_owner is not None:
            return None, "robot đang bận"
        worker = app.camera_pick_worker_info()
        if worker["state"] != "ready":
            return None, f"vision worker {worker['state']}" + (f": {worker['detail']}" if worker["detail"] else "")
        return cal, ""

    def _at_capture(self, cal):
        pose = self.app.get_current_tcp_pose()
        if pose is None:
            return None, "chưa có vị trí TCP"
        err = float(np.linalg.norm(np.subtract(pose["pos"], cal.capture_tcp)))
        rot = float(np.max(np.abs(_wrapped(pose["rot"], cal.capture_rpy))))
        if err > POSE_TOL_MM or rot > POSE_TOL_DEG:
            return None, (f"robot cách tư thế chụp {err:.2f} mm / {rot:.2f}° (tối đa {POSE_TOL_MM:g} mm / "
                          f"{POSE_TOL_DEG:g}°): bấm 'Về tư thế chụp' trước")
        return pose, ""

    def _motion_gate(self, target):
        cal, reason = self._base_gate(target)
        if cal is None:
            return None, reason
        app = self.app
        if not app.app_enabled:
            return None, "ĐIỀU KHIỂN đang tắt"
        if app.processes.cell.holding:
            return None, "gripper có thể đang cầm vật: bỏ vật ra và bấm 'Gripper đã trống' trước"
        from .process_state import start_blocked
        state = app._process_snapshot().get("process_state", "IDLE")
        if start_blocked(state):
            return None, f"quy trình đang ở {state}: bấm RESET TASK trước"
        if app.mqtt_workflow.is_active():
            return None, "đang có lệnh XUẤT/NHẬP chờ hoặc chạy"
        if not app._joint_state_is_fresh():
            return None, "mất dữ liệu khớp"
        return cal, ""

    def _background_request(self, cal):
        return {"image": str(cal.background_image), "rows": list(cal.background_rows)}

    def _target_seen(self, target, cal, frames, not_before):
        try:
            m = self._summarizer(target)(frames, cal, not_before=not_before)
        except MeasurementRejected as exc:
            return {"reason": str(exc)}
        rel = cal.mm_per_px @ (m.pixel - cal.reference_pixel)
        return {"pixel": [round(float(v), 1) for v in m.pixel], "spread_mm": round(m.spread_mm, 3),
                "from_reference_mm": [round(float(v), 2) for v in rel], "valid": m.valid, "total": m.total}

    def _finish(self, target, kind, result, photos=()):
        """Keep the result, copy its photos and append it to the day's log (a log failure is only logged)."""
        result = dict(result, kind=kind, target=target, at=datetime.now().isoformat(timespec="seconds"))
        folder = Path(cps.CALIBRATION_CHECK_DIR)
        try:
            folder.mkdir(parents=True, exist_ok=True)
            stamp = f"{datetime.now():%Y%m%d_%H%M%S}"
            kept = []
            for i, photo in enumerate(photos, 1):
                if photo and Path(photo).is_file():
                    dest = folder / f"{stamp}_{target}_{kind}_{i}{Path(photo).suffix or '.jpg'}"
                    shutil.copyfile(photo, dest)
                    kept.append(str(dest))
                else:
                    kept.append(None)
            result["photos"] = kept
            with (folder / f"{datetime.now():%Y-%m-%d}.jsonl").open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(result, ensure_ascii=False) + "\n")
        except OSError as exc:
            self.app._gui_log(f"{NAME}: không ghi được nhật ký kiểm tra: {exc}")
            result.setdefault("photos", list(photos))
        self.results[target] = dict(self.results[target], **{kind: result})
        return result

    # ------------------------------------------------------------------ 1. on site (no motion)
    def on_site(self, target="disc"):
        cal, reason = self._base_gate(target)
        if cal is None:
            return self._refuse(reason)
        reason = self.app._robot_still()
        if reason:
            return self._refuse(reason)
        pose, reason = self._at_capture(cal)
        if pose is None:
            return self._refuse(reason)
        self.busy, self.kind, self.target = True, "on_site", target

        def run():
            try:
                not_before = time.time()
                frames = self.app._camera_pick_frames(not_before, FRAMES, self._background_request(cal))
                after = self.app.get_current_tcp_pose()
                if not after or np.linalg.norm(np.subtract(after["pos"], pose["pos"])) > POSE_TOL_MM:
                    raise RuntimeError("robot đã dịch khi đang chụp")
                bg = _background(frames, cal)
                err = float(np.linalg.norm(np.subtract(pose["pos"], cal.capture_tcp)))
                rot = float(np.max(np.abs(_wrapped(pose["rot"], cal.capture_rpy))))
                seen = self._target_seen(target, cal, frames, not_before)
                photo = _photo(frames)
                passed = bool(bg and bg["ok"])
                summary = ("ĐẠT" if passed else "TRƯỢT") + (
                    f": nền lệch {bg['shift']:.2f} mm, khớp {bg['match']:.2f}" if bg else ": không có kết quả so nền")
                result = self._finish(target, "on_site", {
                    "calibration": cal.created, "verified": bool(cal.verified), "passed": passed, "summary": summary,
                    "background": bg, "calibration_photo": str(cal.background_image), "rows": list(cal.background_rows),
                    "pose_error_mm": round(err, 3), "pose_error_deg": round(rot, 3),
                    "tilt_deg": round(_tilt_deg(pose["rot"]), 2), "target_seen": seen}, [photo])
                result["photo"] = (result.get("photos") or [None])[0] or photo
                self._set(f"tại chỗ ({'khuôn' if target == 'mold' else 'vật'}): {summary}", busy=False)
            except Exception as exc:  # noqa: BLE001 - camera failure is a result, never a crash
                self._set(f"tại chỗ lỗi: {exc}", busy=False)

        threading.Thread(target=run, daemon=True, name="calibration-check-on-site").start()
        return True, ""

    # ------------------------------------------------------------------ motion checks
    def _motions(self, target):
        app = self.app
        return CheckMotions(
            app._camera_pick_recording_motion(),
            measure=lambda not_before, frames, background=False: app._camera_pick_frames(not_before, frames, None),
            get_tcp_pose=app.get_current_tcp_pose, get_joints=app.get_current_joint,
            wait_settled=app._camera_pick_wait_settled, kord_live=app._camera_pick_kord_live,
            line_check=app._camera_pick_line_check, aborted=app._task_abort.is_set,
            on_event=lambda e: self._set(e.message), summarizer=self._summarizer(target))

    def _run(self, kind, target, body):
        app = self.app
        epoch = app._abort_epoch

        def worker():
            try:
                step, why = app._preflight()
                if step is not None:
                    self._set(f"{KIND_VI[kind]} dừng ở {step}: {why}", busy=False)
                    return
                body(self._motions(target))
            except WizardStop as stop:
                text = "đã dừng (ABORT)" if stop.reason == "aborted" else f"dừng ở {stop.step}: {stop.reason}"
                self._set(f"{KIND_VI[kind]} {text}", busy=False)
            except Exception as exc:  # noqa: BLE001 - never leave the check busy
                self._set(f"{KIND_VI[kind]} lỗi: {type(exc).__name__}: {exc}", busy=False)
            finally:
                self.busy = False
                app._emit_status(force=True)

        self.busy, self.kind, self.target = True, kind, target
        started = app._start_task_thread(worker, f"{NAME} - {KIND_VI[kind]}", epoch=epoch)
        if not started:
            self.busy = False
            return self._refuse("robot đang bận (xem Nhật ký)")
        return True, ""

    def scale_plan(self, target="disc"):
        """``(moves, reason)``: +X and +Y of CHECK_SCALE_MOVE_MM keep the target in view and pass the reach check."""
        cal, why = self.app._camera_pick_calibration(target)
        if cal is None:
            return None, why
        moves = [(CHECK_SCALE_MOVE_MM, 0.0), (0.0, CHECK_SCALE_MOVE_MM)]
        for d in moves:
            p = cal.reference_pixel + cal.px_per_mm @ np.asarray(d)
            if not (VISIBLE_MARGIN_PX <= p[0] <= IMAGE_SIZE[0] - VISIBLE_MARGIN_PX
                    and VISIBLE_MARGIN_PX <= p[1] <= IMAGE_SIZE[1] - VISIBLE_MARGIN_PX):
                return None, f"dịch {d} mm đưa {'khuôn' if target == 'mold' else 'vật'} ra sát mép ảnh"
            check = self.app._camera_pick_path_check(list(cal.capture_joints), [(*d, 0.0), (-d[0], -d[1], 0.0)])
            if not check.ok:
                return None, f"đường dịch {d} mm không an toàn: {check.reason}"
        return moves, ""

    def scale(self, target="disc"):
        cal, reason = self._motion_gate(target)
        if cal is None:
            return self._refuse(reason)
        pose, reason = self._at_capture(cal)
        if pose is None:
            return self._refuse(reason)
        moves, reason = self.scale_plan(target)
        if moves is None:
            return self._refuse(reason)

        def body(m):
            shots = m.scale(cal.capture_tcp, cal.capture_rpy, cal.mm_per_px, CHECK_SCALE_MOVE_MM)
            p0 = np.asarray(shots[0][1], float)
            rows = []
            for d, pixel in shots[1:]:
                predicted = p0 + cal.px_per_mm @ np.asarray(d, float)
                error = cal.mm_per_px @ (np.asarray(pixel, float) - predicted)
                shift = np.asarray(pixel, float) - p0
                rows.append({"move_mm": list(d), "measured_px": [round(float(v), 1) for v in pixel],
                             "predicted_px": [round(float(v), 1) for v in predicted],
                             "error_mm": round(float(np.linalg.norm(error)), 3),
                             "px_per_mm_now": round(float(np.linalg.norm(shift)) / float(np.hypot(*d)), 4),
                             "px_per_mm_cal": round(float(np.linalg.norm(cal.px_per_mm @ np.asarray(d))
                                                          / np.hypot(*d)), 4)})
            worst = max(r["error_mm"] for r in rows)
            passed = worst <= CHECK_SCALE_PASS_MM
            summary = f"{'ĐẠT' if passed else 'TRƯỢT'}: sai lệch lớn nhất {worst:.2f} mm (≤ {CHECK_SCALE_PASS_MM:g})"
            self._finish(target, "scale", {"calibration": cal.created, "passed": passed, "summary": summary,
                                           "reference_now_px": [round(float(v), 1) for v in p0], "moves": rows})
            self._set(f"tỉ lệ ({'khuôn' if target == 'mold' else 'vật'}): {summary}", busy=False)

        return self._run("scale", target, body)

    def repeat(self, target="disc", speed_deg_s=None):
        cal, reason = self._motion_gate(target)
        if cal is None:
            return self._refuse(reason)
        app = self.app
        starts = {"HOME": HOME_JOINTS_DEG, "tư thế chụp": list(cal.capture_joints)}
        near, nearest, error = check_start_pose(app.get_current_joint(), starts, START_POSE_TOLERANCE_DEG)
        if not near:
            return self._refuse(f"robot phải ở HOME hoặc tư thế chụp (đang cách {nearest} {error:.1f}°)")
        if speed_deg_s is None:
            speed_deg_s = app.camera_pick_speeds()["joint_deg_s"]
        speed = app._joint_speed_deg_s(speed_deg_s)
        background = self._background_request(cal)

        def body(m):
            runs = m.repeat(HOME_JOINTS_DEG, list(cal.capture_joints), speed, CHECK_REPEATS,
                            lambda not_before: app._camera_pick_frames(not_before, FRAMES, background))
            photos = [_photo(r["frames"]) for r in runs]
            first = photos[0]
            to_first = []
            if first and all(photos):
                try:
                    to_first = app._camera_pick_compare(first, photos[1:], list(cal.background_rows))
                except Exception as exc:  # noqa: BLE001 - the per-run comparison with the calibration still stands
                    app._gui_log(f"{NAME}: so ảnh với lần 1 lỗi: {exc}")
            tcp = np.asarray([r["tcp"] for r in runs], float)
            rpy = np.asarray([r["rpy"] for r in runs], float)
            tcp_spread = float(np.max(np.linalg.norm(tcp - tcp.mean(axis=0), axis=1)))
            rot_spread = float(np.max(np.abs(_wrapped(rpy, rpy[0]))))
            items = []
            for i, r in enumerate(runs):
                bg = _background(r["frames"], cal)
                vs_first = to_first[i - 1] if i and len(to_first) >= i and "shift_px" in to_first[i - 1] else None
                items.append({"tcp": [round(v, 3) for v in r["tcp"]], "rpy": [round(v, 3) for v in r["rpy"]],
                              "background": bg,
                              "vs_first_mm": round(shift_mm(cal, vs_first["shift_px"]), 3) if vs_first else
                              (0.0 if i == 0 else None)})
            moves = [it["vs_first_mm"] for it in items if it["vs_first_mm"] is not None]
            if not moves and all(it["background"] for it in items):
                base = np.asarray(items[0]["background"]["shift_px"], float)
                moves = [shift_mm(cal, np.asarray(it["background"]["shift_px"]) - base) for it in items]
            bg_spread = max(moves) if moves else None
            off = [it["background"]["shift"] for it in items if it["background"]]
            repeatable = tcp_spread <= CHECK_REPEAT_TCP_MM and rot_spread <= CHECK_REPEAT_TCP_DEG
            if bg_spread is None:
                verdict = "không đủ ảnh để so"
            elif bg_spread <= CHECK_REPEAT_CAMERA_SHIFT_MM:
                verdict = "lặp lại tốt: robot và gá camera đứng đúng chỗ mỗi lần"
            elif repeatable:
                verdict = "gá camera xê dịch (robot dừng đúng chỗ mà nền vẫn chạy)"
            else:
                verdict = "điểm dừng của robot thay đổi"
            if off and float(np.mean(off)) > BACKGROUND_MAX_SHIFT_MM:
                verdict += f"; nền lệch trung bình {np.mean(off):.2f} mm so với ảnh hiệu chuẩn: nên hiệu chuẩn lại"
            passed = bg_spread is not None and bg_spread <= CHECK_REPEAT_CAMERA_SHIFT_MM and \
                (not off or max(off) <= BACKGROUND_MAX_SHIFT_MM)
            spread_text = f"{bg_spread:.2f}" if bg_spread is not None else "?"
            summary = (f"{'ĐẠT' if passed else 'TRƯỢT'}: nền dao động {spread_text} mm, "
                       f"TCP {tcp_spread:.3f} mm / {rot_spread:.3f}° — {verdict}")
            self._finish(target, "repeat", {"calibration": cal.created, "passed": passed, "summary": summary,
                                            "verdict": verdict, "speed_deg_s": speed, "runs": items,
                                            "tcp_spread_mm": round(tcp_spread, 4), "rot_spread_deg": round(rot_spread, 4),
                                            "background_spread_mm":
                                                None if bg_spread is None else round(bg_spread, 3)},
                         photos)
            self._set(f"lặp lại ({'khuôn' if target == 'mold' else 'vật'}): {summary}", busy=False)

        return self._run("repeat", target, body)
