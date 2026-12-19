"""One-pass disc + mold calibration (spec 2026-12-16 §5.2). Draft in memory; both files written only by Save.

    1. item in the mold, gripper closed by the operator (self-centres), "Lưu điểm gắp": one pose for both
    2. gripper opened, "Về tư thế chụp + chụp chuẩn": lift, MoveJoint capture pose, 15 frames with exactly one
       whole disc and one whole mold -> disc reference (+ its background photo), occupied-mold pixel
    3. "Đo tỉ lệ": one move set, disc and mold measured on every photo -> two px/mm matrices
    4. item taken out, "Chụp khuôn rỗng" (no motion) -> mold reference (+ its background photo)
    5. "Lưu": both calibrations validated, then both written with backups, both unverified

Uses the capture pose of the current disc calibration (a new capture pose: separate disc wizard first).
"""

import math
import shutil
import tempfile
import threading
from datetime import datetime
from pathlib import Path

import numpy as np

from ..camera_pick.measurement import summarize_mold, summarize_pair
from ..camera_pick.storage import BACKGROUND_NAME, MOLD_BACKGROUND_NAME, install_calibrations
from ..settings.camera_pick import POSE_TOL_DEG, SCALE_MOVE_CANDIDATES_MM, SCALE_SPEED_MM_S
from ..settings.process import ITEM_CLEAR_MM
from ..tasks.camera_pick_wizard import WizardStop
from .camera_pick_wizard import (
    IMAGE_SIZE,
    LIMIT_MAX_CONDITION,
    VISIBLE_MARGIN_PX,
    CameraPickWizard,
    _lists,
    _rpy_error,
)

NAME = "Hiệu chỉnh vật + khuôn"
MOLD_MARGIN_PX = 120.0          # mold mouth radius ~110 px: keep the whole mouth in view while measuring the scale


class CombinedWizard(CameraPickWizard):
    def __init__(self, app):
        super().__init__(app, target="disc")
        self._summarize = summarize_pair

    def _clear(self):
        super()._clear()
        self.suggested = {"disc": None, "mold": None}

    def state(self):
        d = self.draft or {}
        return {"active": self.active, "busy": self.busy, "message": self.message,
                "draft": {k: d.get(k) for k in ("capture", "pick", "reference", "mold_occupied", "mold_reference",
                                                "scale", "mold_scale", "at_capture")},
                "suggested_limits": dict(getattr(self, "suggested", {}) or {}), "limits_state": self.limits_state}

    def _set(self, message, busy=None):
        self.message = message
        if busy is not None:
            self.busy = busy
        self.app._gui_log(f"{NAME}: {message}")
        self.app._emit_status(force=True)

    def _refuse(self, reason):
        self.app._gui_log(f"{NAME} bị từ chối: {reason}")
        return False, reason

    # ------------------------------------------------------------------ commands
    def start(self):
        app = self.app
        if not app.camera_pick_enabled:
            return self._refuse("chưa bật camera gắp (KR810_CAMERA_PICK=1)")
        if self.active:
            return self._refuse("đang mở rồi")
        if app.camera_pick_state["state"] in ("starting", "running") or app.camera_pick_wizard_busy():
            return self._refuse("một bước camera đang chạy")
        if app.camera_pick_wizard.active or app.camera_mold_wizard.active:
            return self._refuse("đang mở hiệu chỉnh riêng: huỷ nó trước")
        reason = self._camera_ready()
        if reason:
            return self._refuse(reason)
        disc, why = app._camera_pick_calibration()
        if disc is None:
            return self._refuse(f"cần tư thế chụp từ hiệu chuẩn vật (Hiệu chỉnh riêng → Vật): {why}")
        self._clear()
        self.base = disc
        self._tmp = Path(tempfile.mkdtemp(prefix="kr810_camera_combined_"))
        self.draft = {
            "capture": {"joints": list(disc.capture_joints), "tcp": _lists(disc.capture_tcp),
                        "rpy": _lists(disc.capture_rpy)},
            "pick": None, "reference": None, "mold_occupied": None, "mold_reference": None,
            "scale": {"px_per_mm": _lists(disc.px_per_mm), "mm_per_px": _lists(disc.mm_per_px), "measured": False},
            "mold_scale": None, "needs_scale": True, "approach_z": disc.approach_z, "mold_approach_z": None,
            "focus": disc.focus_absolute, "at_capture": False, "rows": list(disc.background_rows)}
        self.active = True
        self._set("bắt đầu — đặt vật vào khuôn, ĐÓNG gripper cho tự định tâm, rồi bấm Lưu điểm gắp")
        return True, ""

    def set_pick_pose(self):
        reason = self._idle_gate() or self._robot_still_gate()
        if reason:
            return self._refuse(reason)
        d = self.draft
        pose = self.app.get_current_tcp_pose()
        err = _rpy_error(pose["rot"], d["capture"]["rpy"])
        if err > POSE_TOL_DEG:
            return self._refuse(f"hướng tool lệch {err:.2f}° so với tư thế chụp (tối đa {POSE_TOL_DEG}°): chỉ jog X/Y/Z")
        z, capture_z = pose["pos"][2], d["capture"]["tcp"][2]
        if not z < capture_z - 20.0:
            return self._refuse("điểm gắp phải thấp hơn hẳn tư thế chụp")
        mold_approach = z + ITEM_CLEAR_MM
        if mold_approach >= capture_z:
            return self._refuse(f"tư thế chụp quá thấp: vật cần lên Z {mold_approach:.0f} mới ra khỏi khuôn")
        approach = d.get("approach_z")
        if approach is None or not z < approach < capture_z:
            approach = min(z + 100.0, (z + capture_z) / 2.0)
        d.update(pick={"tcp": _lists(pose["pos"]), "rpy": _lists(pose["rot"]),
                       "joints": list(self.app.get_current_joint())},
                 reference=None, mold_occupied=None, mold_reference=None, mold_scale=None, needs_scale=True,
                 approach_z=float(max(approach, mold_approach)), mold_approach_z=float(mold_approach),
                 at_capture=False)
        self.suggested, self.limits_state = {"disc": None, "mold": None}, ""
        self._set(f"điểm gắp {np.round(pose['pos'], 2).tolist()} đã lưu vào bản nháp (dùng cho cả vật và khuôn); "
                  "tiếp: MỞ gripper rồi bấm Về tư thế chụp + chụp chuẩn")
        return True, ""

    def capture_reference(self):
        d = self.draft
        if not self.active or d["pick"] is None:
            self._refuse("lưu điểm gắp trước")
            return False
        if self.app.processes.cell.holding:
            self._refuse("mở gripper trước (gripper có thể đang cầm vật)")
            return False

        def body(m):
            m.to_capture(d["pick"]["tcp"], d["approach_z"], d["capture"]["joints"])
            d["at_capture"] = True
            r = m._measure("WIZ_REFERENCE", d["capture"]["tcp"], d["capture"]["rpy"], self._mm_per_px())
            photo = self._keep(r.image, "disc_reference")
            d["reference"] = {"pixel": _lists(r.pixel), "spread_mm": round(float(r.spread_mm), 3), "image": photo}
            d["mold_occupied"] = {"pixel": _lists(r.mold), "spread_mm": round(float(r.mold_spread_mm), 3)}
            self._set(f"chụp chuẩn xong: vật {d['reference']['pixel']}, khuôn {d['mold_occupied']['pixel']}; "
                      "tiếp: ĐO TỈ LỆ (vật vẫn nằm trong khuôn)", busy=False)

        return self._run_motion("chụp chuẩn", body)

    def _keep(self, image, name):
        if not image or not Path(image).is_file():
            raise WizardStop("WIZ_REFERENCE", "the camera did not save the reference photo")
        photo = self._tmp / f"{name}{Path(image).suffix or '.jpg'}"
        shutil.copyfile(image, photo)
        return str(photo)

    def measure_scale(self):
        d = self.draft
        if not self.active or d["reference"] is None or d["mold_occupied"] is None:
            self._refuse("chụp chuẩn trước")
            return False
        moves, why = self.scale_plan()
        if moves is None:
            self._refuse(why)
            return False

        def body(m):
            disc, mold = m.measure_scale_pair(d["capture"]["tcp"], d["capture"]["rpy"],
                                              (d["reference"]["pixel"], d["mold_occupied"]["pixel"]),
                                              self._mm_per_px(), moves)
            for key, fit in (("scale", disc), ("mold_scale", mold)):
                d[key] = {"px_per_mm": _lists(fit.px_per_mm), "mm_per_px": fit.mm_per_px.round(6).tolist(),
                          "residual_px": round(fit.residual_px, 3), "measured": True, "moves_mm": moves,
                          "scales_mm_per_px": [round(s, 4) for s in fit.scales_mm_per_px],
                          "axes_angle_deg": round(fit.axes_angle_deg, 2)}
            d["needs_scale"] = False
            self._set(f"đo tỉ lệ xong: vật sai số {disc.residual_px:.2f} px, khuôn {mold.residual_px:.2f} px; "
                      "tiếp: LẤY VẬT RA (không xê dịch khuôn) rồi bấm Chụp khuôn rỗng", busy=False)
            self._start_limits()

        return self._run_motion("đo tỉ lệ", body)

    def scale_plan(self):
        """Per direction the longest candidate move that keeps the disc AND the whole mold mouth in view."""
        d = self.draft
        if not self.active or d.get("reference") is None or d.get("mold_occupied") is None:
            return None, "chụp chuẩn trước"
        A = np.linalg.inv(np.asarray(self._mm_per_px(), float))
        points = ((np.asarray(d["reference"]["pixel"], float), VISIBLE_MARGIN_PX),
                  (np.asarray(d["mold_occupied"]["pixel"], float), MOLD_MARGIN_PX))
        moves = []
        for unit, name in (((1.0, 0.0), "+X"), ((-1.0, 0.0), "-X"), ((0.0, 1.0), "+Y"), ((0.0, -1.0), "-Y")):
            chosen = None
            for length in SCALE_MOVE_CANDIDATES_MM:
                delta = np.asarray(unit) * length
                if not all(margin <= (p + A @ delta)[0] <= IMAGE_SIZE[0] - margin
                           and margin <= (p + A @ delta)[1] <= IMAGE_SIZE[1] - margin for p, margin in points):
                    continue
                check = self.app._camera_pick_path_check(list(d["capture"]["joints"]),
                                                         [(*delta, 0.0), (*(-delta), 0.0)])
                if check.ok and check.worst_condition <= LIMIT_MAX_CONDITION:
                    chosen = (float(delta[0]), float(delta[1]))
                    break
            if chosen is None:
                return None, (f"không có bước đo tỉ lệ về {name} (≥ {min(SCALE_MOVE_CANDIDATES_MM):g} mm) giữ cả vật "
                              "và khuôn trong ảnh và qua kiểm tra tầm với")
            moves.append(chosen)
        return moves, ""

    @staticmethod
    def scale_duration_s(moves):
        return sum(2.0 * math.hypot(*m) for m in moves) / SCALE_SPEED_MM_S + 2.0 * len(moves) + 2.0

    def capture_empty_mold(self):
        d = self.draft
        if not self.active or not d["at_capture"] or d["mold_occupied"] is None:
            self._refuse("chụp chuẩn trước (robot phải ở tư thế chụp)")
            return False

        def body(m):
            m.summarizer = summarize_mold
            r = m.photo_reference(d["capture"]["tcp"], d["capture"]["rpy"], self._mm_per_px())
            photo = self._keep(r.image, "mold_reference")
            d["mold_reference"] = {"pixel": _lists(r.pixel), "spread_mm": round(float(r.spread_mm), 3),
                                   "image": photo}
            gap = np.linalg.norm(np.subtract(r.pixel, d["mold_occupied"]["pixel"]))
            self._set(f"khuôn rỗng tại {d['mold_reference']['pixel']} (lệch {gap:.1f} px so với lúc có vật); "
                      "kiểm tra rồi bấm Lưu", busy=False)
            self._start_limits()

        return self._run_motion("chụp khuôn rỗng", body)

    # ------------------------------------------------------------------ limits
    def _start_limits(self):
        d = self.draft
        if d["reference"] is None or d["scale"] is None or not d["scale"].get("measured"):
            return
        jobs = [("disc", d["reference"]["pixel"], d["scale"]["px_per_mm"], d["approach_z"])]
        if d["mold_reference"] is not None and d["mold_scale"] is not None:
            jobs.append(("mold", d["mold_reference"]["pixel"], d["mold_scale"]["px_per_mm"], d["mold_approach_z"]))
        self.limits_state = "computing"

        def run():
            state = "ok"
            for key, ref, A, approach in jobs:
                try:
                    lim = self.suggest_limits(capture_joints=d["capture"]["joints"], capture_tcp=d["capture"]["tcp"],
                                              pick_tcp=d["pick"]["tcp"], approach_z=approach, reference_pixel=ref,
                                              px_per_mm=A)
                except Exception as exc:  # noqa: BLE001
                    lim, state = None, f"error: {exc}"
                if lim is None and state == "ok":
                    state = f"{key}: unreachable"
                if self.active and self.draft is d:
                    self.suggested[key] = lim
            if self.active and self.draft is d:
                self.limits_state = state
                self.app._emit_status(force=True)

        threading.Thread(target=run, daemon=True, name="camera-combined-limits").start()

    # ------------------------------------------------------------------ save
    def save(self, limits=None):
        reason = self._idle_gate()
        if reason:
            return self._refuse(reason)
        d = self.draft
        missing = [n for n, ok in (("điểm gắp", d["pick"]), ("chụp chuẩn", d["reference"]),
                                   ("đo tỉ lệ", not d["needs_scale"]), ("khuôn rỗng", d["mold_reference"])) if not ok]
        if missing:
            return self._refuse("thiếu: " + ", ".join(missing))
        if not (self.suggested.get("disc") and self.suggested.get("mold")):
            return self._refuse("giới hạn gợi ý chưa xong" if self.limits_state == "computing"
                                else f"không có giới hạn ({self.limits_state or 'chưa tính'})")
        created = f"{datetime.now():%Y-%m-%d %H:%M:%S} (one-pass wizard)"

        def data(ref, scale, approach, limits):
            return {
                "created": created, "reference_pixel": ref["pixel"],
                "px_per_mm_robot_move": scale["px_per_mm"], "mm_per_px": scale["mm_per_px"],
                "capture_pose": {"tcp_mm": d["capture"]["tcp"], "rpy_deg": d["capture"]["rpy"],
                                 "joints_deg": d["capture"]["joints"]},
                "pick_pose": {"tcp_mm": d["pick"]["tcp"], "rpy_deg": d["pick"]["rpy"],
                              "joints_deg": d["pick"]["joints"]},
                "approach_z_mm": approach, "limits_mm": {"x": list(limits["x"]), "y": list(limits["y"])},
                "focus_absolute": d["focus"], "background": {"rows": d["rows"]}, "image_size": [1280, 720],
                "verified": False,
                "wizard": {"reference_spread_mm": ref["spread_mm"], "scale_residual_px": scale.get("residual_px"),
                           "scale_measured": True, "scale_moves_mm": scale.get("moves_mm"), "one_pass": True}}

        disc = data(d["reference"], d["scale"], d["approach_z"], self.suggested["disc"])
        mold = data(d["mold_reference"], d["mold_scale"], d["mold_approach_z"], self.suggested["mold"])
        mold["drop_clearance_mm"] = self.app.camera_mold_clearance()
        app = self.app
        try:
            install_calibrations([
                (disc, app.camera_calibration_path("disc"), d["reference"]["image"], BACKGROUND_NAME),
                (mold, app.camera_calibration_path("mold"), d["mold_reference"]["image"], MOLD_BACKGROUND_NAME),
            ], force=True)
        except Exception as exc:  # noqa: BLE001 - CalibrationError / OSError
            return self._refuse(f"lưu thất bại: {exc}")
        app._gui_log(f"{NAME}: đã lưu hiệu chuẩn vật và khuôn ({created}); CHƯA KIỂM CHỨNG — chạy thử từng cái "
                     "rồi bấm xác nhận")
        self._clear()
        app._emit_status(force=True)
        return True, ""
