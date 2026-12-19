"""In-app camera-pick calibration wizard (spec docs/superpowers/specs/2026-12-09-camera-pick-wizard-design.md).

All data goes into an in-memory draft; the calibration file is written only by
``save`` (operator button + confirmation in the GUI) and ``confirm_verified``,
always after a backup. Motion steps run as a normal task (APP ENABLE, "task"
claim, ABORT epoch, preflight, KORD arrival, singularity guard) through
``WizardMotions``; nothing here moves the robot on its own.
"""

import math
import shutil
import tempfile
import threading
import time
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from ..camera_pick.limits import suggest_limits
from ..camera_pick.measurement import MeasurementRejected, summarize, summarize_mold
from ..camera_pick.storage import BACKGROUND_NAME, MOLD_BACKGROUND_NAME, install_calibration, set_verified
from ..settings.camera_pick import (
    FRAMES,
    HARD_LIMIT_XY_MM,
    POSE_TOL_DEG,
    SCALE_MOVE_CANDIDATES_MM,
    SCALE_SPEED_MM_S,
)
from ..settings.process import ITEM_CLEAR_MM
from ..tasks.camera_pick_wizard import WizardMotions, WizardStop

NAME = "Camera wizard"
MAX_TILT_DEG = 2.0                      # tool axis from vertical when the capture pose is set
NOMINAL_MM_PER_PX = [[0.375, 0.0], [0.0, -0.365]]  # spread check before a scale exists
LIMIT_STEP_MM = 5.0
LIMIT_MAX_CONDITION = 27.0
IMAGE_SIZE = (1280, 720)
VISIBLE_MARGIN_PX = 90.0                # disc radius ~84 px: keep the whole disc in view


def _tilt_deg(rpy_deg):
    """Angle between the tool Z axis and straight down (independent of yaw)."""
    roll, pitch = math.radians(rpy_deg[0]), math.radians(rpy_deg[1])
    return math.degrees(math.acos(max(-1.0, min(1.0, -math.cos(roll) * math.cos(pitch)))))


def _rpy_error(a, b):
    return float(np.max(np.abs((np.asarray(a, float) - np.asarray(b, float) + 180.0) % 360.0 - 180.0)))


def _lists(value):
    return np.asarray(value, float).round(4).tolist()


class CameraPickWizard:
    def __init__(self, app, target="disc"):
        """``target`` "mold": the empty mold's own calibration (same capture pose as the disc's).

        The gripped item sits at the mold bottom for the pick pose; the photo is taken
        after the operator took it out, so "lift and photo" are two steps (to_capture, capture_reference).
        """
        self.app = app
        self.target = target
        self.mold = target == "mold"
        self._summarize = summarize_mold if self.mold else summarize
        self.last_done_created = None  # calibration "created" of the last completed camera pick run
        self._lock = threading.Lock()
        self._limits_job = 0
        self._clear()

    # ------------------------------------------------------------------ state
    def _clear(self):
        self.active = False
        self.busy = False
        self.message = ""
        self.draft = None
        self.base = None
        self.suggested_limits = None
        self.limits_state = ""
        tmp, self._tmp = getattr(self, "_tmp", None), None
        if tmp is not None:
            shutil.rmtree(tmp, ignore_errors=True)

    def state(self):
        d = self.draft or {}
        return {
            "active": self.active, "busy": self.busy, "message": self.message,
            "needs_scale": bool(d.get("needs_scale")),
            "draft": {k: d.get(k) for k in ("capture", "pick", "reference", "scale", "at_capture")},
            "suggested_limits": self.suggested_limits, "limits_state": self.limits_state,
            "comparison": self._comparison(),
        }

    def _summary_of_cal(self, cal):
        if cal is None:
            return None
        return {"reference_pixel": _lists(cal.reference_pixel), "pick_tcp": _lists(cal.pick_tcp),
                "capture_tcp": _lists(cal.capture_tcp), "px_per_mm": _lists(cal.px_per_mm),
                "limits": {"x": list(cal.limits_x), "y": list(cal.limits_y)}}

    def _comparison(self):
        if not self.active:
            return None
        d = self.draft
        new = {"reference_pixel": (d["reference"] or {}).get("pixel"),
               "pick_tcp": (d["pick"] or {}).get("tcp"),
               "capture_tcp": (d["capture"] or {}).get("tcp"),
               "px_per_mm": (d["scale"] or {}).get("px_per_mm"),
               "limits": self.suggested_limits}
        return {"current": self._summary_of_cal(self.base), "new": new}

    def _set(self, message, busy=None):
        self.message = message
        if busy is not None:
            self.busy = busy
        self.app._gui_log(f"{NAME}: {message}")
        self.app._emit_status(force=True)

    def _refuse(self, reason):
        self.app._gui_log(f"{NAME} rejected: {reason}")
        return False, reason

    # ------------------------------------------------------------------ gates
    def _idle_gate(self):
        if not self.active:
            return "the wizard is not started"
        if self.busy:
            return "a wizard step is still running"
        return None

    def _robot_still_gate(self):
        if not self.app.motion_controller.wait_until_settled(timeout_sec=1.0):
            return "robot is not settled"
        if not self.app.kord_feedback_live():
            return "no live direct KORD feedback"
        pose = self.app.get_current_tcp_pose()
        if not pose:
            return "controller TCP unavailable"
        return None

    def _camera_ready(self):
        worker = self.app.camera_pick_worker_info()
        if worker["state"] != "ready":
            return f"vision worker {worker['state']}" + (f": {worker['detail']}" if worker["detail"] else "")
        return None

    def _mm_per_px(self):
        scale = self.draft.get("scale")
        return scale["mm_per_px"] if scale else NOMINAL_MM_PER_PX

    # ------------------------------------------------------------------ commands
    def start(self):
        if not self.app.camera_pick_enabled:
            return self._refuse("feature disabled (set KR810_CAMERA_PICK=1)")
        if self.active:
            return self._refuse("the wizard is already open")
        if self.app.camera_pick_state["state"] in ("starting", "running"):
            return self._refuse("a camera pick is running")
        reason = self._camera_ready()
        if reason:
            return self._refuse(reason)
        if self.app.camera_pick_wizard.active or self.app.camera_mold_wizard.active:
            return self._refuse("the other wizard is open")
        if self.app.camera_combined_wizard.active:
            return self._refuse("the one-pass disc + mold calibration is open")
        cal, _ = self.app._camera_pick_calibration(self.target)
        self._clear()
        self.base = cal
        needs_scale = cal is None
        if self.mold:
            # Same capture pose as the disc. The mold mouth is lower than the disc face, so without a mold
            # calibration from that pose the scale must be measured again.
            disc, why = self.app._camera_pick_calibration()
            if disc is None:
                return self._refuse(f"calibrate the disc first: {why}")
            needs_scale = cal is None or not np.allclose(cal.capture_joints, disc.capture_joints, atol=0.01)
            cal = disc if needs_scale else cal
        self._tmp = Path(tempfile.mkdtemp(prefix="kr810_camera_wizard_"))
        capture = scale = None
        if cal is not None:
            capture = {"joints": list(cal.capture_joints), "tcp": _lists(cal.capture_tcp), "rpy": _lists(cal.capture_rpy)}
            scale = {"px_per_mm": _lists(cal.px_per_mm), "mm_per_px": _lists(cal.mm_per_px),
                     "residual_px": None, "measured": False}
        self.draft = {"capture": capture, "pick": None, "reference": None, "scale": scale,
                      "needs_scale": needs_scale, "approach_z": cal.approach_z if cal else None,
                      "focus": cal.focus_absolute if cal else None, "at_capture": False,
                      "rows": list(cal.background_rows) if cal else [0, 105]}
        self.active = True
        self._set("bắt đầu — kẹp vật đang nằm sát đáy khuôn rồi bấm Lưu điểm khuôn" if self.mold else
                  "bắt đầu — lưu điểm gắp chuẩn (bước 2) hoặc đặt tư thế chụp mới (bước 1)")
        return True, ""

    def cancel(self):
        if self.busy:
            return self._refuse("a wizard step is running (use ABORT / DỪNG TÁC VỤ first)")
        self._clear()
        self.app._gui_log(f"{NAME}: cancelled, nothing was written")
        self.app._emit_status(force=True)
        return True, ""

    def set_capture_pose(self):
        if self.mold:
            return self._refuse("the mold uses the disc's capture pose")
        reason = self._idle_gate() or self._robot_still_gate() or self._camera_ready()
        if reason:
            return self._refuse(reason)
        pose = self.app.get_current_tcp_pose()
        tilt = _tilt_deg(pose["rot"])
        if tilt > MAX_TILT_DEG:
            return self._refuse(f"tool is {tilt:.1f}° from vertical (max {MAX_TILT_DEG:g}°): the gripper must "
                                "point straight down at the capture pose")
        joints = list(self.app.get_current_joint())
        self.busy = True

        def run():
            try:
                not_before = time.time()
                frames = self.app._camera_pick_frames(not_before, FRAMES, None)
                m = self._summarize(frames, SimpleNamespace(mm_per_px=np.asarray(self._mm_per_px(), float)),
                              not_before=not_before)
                after = self.app.get_current_tcp_pose()
                if not after or np.linalg.norm(np.subtract(after["pos"], pose["pos"])) > 0.5:
                    raise MeasurementRejected("robot moved while the camera was checking the view")
            except Exception as exc:  # noqa: BLE001 - camera/worker failure is a refusal, never a crash
                self._set(f"tư thế chụp KHÔNG được đặt: {exc}", busy=False)
                return
            d = self.draft
            d.update(capture={"joints": joints, "tcp": _lists(pose["pos"]), "rpy": _lists(pose["rot"])},
                     pick=None, reference=None, scale=None, needs_scale=True)
            self.suggested_limits, self.limits_state = None, ""
            self._set(f"tư thế chụp mới đã đặt (đĩa thấy rõ tại {np.round(m.pixel, 1).tolist()}); "
                      "tiếp: lưu điểm gắp chuẩn, chụp chuẩn, ĐO TỈ LỆ (bắt buộc)", busy=False)

        threading.Thread(target=run, daemon=True, name="camera-wizard-capture-pose").start()
        return True, ""

    def set_pick_pose(self):
        reason = self._idle_gate() or self._robot_still_gate()
        if reason:
            return self._refuse(reason)
        d = self.draft
        if d["capture"] is None:
            return self._refuse("set the capture pose first (no valid calibration to start from)")
        pose = self.app.get_current_tcp_pose()
        err = _rpy_error(pose["rot"], d["capture"]["rpy"])
        if err > POSE_TOL_DEG:
            return self._refuse(f"tool orientation differs {err:.2f}° from the capture pose (max {POSE_TOL_DEG}°): "
                                "jog in X/Y/Z only")
        if not pose["pos"][2] < d["capture"]["tcp"][2] - 20.0:
            return self._refuse("pick pose must be well below the capture pose")
        approach = d.get("approach_z")
        if approach is None or not pose["pos"][2] < approach < d["capture"]["tcp"][2]:
            approach = min(pose["pos"][2] + 100.0, (pose["pos"][2] + d["capture"]["tcp"][2]) / 2.0)
        if self.mold:   # sideways moves with an item happen above this height
            approach = pose["pos"][2] + ITEM_CLEAR_MM
            if approach >= d["capture"]["tcp"][2]:
                return self._refuse("the capture pose is too low for an item to leave the mold")
        d.update(pick={"tcp": _lists(pose["pos"]), "rpy": _lists(pose["rot"]),
                       "joints": list(self.app.get_current_joint())},
                 reference=None, approach_z=float(approach), at_capture=False)
        self.suggested_limits, self.limits_state = None, ""
        self._set(f"điểm gắp chuẩn {np.round(pose['pos'], 2).tolist()} đã lưu vào bản nháp; tiếp: "
                  + ("MỞ gripper rồi bấm Về tư thế chụp" if self.mold else "chụp chuẩn"))
        return True, ""

    def to_capture(self):
        """Mold: straight up and to the capture pose, gripper already opened by the operator."""
        d = self.draft
        if not self.mold or not self.active or d["pick"] is None:
            self._refuse("save the mold pose first (item gripped at the bottom of the mold)")
            return False
        if self.app.processes.cell.holding:
            self._refuse("open the gripper first (it may hold the item)")
            return False

        def body(m):
            m.to_capture(d["pick"]["tcp"], d["approach_z"], d["capture"]["joints"])
            d["at_capture"] = True
            self._set("đã ở tư thế chụp; LẤY VẬT RA, không xê dịch khuôn, rồi bấm Chụp khuôn rỗng", busy=False)

        return self._run_motion("về tư thế chụp", body)

    def _motion_gate(self):
        reason = self._idle_gate() or self._camera_ready()
        if reason:
            return reason
        app = self.app
        if not app.app_enabled:
            return "APP is disabled"
        from .process_state import start_blocked
        process_state = app._process_snapshot().get("process_state", "IDLE")
        if start_blocked(process_state):
            return f"process state is {process_state}; press RESET TASK first"
        if app.mqtt_workflow.is_active():
            return "an EXPORT/IMPORT job is armed or running (ABORT/RESET first)"
        if not app._joint_state_is_fresh():
            return "no fresh joint feedback"
        return None

    def _run_motion(self, name, body):
        """Start ``body(motions)`` as the task thread; returns whether it started."""
        epoch = self.app._abort_epoch
        reason = self._motion_gate()
        if reason:
            self._refuse(reason)
            return False
        app = self.app
        motions = WizardMotions(
            app._camera_pick_recording_motion(),
            measure=lambda not_before, frames, background=False: app._camera_pick_frames(not_before, frames, None),
            get_tcp_pose=app.get_current_tcp_pose, get_joints=app.get_current_joint,
            wait_settled=app._camera_pick_wait_settled, kord_live=app._camera_pick_kord_live,
            line_check=app._camera_pick_line_check, aborted=app._task_abort.is_set,
            on_event=lambda e: self._set(e.message), summarizer=self._summarize)

        def worker():
            try:
                step, why = app._preflight()
                if step is not None:
                    self._set(f"{name} dừng ở {step}: {why}", busy=False)
                    return
                body(motions)
            except WizardStop as stop:
                text = "đã dừng (ABORT)" if stop.reason == "aborted" else f"dừng ở {stop.step}: {stop.reason}"
                self._set(f"{name} {text}", busy=False)
            except Exception as exc:  # noqa: BLE001 - never leave the wizard busy
                self._set(f"{name} lỗi: {type(exc).__name__}: {exc}", busy=False)
            finally:
                self.busy = False
                app._emit_status(force=True)

        self.busy = True
        started = app._start_task_thread(worker, f"{NAME} - {name}", epoch=epoch)
        if not started:
            self.busy = False
        return started

    def capture_reference(self):
        d = self.draft
        if self.active and (d["pick"] is None or d["capture"] is None):
            self._refuse("save the pick pose first (gripper concentric with the disc)")
            return False
        if self.active and self.mold and not d["at_capture"]:
            self._refuse("move to the capture pose first")
            return False

        def body(m):
            if self.mold:
                r = m.photo_reference(d["capture"]["tcp"], d["capture"]["rpy"], self._mm_per_px())
            else:
                r = m.capture_reference(d["pick"]["tcp"], d["approach_z"], d["capture"]["joints"],
                                        d["capture"]["tcp"], d["capture"]["rpy"], self._mm_per_px())
            if not r.image or not Path(r.image).is_file():
                raise WizardStop("WIZ_REFERENCE", "the camera did not save the reference photo")
            photo = self._tmp / f"reference{Path(r.image).suffix or '.jpg'}"
            shutil.copyfile(r.image, photo)
            d["reference"] = {"pixel": _lists(r.pixel), "spread_mm": round(float(r.spread_mm), 3), "image": str(photo)}
            self._set(f"chụp chuẩn xong: pixel chuẩn {d['reference']['pixel']} (dao động {r.spread_mm:.2f} mm)"
                      + ("; tiếp: ĐO TỈ LỆ (bắt buộc)" if d["needs_scale"] else "; có thể đo tỉ lệ hoặc lưu"),
                      busy=False)
            self._start_limits()

        return self._run_motion("chụp chuẩn", body)

    def scale_plan(self):
        """``(moves, reason)``: per direction (+X, -X, +Y, -Y) the longest of SCALE_MOVE_CANDIDATES_MM whose
        disc stays >= VISIBLE_MARGIN_PX inside the image and whose out-and-back line passes the singularity
        check with condition <= LIMIT_MAX_CONDITION. Pure model computation: nothing moves."""
        d = self.draft
        if not self.active or d.get("reference") is None or d.get("capture") is None:
            return None, "capture the reference first"
        A = np.linalg.inv(np.asarray(self._mm_per_px(), float))   # robot move mm -> disc shift px
        ref = np.asarray(d["reference"]["pixel"], float)
        moves = []
        for unit, name in (((1.0, 0.0), "+X"), ((-1.0, 0.0), "-X"), ((0.0, 1.0), "+Y"), ((0.0, -1.0), "-Y")):
            chosen = None
            for length in SCALE_MOVE_CANDIDATES_MM:
                delta = np.asarray(unit) * length
                p = ref + A @ delta
                if not (VISIBLE_MARGIN_PX <= p[0] <= IMAGE_SIZE[0] - VISIBLE_MARGIN_PX
                        and VISIBLE_MARGIN_PX <= p[1] <= IMAGE_SIZE[1] - VISIBLE_MARGIN_PX):
                    continue
                check = self.app._camera_pick_path_check(list(d["capture"]["joints"]),
                                                         [(*delta, 0.0), (*(-delta), 0.0)])
                if check.ok and check.worst_condition <= LIMIT_MAX_CONDITION:
                    chosen = (float(delta[0]), float(delta[1]))
                    break
            if chosen is None:
                return None, (f"no scale move toward {name} of at least {min(SCALE_MOVE_CANDIDATES_MM):g} mm keeps "
                              "the disc in view and passes the reach check")
            moves.append(chosen)
        return moves, ""

    @staticmethod
    def scale_duration_s(moves):
        """Rough time for the scale step: every move out and back plus a photo at each stop."""
        return sum(2.0 * math.hypot(*m) for m in moves) / SCALE_SPEED_MM_S + 2.0 * len(moves) + 2.0

    def measure_scale(self):
        d = self.draft
        if self.active and d["reference"] is None:
            self._refuse("capture the reference first")
            return False
        moves, why = self.scale_plan()
        if moves is None:
            self._refuse(why)
            return False

        def body(m):
            fit = m.measure_scale(d["capture"]["tcp"], d["capture"]["rpy"], d["reference"]["pixel"], self._mm_per_px(),
                                  moves)
            d["scale"] = {"px_per_mm": _lists(fit.px_per_mm), "mm_per_px": fit.mm_per_px.round(6).tolist(),
                          "residual_px": round(fit.residual_px, 3), "measured": True, "moves_mm": moves,
                          "scales_mm_per_px": [round(s, 4) for s in fit.scales_mm_per_px],
                          "axes_angle_deg": round(fit.axes_angle_deg, 2)}
            d["needs_scale"] = False
            self._set(f"đo tỉ lệ xong: {d['scale']['scales_mm_per_px']} mm/px, góc trục {fit.axes_angle_deg:.1f}°, "
                      f"sai số khớp {fit.residual_px:.2f} px", busy=False)
            self._start_limits()

        return self._run_motion("đo tỉ lệ", body)

    # ------------------------------------------------------------------ limits
    def suggest_limits(self, *, capture_joints, capture_tcp, pick_tcp, approach_z, reference_pixel, px_per_mm):
        C, N = np.asarray(capture_tcp, float), np.asarray(pick_tcp, float)
        A, ref = np.asarray(px_per_mm, float), np.asarray(reference_pixel, float)
        # the run: sideways to C + d + s (camera centre over the disc), diagonal down to N + d, straight down
        s = np.linalg.solve(A, np.array(IMAGE_SIZE, float) / 2.0 - ref)
        approach = (N[0] - C[0] - s[0], N[1] - C[1] - s[1], approach_z - C[2])
        descend = (0.0, 0.0, N[2] - approach_z)

        def path_ok(dx, dy):
            p = ref - A @ (dx, dy)  # where such a disc appears at the capture pose
            if not (VISIBLE_MARGIN_PX <= p[0] <= IMAGE_SIZE[0] - VISIBLE_MARGIN_PX
                    and VISIBLE_MARGIN_PX <= p[1] <= IMAGE_SIZE[1] - VISIBLE_MARGIN_PX):
                return False
            check = self.app._camera_pick_path_check(list(capture_joints),
                                                     [(dx + s[0], dy + s[1], 0.0), approach, descend])
            return bool(check.ok) and check.worst_condition <= LIMIT_MAX_CONDITION

        return suggest_limits(path_ok, HARD_LIMIT_XY_MM, LIMIT_STEP_MM)

    def _start_limits(self):
        d = self.draft
        if d["reference"] is None or d["scale"] is None:
            return
        with self._lock:
            self._limits_job += 1
            job = self._limits_job
        self.suggested_limits, self.limits_state = None, "computing"
        args = dict(capture_joints=d["capture"]["joints"], capture_tcp=d["capture"]["tcp"], pick_tcp=d["pick"]["tcp"],
                    approach_z=d["approach_z"], reference_pixel=d["reference"]["pixel"],
                    px_per_mm=d["scale"]["px_per_mm"])

        def run():
            try:
                lim = self.suggest_limits(**args)
                state = "ok" if lim else "unreachable"
            except Exception as exc:  # noqa: BLE001
                lim, state = None, f"error: {exc}"
            if job == self._limits_job and self.active:
                self.suggested_limits, self.limits_state = lim, state
                self.app._emit_status(force=True)

        threading.Thread(target=run, daemon=True, name="camera-wizard-limits").start()

    # ------------------------------------------------------------------ save / verify
    def save(self, limits=None):
        reason = self._idle_gate()
        if reason:
            return self._refuse(reason)
        d = self.draft
        missing = [name for name, ok in (("capture pose", d["capture"]), ("pick pose", d["pick"]),
                                         ("reference", d["reference"]), ("scale", d["scale"])) if not ok]
        if d["needs_scale"]:
            missing.append("scale (required after a new capture pose)")
        if missing:
            return self._refuse("missing: " + ", ".join(dict.fromkeys(missing)))
        limits = limits or self.suggested_limits
        if not limits:
            return self._refuse("suggested limits are not ready" if self.limits_state == "computing"
                                else f"no limits ({self.limits_state or 'not computed'})")
        created = f"{datetime.now():%Y-%m-%d %H:%M:%S} (in-app wizard)"
        data = {
            "created": created,
            "reference_pixel": d["reference"]["pixel"],
            "px_per_mm_robot_move": d["scale"]["px_per_mm"],
            "mm_per_px": d["scale"]["mm_per_px"],
            "capture_pose": {"tcp_mm": d["capture"]["tcp"], "rpy_deg": d["capture"]["rpy"],
                             "joints_deg": d["capture"]["joints"]},
            "pick_pose": {"tcp_mm": d["pick"]["tcp"], "rpy_deg": d["pick"]["rpy"], "joints_deg": d["pick"]["joints"]},
            "approach_z_mm": d["approach_z"],
            "limits_mm": {"x": list(limits["x"]), "y": list(limits["y"])},
            "focus_absolute": d["focus"],
            "background": {"rows": d["rows"]},
            "image_size": list(IMAGE_SIZE),
            "verified": False,
            "wizard": {"reference_spread_mm": d["reference"]["spread_mm"],
                       "scale_residual_px": d["scale"].get("residual_px"),
                       "scale_measured": bool(d["scale"].get("measured")),
                       "scale_moves_mm": d["scale"].get("moves_mm")},
        }
        if self.mold:
            data["drop_clearance_mm"] = self.app.camera_mold_clearance()
        try:
            install_calibration(data, self.app.camera_calibration_path(self.target), d["reference"]["image"],
                                force=True,
                                background_name=MOLD_BACKGROUND_NAME if self.mold else BACKGROUND_NAME)
        except Exception as exc:  # noqa: BLE001 - CalibrationError / OSError: nothing installed
            return self._refuse(f"save failed: {exc}")
        self.app._gui_log(f"{NAME}: calibration saved ({created}); CHƯA KIỂM CHỨNG — run one camera pick and "
                          "confirm the gripper is concentric")
        self._clear()
        self.app._emit_status(force=True)
        return True, ""

    def confirm_verified(self):
        cal, reason = self.app._camera_pick_calibration(self.target)
        if cal is None:
            return self._refuse(f"calibration: {reason}")
        if cal.verified:
            return self._refuse("this calibration is already verified")
        if self.app.camera_pick_state["state"] != "done" or self.last_done_created != cal.created:
            return self._refuse(f"run '{'Thử khuôn' if self.mold else 'Tới vị trí gắp (camera)'}' once with this calibration first")
        try:
            set_verified(self.app.camera_calibration_path(self.target), True)
        except OSError as exc:
            return self._refuse(f"cannot write the calibration: {exc}")
        self.app._gui_log(f"{NAME}: calibration {cal.created} confirmed by the operator (gripper concentric)")
        self.app._emit_status(force=True)
        return True, ""
