"""Camera-centred approach to the pick point (phase 1: stop at the pick, no grip).

Sequence (spec docs/superpowers/specs/2026-12-08-camera-pick-design.md §4.4):

    CAM_1 MoveJoint to the calibrated capture joints
    CAM_2 measure: settled + live KORD + TCP/RPY at the capture pose, frames newer than the settle time
    CAM_3 offset inside the calibration limits
    CAM_4 verify loop: MoveLinear (capture Z) to capture + d + s so the camera centre is over the disc,
          measure again; pass when the disc is <= 1 mm from the camera centre (max 3)
    CAM_5 MoveLinear to the approach point (diagonal down)
    CAM_6 MoveLinear down to the pick point, then stop

``locate()`` is CAM_1-4, ``descend()`` CAM_5-6; operator-built processes use
them separately, also with the mold's calibration and ``summarize_mold``.

Every refused gate stops where the robot is. Only the motion API is used;
no ROS, Qt, camera or gripper code here.
"""

import time

import numpy as np

from ..camera_pick.calibration import shift_mm, solve
from ..camera_pick.measurement import MeasurementRejected, summarize
from ..camera_pick.speeds import defaults as default_speeds
from ..camera_pick.speeds import validate_speeds
from ..settings.camera_pick import (
    BACKGROUND_MAX_SHIFT_MM,
    BACKGROUND_MIN_MATCH,
    FRAMES,
    NEAR_SINGULAR_SPEED_MM_S,
    POSE_TOL_DEG,
    POSE_TOL_MM,
    VERIFY_FAIL_MM,
    VERIFY_MAX_ITER,
    VERIFY_PASS_MM,
)
from ..settings.motion import PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC
from .pick_place import TaskEvent, TaskResult

NAME = "Camera pick"
MIN_MOVE_MM = 0.05  # shorter MoveLinear targets are treated as reached (the line check refuses zero steps)


class TaskStop(Exception):
    def __init__(self, step, reason):
        super().__init__(reason)
        self.step, self.reason = step, reason


def _wrapped_deg(a, b):
    return (np.asarray(a, float) - np.asarray(b, float) + 180.0) % 360.0 - 180.0


class CameraPickTask:
    def __init__(self, motion, cal, *, measure, get_tcp_pose, get_joints, wait_settled, kord_live,
                 line_check, aborted, on_event, clock=time.time, speeds=None, summarizer=summarize,
                 part="disc", part_vi="vật"):
        """``speeds``: {"joint_deg_s", "linear_mm_s", "descent_mm_s"}, fixed for this run (None = defaults).

        ``summarizer``: frames -> Measurement (``summarize`` for a disc, ``summarize_mold`` for an empty mold);
        ``part`` / ``part_vi``: what it looks for, for the messages."""
        checked, reason = validate_speeds(default_speeds() if speeds is None else dict(speeds))
        if checked is None:
            raise ValueError(reason)
        self.speeds = checked
        self.motion = motion
        self.cal = cal
        self.measure = measure
        self.get_tcp_pose = get_tcp_pose
        self.get_joints = get_joints
        self.wait_settled = wait_settled
        self.kord_live = kord_live
        self.line_check = line_check
        self.aborted = aborted
        self.on_event = on_event
        self.clock = clock
        self.summarizer, self.part, self.part_vi = summarizer, part, part_vi
        self.last = None
        self._rot = None

    # ------------------------------------------------------------------ helpers
    def _emit(self, kind, step="", message="", error=""):
        self.on_event(TaskEvent(kind, step, message, error))

    def _check_abort(self, step):
        if self.aborted():
            raise TaskStop(step, "aborted")

    def _pose(self, step):
        pose = self.get_tcp_pose()
        if not pose:
            raise TaskStop(step, "controller TCP unavailable")
        return np.asarray(pose["pos"], float), np.asarray(pose["rot"], float)

    def _linear(self, step, target, speed, label):
        self._check_abort(step)
        pos, _ = self._pose(step)
        delta = np.asarray(target, float) - pos
        if float(np.linalg.norm(delta)) < MIN_MOVE_MM:
            return  # already there (e.g. camera centre already over the disc): nothing to send
        check = self.line_check(list(self.get_joints()), list(delta))
        if not check.ok:
            raise TaskStop(step, f"singularity guard on the line to {np.round(target, 1).tolist()}: {check.reason}")
        if check.near_singular:
            speed = min(speed, NEAR_SINGULAR_SPEED_MM_S)
        ok, reason = self.motion.move_linear(list(map(float, target)), list(self._rot), float(speed),
                                             f"{NAME} - {label}", PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC)
        if not ok:
            raise TaskStop(step, reason)

    def _measure_at(self, step, expected_xy, background=False):
        """Gates, then one measurement taken with the robot at ``expected_xy`` (capture Z)."""
        self._check_abort(step)
        if not self.wait_settled():
            raise TaskStop(step, "robot is not settled")
        if not self.kord_live():
            raise TaskStop(step, "no live direct KORD feedback")
        pos, rot = self._pose(step)
        expected = np.array([*expected_xy, self.cal.capture_tcp[2]], float)
        pos_err = float(np.linalg.norm(pos - expected))
        if pos_err > POSE_TOL_MM:
            raise TaskStop(step, f"robot is {pos_err:.2f} mm from the expected photo pose {np.round(expected, 2).tolist()}")
        rot_err = float(np.max(np.abs(_wrapped_deg(rot, self.cal.capture_rpy))))
        if rot_err > POSE_TOL_DEG:
            raise TaskStop(step, f"tool orientation {np.round(rot, 2).tolist()} differs {rot_err:.2f} deg from the "
                              f"calibration {np.round(self.cal.capture_rpy, 2).tolist()}")
        not_before = self.clock()
        try:
            frames = self.measure(not_before, FRAMES, background)
        except Exception as exc:  # noqa: BLE001 - camera/worker failure: stop, never move on
            self._check_abort(step)
            raise TaskStop(step, f"camera measurement failed: {exc}") from None
        self._check_abort(step)
        if background:
            self._background_gate(step, frames)
        try:
            m = self.summarizer(frames, self.cal, not_before=not_before)
        except MeasurementRejected as exc:
            raise TaskStop(step, str(exc)) from None
        s = solve(self.cal, m.pixel, pos[:2])
        # residual_mm: how far the disc still is from the camera centre (the verify pass/fail value)
        self.last = {"offset_mm": s.offset_mm.tolist(), "residual_mm": float(np.linalg.norm(s.from_camera_mm)),
                     "from_camera_mm": s.from_camera_mm.tolist(), "target": "camera_centre",
                     "pick_tcp": s.pick_tcp.tolist(), "pixel": m.pixel.tolist(), "spread_mm": m.spread_mm,
                     "image": m.image, "step": step}
        self._emit("measurement", step,
                   f"lệch dX {s.offset_mm[0]:+.1f} dY {s.offset_mm[1]:+.1f} mm, tâm {self.part_vi} cách tâm camera "
                   f"{self.last['residual_mm']:.2f} mm ({m.valid}/{m.total} khung, dao động {m.spread_mm:.2f} mm)")
        return s

    def _background_gate(self, step, frames):
        """The fixed machinery must look exactly as in the calibration photo (camera/pose unchanged)."""
        bg = next((f["background"] for f in frames if isinstance(f.get("background"), dict)), None)
        if bg is None:
            raise TaskStop(step, "no background check result from the camera")
        shift_px = bg.get("shift_px", (np.inf, np.inf))
        shift = shift_mm(self.cal, shift_px) if np.all(np.isfinite(shift_px)) else float("inf")
        match = float(bg.get("match", 0.0))
        if not (shift <= BACKGROUND_MAX_SHIFT_MM and match >= BACKGROUND_MIN_MATCH):
            raise TaskStop(step, f"fixed background differs from the calibration photo (shift {shift:.2f} mm, "
                              f"match {match:.2f}; allowed <= {BACKGROUND_MAX_SHIFT_MM:g} mm, >= "
                              f"{BACKGROUND_MIN_MATCH:g}): camera mount or capture pose changed — recalibrate")
        self._emit("background", step, f"nền cố định khớp: dịch {shift:.2f} mm, độ khớp {match:.2f}")

    def _limits(self, step, s):
        (x0, x1), (y0, y1) = self.cal.limits_x, self.cal.limits_y
        dx, dy = s.offset_mm
        if not (x0 <= dx <= x1 and y0 <= dy <= y1):
            raise TaskStop(step, f"{self.part} offset dX {dx:+.1f} / dY {dy:+.1f} mm outside the limits "
                              f"X [{x0:g}, {x1:+g}] / Y [{y0:g}, {y1:+g}] mm")

    # ------------------------------------------------------------------ run
    def run(self):
        step = "CAM_1_MOVEJOINT_CAPTURE"
        try:
            self._emit("started", step, "Camera pick started")
            step = self.descend(self.locate())
        except TaskStop as stop:
            status = "aborted" if stop.reason == "aborted" or self.aborted() else "failed"
            self._emit(status, stop.step, error=stop.reason)
            return TaskResult(status, stop.step, stop.reason)
        self._emit("completed", step, "at pick position")
        return TaskResult("completed", step, "at pick position")

    def locate(self):
        """CAM_1-4: capture pose, measure, camera centre over the part. Returns the PickSolution or raises TaskStop."""
        step = "CAM_1_MOVEJOINT_CAPTURE"
        self._emit("step_changed", step, "1/6  MoveJoint → tư thế chụp")
        self._check_abort(step)
        ok, reason = self.motion.move_joint(list(self.cal.capture_joints), self.speeds["joint_deg_s"],
                                            f"{NAME} - MOVEJOINT CAPTURE POSE")
        if not ok:
            raise TaskStop(step, reason)

        step = "CAM_2_MEASURE"
        self._emit("step_changed", step, "2/6  Chụp + nhận dạng ở tư thế chụp")
        _, rot = self._pose(step)
        self._rot = rot  # every MoveLinear keeps the orientation measured at the capture pose
        s = self._measure_at(step, self.cal.capture_tcp[:2], background=True)

        step = "CAM_3_LIMITS"
        self._emit("step_changed", step, "3/6  Kiểm tra giới hạn")
        self._limits(step, s)

        for n in range(1, VERIFY_MAX_ITER + 1):
            step = f"CAM_4_VERIFY_{n}"
            self._emit("step_changed", step,
                       f"4/6  Dịch ngang: tâm camera về tâm {self.part_vi} + chụp kiểm tra (lần {n})")
            target = s.verify_tcp
            self._linear(step, target, self.speeds["linear_mm_s"], f"MOVELINEAR VERIFY {n}")
            s = self._measure_at(step, target[:2])
            residual = float(np.linalg.norm(s.from_camera_mm))   # the part seen from the camera centre
            if residual > VERIFY_FAIL_MM:
                raise TaskStop(step, f"verify photo residual {residual:.1f} mm > {VERIFY_FAIL_MM:g} mm "
                                     "(camera moved or calibration wrong?)")
            self._limits(step, s)
            if residual <= VERIFY_PASS_MM:
                return s
        raise TaskStop(step, f"verify did not converge: still {residual:.2f} mm after {n} photos")

    def descend(self, s):
        """CAM_5-6: from above the part (after ``locate``) down to the pick point. Returns the last step name."""
        step = "CAM_5_APPROACH"
        self._emit("step_changed", step, "5/6  Chéo xuống điểm tiếp cận")
        self._linear(step, s.approach_tcp, self.speeds["linear_mm_s"], "MOVELINEAR APPROACH")

        step = "CAM_6_DESCEND"
        self._emit("step_changed", step, "6/6  Hạ thẳng xuống điểm gắp")
        self._linear(step, s.pick_tcp, self.speeds["descent_mm_s"], "MOVELINEAR DESCEND")
        return step
