"""Motion sequences of the camera-pick calibration wizard (spec 2026-12-09 §3).

Only the motion API and injected callables are used (no ROS/Qt/camera code):

    capture_reference  pick pose -> straight up -> MoveJoint capture -> 15 frames -> reference pixel
    measure_scale      +-10 mm X/Y at the capture Z (10 mm/s), photo at each, back -> px/mm fit

Every failed gate raises WizardStop(step, reason); nothing is written here.
"""

import time
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Optional

import numpy as np

from ..camera_pick.measurement import MeasurementRejected, summarize
from ..camera_pick.scale_fit import check_scale, fit_px_per_mm
from ..settings.camera_pick import (
    DESCENT_SPEED_MM_S,
    FRAMES,
    JOINT_SPEED_DEG_S,
    POSE_TOL_DEG,
    POSE_TOL_MM,
    SCALE_SPEED_MM_S,
)
from ..settings.motion import PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC
from .pick_place import TaskEvent

NAME = "Camera wizard"
SCALE_MOVES_MM = ((10.0, 0.0), (-10.0, 0.0), (0.0, 10.0), (0.0, -10.0))  # fallback when no plan is given


class WizardStop(Exception):
    def __init__(self, step, reason):
        super().__init__(reason)
        self.step, self.reason = step, reason


@dataclass(frozen=True)
class ReferenceResult:
    pixel: np.ndarray
    spread_mm: float
    image: Optional[str]


def _wrapped_deg(a, b):
    return (np.asarray(a, float) - np.asarray(b, float) + 180.0) % 360.0 - 180.0


class WizardMotions:
    def __init__(self, motion, *, measure, get_tcp_pose, get_joints, wait_settled, kord_live, line_check,
                 aborted, on_event, clock=time.time, summarizer=summarize):
        self.motion = motion
        self.measure = measure
        self.get_tcp_pose = get_tcp_pose
        self.get_joints = get_joints
        self.wait_settled = wait_settled
        self.kord_live = kord_live
        self.line_check = line_check
        self.aborted = aborted
        self.on_event = on_event
        self.clock = clock
        self.summarizer = summarizer

    # ------------------------------------------------------------------ helpers
    def _emit(self, step, message):
        self.on_event(TaskEvent("step_changed", step, message))

    def _abort(self, step):
        if self.aborted():
            raise WizardStop(step, "aborted")

    def _pose(self, step):
        pose = self.get_tcp_pose()
        if not pose:
            raise WizardStop(step, "controller TCP unavailable")
        return np.asarray(pose["pos"], float), np.asarray(pose["rot"], float)

    def _linear(self, step, target, rot, speed, label):
        self._abort(step)
        pos, _ = self._pose(step)
        delta = np.asarray(target, float) - pos
        if float(np.linalg.norm(delta)) >= 0.05:
            check = self.line_check(list(self.get_joints()), list(delta))
            if not check.ok:
                raise WizardStop(step, f"singularity guard: {check.reason}")
            ok, reason = self.motion.move_linear(list(map(float, target)), list(map(float, rot)), float(speed),
                                                 f"{NAME} - {label}", PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC)
            if not ok:
                raise WizardStop(step, reason)

    def _measure(self, step, expected_tcp, expected_rpy, mm_per_px):
        self._abort(step)
        if not self.wait_settled():
            raise WizardStop(step, "robot is not settled")
        if not self.kord_live():
            raise WizardStop(step, "no live direct KORD feedback")
        pos, rot = self._pose(step)
        err = float(np.linalg.norm(pos - np.asarray(expected_tcp, float)))
        if err > POSE_TOL_MM:
            raise WizardStop(step, f"robot is {err:.2f} mm from the expected photo pose")
        if float(np.max(np.abs(_wrapped_deg(rot, expected_rpy)))) > POSE_TOL_DEG:
            raise WizardStop(step, f"tool orientation {np.round(rot, 2).tolist()} differs from "
                                   f"{np.round(expected_rpy, 2).tolist()}")
        not_before = self.clock()
        try:
            frames = self.measure(not_before, FRAMES, False)
        except Exception as exc:  # noqa: BLE001 - camera failure stops the wizard step
            self._abort(step)
            raise WizardStop(step, f"camera measurement failed: {exc}") from None
        self._abort(step)
        try:
            return self.summarizer(frames, SimpleNamespace(mm_per_px=np.asarray(mm_per_px, float)), not_before=not_before)
        except MeasurementRejected as exc:
            raise WizardStop(step, str(exc)) from None

    # ------------------------------------------------------------------ sequences
    def capture_reference(self, pick_tcp, approach_z, capture_joints, capture_tcp, capture_rpy, mm_per_px):
        self._emit("WIZ_REFERENCE", "Nhấc thẳng lên → về tư thế chụp → chụp chuẩn")
        self.to_capture(pick_tcp, approach_z, capture_joints)
        return self.photo_reference(capture_tcp, capture_rpy, mm_per_px)

    def photo_reference(self, capture_tcp, capture_rpy, mm_per_px):
        """The reference photo, robot already at the capture pose."""
        m = self._measure("WIZ_REFERENCE", capture_tcp, capture_rpy, mm_per_px)
        return ReferenceResult(pixel=m.pixel, spread_mm=m.spread_mm, image=m.image)

    def to_capture(self, pick_tcp, approach_z, capture_joints):
        """Straight up from the recorded pick pose, then MoveJoint to the capture pose."""
        step = "WIZ_REFERENCE"
        self._emit(step, "Nhấc thẳng lên → về tư thế chụp")
        pos, rot = self._pose(step)
        err = float(np.linalg.norm(pos - np.asarray(pick_tcp, float)))
        if err > POSE_TOL_MM:
            raise WizardStop(step, f"robot is {err:.2f} mm from the recorded pick pose: save the pick pose again "
                                   "(the gripper must still be concentric with the disc)")
        self._linear(step, [pick_tcp[0], pick_tcp[1], approach_z], rot, DESCENT_SPEED_MM_S, "MOVELINEAR LIFT")
        self._abort(step)
        ok, reason = self.motion.move_joint(list(capture_joints), JOINT_SPEED_DEG_S, f"{NAME} - MOVEJOINT CAPTURE POSE")
        if not ok:
            raise WizardStop(step, reason)

    def measure_scale(self, capture_tcp, rot, ref_pixel, mm_per_px, moves=SCALE_MOVES_MM):
        """Move to each of ``moves`` (robot BASE XY mm from the capture pose) and back, photo at each."""
        step = "WIZ_SCALE"
        capture = np.asarray(capture_tcp, float)
        pos, _ = self._pose(step)
        err = float(np.linalg.norm(pos - capture))
        if err > POSE_TOL_MM:
            raise WizardStop(step, f"robot is {err:.2f} mm from the capture pose: capture the reference first")
        pixels = []
        moves = [tuple(map(float, m)) for m in moves]
        for i, (dx, dy) in enumerate(moves, 1):
            self._emit(step, f"Đo tỉ lệ {i}/{len(moves)}: dịch {dx:+g} X / {dy:+g} Y mm")
            target = capture + [dx, dy, 0.0]
            self._linear(step, target, rot, SCALE_SPEED_MM_S, f"MOVELINEAR SCALE {dx:+g}X {dy:+g}Y")
            pixels.append(self._measure(step, target, rot, mm_per_px).pixel)
            self._linear(step, capture, rot, SCALE_SPEED_MM_S, "MOVELINEAR SCALE RETURN")
        fit = fit_px_per_mm(moves, pixels, ref_pixel)
        reason = check_scale(fit)
        if reason:
            raise WizardStop(step, reason)
        return fit

    # ------------------------------------------------------------------ one pass, disc + mold (spec 2026-12-16 §5.2)
    def measure_scale_pair(self, capture_tcp, rot, refs, mm_per_px, moves):
        """Like ``measure_scale`` with ``summarizer`` = summarize_pair: one move set, two fits.

        ``refs`` = (disc pixel, mold pixel) at the capture pose; returns (disc fit, mold fit).
        """
        step = "WIZ_SCALE"
        capture = np.asarray(capture_tcp, float)
        pos, _ = self._pose(step)
        err = float(np.linalg.norm(pos - capture))
        if err > POSE_TOL_MM:
            raise WizardStop(step, f"robot is {err:.2f} mm from the capture pose: capture the reference first")
        discs, molds = [], []
        moves = [tuple(map(float, m)) for m in moves]
        for i, (dx, dy) in enumerate(moves, 1):
            self._emit(step, f"Đo tỉ lệ {i}/{len(moves)}: dịch {dx:+g} X / {dy:+g} Y mm (vật + khuôn)")
            target = capture + [dx, dy, 0.0]
            self._linear(step, target, rot, SCALE_SPEED_MM_S, f"MOVELINEAR SCALE {dx:+g}X {dy:+g}Y")
            m = self._measure(step, target, rot, mm_per_px)
            discs.append(m.pixel)
            molds.append(m.mold)
            self._linear(step, capture, rot, SCALE_SPEED_MM_S, "MOVELINEAR SCALE RETURN")
        fits = []
        for part, pixels, ref in (("disc", discs, refs[0]), ("mold", molds, refs[1])):
            fit = fit_px_per_mm(moves, pixels, ref)
            reason = check_scale(fit)
            if reason:
                raise WizardStop(step, f"{part}: {reason}")
            fits.append(fit)
        return tuple(fits)
