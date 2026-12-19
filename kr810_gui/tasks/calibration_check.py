"""Motion sequences of the calibration check (spec 2026-12-16 §5.4). Nothing is written here.

    scale   at the capture pose: photo, +20 X, photo, back, +20 Y, photo, back (MoveLinear at the capture Z)
    repeat  N x (MoveJoint HOME -> MoveJoint capture pose -> settle -> photo with the background check)

Every failed gate raises WizardStop(step, reason); ABORT is checked between moves.
"""

import numpy as np

from ..settings.camera_pick import FRAMES, POSE_TOL_DEG, POSE_TOL_MM, SCALE_SPEED_MM_S
from .camera_pick_wizard import WizardMotions, WizardStop, _wrapped_deg

NAME = "Kiểm tra hiệu chuẩn"


class CheckMotions(WizardMotions):
    def at_capture(self, step, capture_tcp, capture_rpy):
        pos, rot = self._pose(step)
        err = float(np.linalg.norm(pos - np.asarray(capture_tcp, float)))
        rot_err = float(np.max(np.abs(_wrapped_deg(rot, capture_rpy))))
        if err > POSE_TOL_MM or rot_err > POSE_TOL_DEG:
            raise WizardStop(step, f"robot is {err:.2f} mm / {rot_err:.2f}° from the capture pose "
                                   "(press 'Về tư thế chụp' first)")

    def scale(self, capture_tcp, capture_rpy, mm_per_px, move_mm):
        """``[(move, pixel)]`` for move 0, +X and +Y (the robot returns to the capture pose after each)."""
        step = "CHECK_SCALE"
        self.at_capture(step, capture_tcp, capture_rpy)
        capture = np.asarray(capture_tcp, float)
        out = [((0.0, 0.0), self._measure(step, capture, capture_rpy, mm_per_px).pixel)]
        for i, (dx, dy) in enumerate(((move_mm, 0.0), (0.0, move_mm)), 1):
            self._emit(step, f"Kiểm tra tỉ lệ {i}/2: dịch {dx:+g} X / {dy:+g} Y mm")
            target = capture + [dx, dy, 0.0]
            self._linear(step, target, capture_rpy, SCALE_SPEED_MM_S, f"MOVELINEAR CHECK {dx:+g}X {dy:+g}Y")
            out.append(((dx, dy), self._measure(step, target, capture_rpy, mm_per_px).pixel))
            self._linear(step, capture, capture_rpy, SCALE_SPEED_MM_S, "MOVELINEAR CHECK RETURN")
        return out

    def repeat(self, home_joints, capture_joints, speed_deg_s, count, photo):
        """``[{"tcp", "rpy", "frames"}]``; ``photo(not_before)`` returns the worker frames (with background)."""
        step = "CHECK_REPEAT"
        runs = []
        for i in range(1, int(count) + 1):
            for label, joints in (("HOME", home_joints), ("CAPTURE POSE", capture_joints)):
                self._abort(step)
                self._emit(step, f"Lặp lại {i}/{count}: về {'HOME' if label == 'HOME' else 'tư thế chụp'}")
                ok, reason = self.motion.move_joint(list(joints), float(speed_deg_s), f"{NAME} - MOVEJOINT {label}")
                if not ok:
                    raise WizardStop(step, reason)
            self._abort(step)
            if not self.wait_settled():
                raise WizardStop(step, "robot is not settled")
            if not self.kord_live():
                raise WizardStop(step, "no live direct KORD feedback")
            pos, rot = self._pose(step)
            not_before = self.clock()
            try:
                frames = photo(not_before)
            except Exception as exc:  # noqa: BLE001 - camera failure stops the check
                self._abort(step)
                raise WizardStop(step, f"camera measurement failed: {exc}") from None
            runs.append({"tcp": pos.tolist(), "rpy": rot.tolist(), "frames": frames, "not_before": not_before})
        return runs


__all__ = ["CheckMotions", "FRAMES", "NAME", "WizardStop"]
