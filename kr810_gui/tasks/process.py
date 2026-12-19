"""Run the steps of one operator-built process (spec 2026-12-11-process-lists, sections 3.1 and 6.3).

Only the motion, gripper and camera-task APIs and injected callables are used
(no ROS, Qt, MQTT or files). Sending the code, waiting for the sensor and
restarting the conveyor belong to the application, which also decides whether
a run may start. A failed step stops where the robot is: nothing is lifted,
homed or released automatically.
"""

import time

import numpy as np

from ..settings.camera_pick import NEAR_SINGULAR_SPEED_MM_S, POSE_TOL_DEG, POSE_TOL_MM
from ..settings.motion import PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC
from ..settings.motion import GO_TO_MIN_Z_MM
from ..settings.process import (
    DROP_SLOW_MM,
    DROP_SLOW_SPEED_MM_S,
    IMPORT_RELEASE_ABOVE_MM,
    IMPORT_TOUCH_WINDOW_MM,
    IMPORT_TRIAL_ABOVE_MM,
    ITEM_CLEAR_MM,
    LINE_MAX_ROT_DEG,
)
from .camera_pick import MIN_MOVE_MM, TaskStop
from .pick_place import TaskEvent, TaskResult

NAME = "Quy trình"
ABORTED = "task aborted"
TRAY_POSE_TOL_MM = 2.0      # after the MoveJoint above a slot: the TCP must be where it was when taught
TRAY_POSE_TOL_DEG = 1.0
OUTSIDE_TYPES = frozenset({"send_code", "run_belt"})   # done by the application


def step_state(index, kind):
    """Process-state string of one step (any such string is a RUNNING state)."""
    return f"QT_{index}_{kind.upper()}"


def clear_z(cal):
    """Z at which an item gripped at the calibration's pick Z has left the mold."""
    return max(float(cal.approach_z), float(cal.pick_tcp[2]) + ITEM_CLEAR_MM)


def predicted_touch_z(cal, take_offset_mm):
    """Z where an item held with the tray grip touches the mold bottom (spec 2026-12-16 §9)."""
    return float(cal.pick_tcp[2]) + float(take_offset_mm)


def drop_error(cal, take_offset_mm, release_z_mm):
    """Why this mold calibration and taught release Z cannot be used to release an item, or ""."""
    reason = height_error(cal)
    if reason:
        return reason
    if release_z_mm is None:
        return "chưa dạy Z thả khi Nhập"
    touch = predicted_touch_z(cal, take_offset_mm)
    low = max(GO_TO_MIN_Z_MM, touch - IMPORT_TOUCH_WINDOW_MM)
    high = touch + IMPORT_TOUCH_WINDOW_MM + IMPORT_RELEASE_ABOVE_MM
    if not low <= float(release_z_mm) <= high:
        return f"Z thả {float(release_z_mm):.1f} ngoài {low:.1f}–{high:.1f} mm (dự đoán chạm đáy {touch:.1f}): dạy lại"
    return ""


def height_error(cal):
    if clear_z(cal) > float(cal.capture_tcp[2]):
        return (f"tư thế chụp (Z {float(cal.capture_tcp[2]):.0f}) thấp hơn độ cao vật ra khỏi khuôn "
                f"(Z {clear_z(cal):.0f}): hiệu chuẩn lại")
    return ""


def _turned(a, b):
    return float(np.max(np.abs((np.asarray(a, float) - np.asarray(b, float) + 180.0) % 360.0 - 180.0)))


class ProcessTask:
    def __init__(self, steps, *, motion, gripper, home_joints, speeds, points, slots, tray, camera_task,
                 get_tcp_pose, get_joints, wait_settled, line_check, aborted, stop_reason,
                 on_event, set_holding, clear_holding, set_slot, take_offset_mm=None, release_z_mm=None,
                 drop_trial=False, sleep=time.sleep, monotonic=time.monotonic):
        """``steps``: the full step list; ``slots``: {step index: slot name}; ``tray``: {name: {"grip", "above"}}.

        ``camera_task(target)`` makes the CameraPickTask for "disc" or "mold". ``stop_reason()`` is asked before
        every step (e.g. the conveyor started again). ``set_holding`` / ``clear_holding`` / ``set_slot`` persist
        what the cell may hold and return "" or a reason that stops the run.

        ``take_offset_mm``: "Lấy từ khay" grips at slot Z + offset (tray grip, spec 2026-12-16 §5.3); every height
        reached while holding with that grip is raised by max(0, offset). ``release_z_mm``: absolute release Z in
        the mold for the tray grip. ``drop_trial``: "Thả vào khuôn" stops IMPORT_TRIAL_ABOVE_MM above the
        predicted touch, still holding ("Thử Nhập tới trên khuôn").
        """
        self.steps = [dict(step) for step in steps]
        self.motion, self.gripper = motion, gripper
        self.home_joints = [float(v) for v in home_joints]
        self.speeds = dict(speeds)
        self.points, self.slots, self.tray = points, dict(slots), tray
        self.camera_task = camera_task
        self.take_offset_mm = None if take_offset_mm is None else float(take_offset_mm)
        self.release_z_mm = None if release_z_mm is None else float(release_z_mm)
        self.drop_trial = bool(drop_trial)
        self._grip_kind = None  # "tray" after "Lấy từ khay", "disc" after "Camera gắp vật", None when released
        self.get_tcp_pose, self.get_joints = get_tcp_pose, get_joints
        self.wait_settled, self.line_check = wait_settled, line_check
        self.aborted, self.stop_reason = aborted, stop_reason
        self.on_event = on_event
        self.set_holding, self.clear_holding, self.set_slot = set_holding, clear_holding, set_slot
        self.sleep, self.monotonic = sleep, monotonic
        self.facts = {}         # for telemetry: mold position, release Z
        self._mold = None       # (calibration, solution) of the last "Camera tìm khuôn"
        self._step = ""
        self._index = 0

    # ------------------------------------------------------------------ helpers
    def _emit(self, kind, message="", error=""):
        self.on_event(TaskEvent(kind, self._step, message, error))

    def _stop(self, reason):
        return TaskStop(self._step, reason)

    def _check(self):
        if self.aborted():
            raise self._stop(ABORTED)

    def _pose(self):
        pose = self.get_tcp_pose()
        if not pose:
            raise self._stop("không có vị trí TCP từ bộ điều khiển")
        return np.asarray(pose["pos"], float), np.asarray(pose["rot"], float)

    def _joint(self, target, label):
        self._check()
        ok, reason = self.motion.move_joint(list(target), self.speeds["joint_deg_s"], f"{NAME} - {label}")
        if not ok:
            raise self._stop(reason)

    def _linear(self, target, rot, speed, label):
        self._check()
        pos, _ = self._pose()
        delta = np.asarray(target, float) - pos
        if float(np.linalg.norm(delta)) < MIN_MOVE_MM:
            return
        check = self.line_check(list(self.get_joints()), list(delta))
        if not check.ok:
            raise self._stop(f"đường thẳng tới {np.round(target, 1).tolist()} không an toàn: {check.reason}")
        if check.near_singular:
            speed = min(speed, NEAR_SINGULAR_SPEED_MM_S)
        self._check()
        ok, reason = self.motion.move_linear([float(v) for v in target], [float(v) for v in rot], float(speed),
                                             f"{NAME} - {label}", PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC)
        if not ok:
            raise self._stop(reason)

    def _saved(self, reason):
        if reason:
            raise self._stop(reason)

    def _grip(self):
        self._check()
        self._saved(self.set_holding(self._step))   # before the command: it may hold an item from now on
        self._emit("detail", "đóng gripper")
        ok, reason = self.gripper.grip()
        if not ok:
            raise self._stop(f"đóng gripper: {reason}")

    def _release(self):
        self._check()
        self._emit("detail", "mở gripper")
        ok, reason = self.gripper.release()
        if not ok:
            raise self._stop(f"mở gripper: {reason}")
        self._grip_kind = None
        self._saved(self.clear_holding())

    def _extra(self):
        """Raise of every safe height while holding with the tray grip (the item hangs lower)."""
        return max(0.0, self.take_offset_mm or 0.0) if self._grip_kind == "tray" else 0.0

    # ------------------------------------------------------------------ run
    def run(self, first=1):
        """Run the steps from position ``first`` (1-based)."""
        for index, step in enumerate(self.steps, 1):
            kind = step["type"]
            if index < first or kind in OUTSIDE_TYPES:
                continue
            self._index, self._step = index, step_state(index, kind)
            try:
                self._check()
                reason = self.stop_reason()
                if reason:
                    raise self._stop(reason)
                self._emit("step_changed")
                getattr(self, f"_do_{kind}")(step)
            except TaskStop as stop:
                reason = stop.reason if stop.step == self._step else f"{stop.step}: {stop.reason}"
                return TaskResult("aborted" if self.aborted() else "failed", self._step, reason)
            self._emit("step_done")
        reason = self.stop_reason()
        if self.aborted() or reason:
            return TaskResult("aborted" if self.aborted() else "failed", self._step, reason or ABORTED)
        return TaskResult("completed", self._step, "")

    # ------------------------------------------------------------------ steps
    def _do_open_gripper(self, _step):
        self._release()

    def _do_close_gripper(self, _step):
        self._grip()

    def _do_wait(self, step):
        end = self.monotonic() + float(step["seconds"])
        while True:
            self._check()
            left = end - self.monotonic()
            if left <= 0:
                return
            self.sleep(min(0.1, left))

    def _do_home(self, _step):
        self._joint(self.home_joints, "MOVEJOINT HOME")

    def _do_point_joint(self, step):
        self._joint(self.points[step["point"]]["joints"], f"MOVEJOINT {step['point']}")

    def _do_point_linear(self, step):
        tcp = self.points[step["point"]]["tcp"]
        _, rot = self._pose()
        turned = _turned(rot, tcp["rot"])
        if turned > LINE_MAX_ROT_DEG:
            raise self._stop(f"hướng tool khác điểm {step['point']} {turned:.1f}° (tối đa {LINE_MAX_ROT_DEG:g}°): "
                             "dùng “Tới điểm (khớp)”")
        self._linear(tcp["pos"], tcp["rot"], self.speeds["linear_mm_s"], f"MOVELINEAR {step['point']}")

    def _do_lift(self, step):
        pos, rot = self._pose()
        self._linear(pos + [0.0, 0.0, float(step["mm"])], rot, self.speeds["descent_mm_s"], "MOVELINEAR LIFT")

    # -- tray
    def _above_slot(self, slot):
        above = slot["above"]
        self._joint(above["joints"], "MOVEJOINT TRAY")
        pos, rot = self._pose()
        off = float(np.linalg.norm(pos - np.asarray(above["tcp"]["pos"], float)))
        turned = _turned(rot, above["tcp"]["rot"])
        if off > TRAY_POSE_TOL_MM or turned > TRAY_POSE_TOL_DEG:
            raise self._stop(f"TCP lệch {off:.1f} mm / {turned:.1f}° so với lúc dạy ô khay (đổi tool hoặc TCP?): "
                             "dạy lại ô")

    def _tray(self, act, done_state, take=False):
        name = self.slots[self._index]
        slot = self.tray[name]
        grip, above = slot["grip"]["tcp"], slot["above"]["tcp"]
        target = list(grip["pos"])
        if take:
            if self.take_offset_mm is None:
                raise self._stop("chưa dạy kiểu kẹp khay (Z lấy)")
            target[2] += self.take_offset_mm
        self._saved(self.set_slot(name, "unknown"))
        self._emit("detail", f"tới trên ô {name}")
        self._above_slot(slot)
        self._emit("detail", f"hạ xuống ô {name}" + (f" (Z lấy {target[2]:.1f})" if take else ""))
        self._linear(target, grip["rot"], self.speeds["descent_mm_s"], f"MOVELINEAR {name} DOWN")
        act()
        if take:
            self._grip_kind = "tray"
        self._saved(self.set_slot(name, done_state))
        self._emit("detail", "nâng lên")
        up = list(above["pos"])
        up[2] += self._extra()
        self._linear(up, above["rot"], self.speeds["descent_mm_s"], f"MOVELINEAR {name} UP")

    def _do_tray_take(self, _step):
        self._tray(self._grip, "empty", take=True)

    def _do_tray_place(self, _step):
        self._tray(self._release, "full")

    # -- camera
    def _do_camera_pick(self, _step):
        task = self.camera_task("disc")
        cal = task.cal
        solution = task.locate()
        task.descend(solution)
        _, rot = self._pose()
        self._grip()
        self._grip_kind = "disc"
        self._emit("detail", "nâng vật lên")
        x, y = solution.pick_tcp[:2]
        self._linear([x, y, clear_z(cal)], rot, self.speeds["descent_mm_s"], "MOVELINEAR LIFT")
        self._linear(cal.capture_tcp, rot, self.speeds["linear_mm_s"], "MOVELINEAR CAPTURE")

    def _do_camera_mold(self, _step):
        task = self.camera_task("mold")
        solution = task.locate()
        self._mold = (task.cal, solution)
        self.facts["mold_xy_mm"] = [round(float(v), 2) for v in solution.pick_tcp[:2]]

    def _do_mold_drop(self, _step):
        if self._mold is None:
            raise self._stop("chưa tìm thấy khuôn")
        cal, solution = self._mold
        self._mold = None       # used once: it holds an item after this
        if self._grip_kind != "tray":
            raise self._stop("độ cao thả chỉ dạy cho vật lấy từ khay: thả vào khuôn phải sau bước Lấy từ khay")
        x, y, _ = (float(v) for v in solution.pick_tcp)
        touch = predicted_touch_z(cal, self.take_offset_mm)
        if self.drop_trial:
            reason = height_error(cal)
            z_drop = touch + IMPORT_TRIAL_ABOVE_MM
        else:
            reason = drop_error(cal, self.take_offset_mm, self.release_z_mm)
            z_drop = self.release_z_mm
        if reason:
            raise self._stop(reason)
        z_above = clear_z(cal) + self._extra()
        self.facts["drop_z_mm"] = round(z_drop, 2)

        self._emit("detail", "về tư thế chụp")
        self._joint(cal.capture_joints, "MOVEJOINT CAPTURE")
        self._check()
        if not self.wait_settled():
            raise self._stop("robot chưa đứng yên")
        pos, rot = self._pose()
        off, turned = float(np.linalg.norm(pos - cal.capture_tcp)), _turned(rot, cal.capture_rpy)
        if off > POSE_TOL_MM or turned > POSE_TOL_DEG:
            raise self._stop(f"robot lệch tư thế chụp {off:.2f} mm / {turned:.2f}°")
        self._emit("detail", "tới trên khuôn")
        self._linear([x, y, z_above], rot, self.speeds["linear_mm_s"], "MOVELINEAR MOLD APPROACH")
        self._emit("detail", "hạ xuống khuôn")
        if self.drop_trial:
            self._linear([x, y, z_drop], rot, self.speeds["descent_mm_s"], "MOVELINEAR MOLD TRIAL DOWN")
            self._emit("detail", f"DỪNG ở Z {z_drop:.1f} (dự đoán chạm đáy {touch:.1f} + {IMPORT_TRIAL_ABOVE_MM:g}), "
                                 "vẫn cầm vật: dùng Hạ/Nâng 1 mm")
            return
        self._linear([x, y, z_drop + DROP_SLOW_MM], rot, self.speeds["descent_mm_s"], "MOVELINEAR MOLD DOWN")
        self._emit("detail", f"hạ chậm {DROP_SLOW_SPEED_MM_S:g} mm/s · Z {z_drop + DROP_SLOW_MM:.0f} → {z_drop:.0f}")
        self._linear([x, y, z_drop], rot, DROP_SLOW_SPEED_MM_S, "MOVELINEAR MOLD SLOW")
        self._release()
        self._emit("detail", "nâng lên")
        self._linear([x, y, z_above], rot, self.speeds["descent_mm_s"], "MOVELINEAR MOLD UP")
        self._linear(cal.capture_tcp, rot, self.speeds["linear_mm_s"], "MOVELINEAR CAPTURE")
