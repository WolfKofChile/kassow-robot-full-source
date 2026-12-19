"""Operator-built processes: checks, gripper opening, warehouse commands, run and cell memory.

Spec docs/superpowers/specs/2026-12-11-process-lists-design.md section 5. The
run itself is tasks/process.py; the MQTT wait/completion rules stay in
application/mqtt_workflow.py. This class decides whether a run may start and
wires both together; every command still passes the core's ownership, ABORT
and APP ENABLE gates.

Order of a sensor run: confirm -> checks (nothing sent yet) -> open gripper
-> arm the wait -> send export (the warehouse brings the tray out) -> CONVOFF
-> checks again -> steps -> send RFID, then import (the tray goes back) -> CONVON.
Nothing is sent at the end unless every step finished. "Chạy ngay" skips commands and
sensor and publishes nothing. Commands: processes/warehouse.py (specs
2026-12-18-warehouse-cell-commands, 2026-12-19-warehouse-return-tray).
"""

import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from ..camera_pick.measurement import summarize, summarize_mold
from ..camera_pick.speeds import validate_speeds
from ..processes.cell_state import CellState
from ..mqtt.flow_config import normalize_payload
from ..processes.files import DataFileError
from ..processes.import_grip import ImportGrip
from ..processes.model import Process, check_process, full_steps, step_title, uses
from ..processes.store import ProcessStore
from ..processes.tray import UNKNOWN, Tray, choose_slots
from ..processes.warehouse import MODE_APP, Warehouse, WarehouseRepository
from ..robot.go_to import check_xyz_target
from ..settings.motion import GO_TO_MIN_Z_MM, HOME_JOINTS_DEG, START_POSE_TOLERANCE_DEG
from ..settings.process import (
    DROP_SLOW_SPEED_MM_S,
    HEIGHT_STEP_MM,
    IMPORT_GRIP_FILE,
    IMPORT_RELEASE_ABOVE_MM,
    IMPORT_STEP_BELOW_MM,
    IMPORT_TOUCH_WINDOW_MM,
    IMPORT_WARN_MM,
    TAKE_OFFSET_MAX_MM,
    TAKE_TEACH_DEG,
    TAKE_TEACH_XY_MM,
    TEACH_LIFT_SPEED_MM_S,
    TEST_JOINT_SPEED_DEG_S,
    TEST_LINEAR_SPEED_MM_S,
    TRAY_LIFT_MM,
    WAREHOUSE_MESSAGE_GAP_SEC,
)
from ..tasks.camera_pick import CameraPickTask
from ..tasks.pick_place import check_start_pose
from ..tasks.process import ProcessTask, clear_z, drop_error, height_error, predicted_touch_z
from ..telemetry import RecordingGripper
from .process_state import TERMINAL_PHASES, phase_of, start_blocked

KIND_VERB = {"export": "XUẤT HÀNG", "import": "NHẬP HÀNG", "normal": "CHẠY"}


@dataclass(frozen=True)
class RunPlan:
    """Everything one run uses, frozen when the operator pressed the button."""

    process: Process
    now: bool                   # "Chạy ngay": no commands, no sensor, no MQTT
    cell: tuple                 # (side, number) chosen by the operator, () = none
    cell_name: str              # "GR70", "" = none
    messages: tuple             # start: ((payload, label), ...) sent in order; () = the warehouse sends itself
    returns: tuple              # end of a completed run: RFID, import; () = the warehouse sends itself
    topic: str
    wait_sec: float
    speeds: dict
    slots: dict                 # {step index: slot name}
    tray: dict
    calibrations: dict          # {"disc"/"mold": CameraPickCalibration}
    take_offset_mm: object = None       # tray grip: Z lấy = slot Z + offset (None = not taught)
    release_z_mm: object = None         # IMPORT release Z in the mold (None = not taught)
    steps: list = field(default_factory=list)
    drop_trial: bool = False            # "Thử Nhập tới trên khuôn": stop above the mold, still holding

    @property
    def task_name(self):
        return f"Quy trình {self.process.name}"

    @property
    def titles(self):
        return [step_title(step, self.slots.get(i, "")) for i, step in enumerate(self.steps, 1)]

    def same_as(self, other):
        """The operator confirmed ``self``; ``other`` is what would run now."""
        return (self.process == other.process and self.slots == other.slots and self.messages == other.messages
                and self.returns == other.returns and self.cell_name == other.cell_name and self.topic == other.topic and self.tray == other.tray
                and self.take_offset_mm == other.take_offset_mm and self.release_z_mm == other.release_z_mm
                and self.drop_trial == other.drop_trial
                and {k: c.created for k, c in self.calibrations.items()}
                == {k: c.created for k, c in other.calibrations.items()})


class ProcessControl:
    def __init__(self, app, directory):
        self.app = app
        directory = Path(directory)
        self.store = ProcessStore(directory / "processes")
        self.tray = Tray(directory / "tray.json")
        self.cell = CellState(directory / "cell_state.json")
        self.import_grip = ImportGrip(directory / IMPORT_GRIP_FILE)
        self._warehouse_repository = WarehouseRepository(directory / "warehouse.json",
                                                         legacy_path=directory / "process_codes.json")
        self._lock = threading.Lock()
        self._run = None            # status dict of the current/last run
        self._running = False       # a robot task of this class is executing steps
        self._belt = ""             # set when the conveyor was restarted by someone else
        self.warehouse, self.warehouse_error = Warehouse(), ""

    def load_warehouse(self):
        """Read the warehouse settings (once the MQTT route is known)."""
        try:
            self.warehouse, self.warehouse_error = self._warehouse_repository.load(self.app.mqtt_flow_config), ""
        except DataFileError as exc:
            self.warehouse, self.warehouse_error = Warehouse(), str(exc)

    # ------------------------------------------------------------------ status
    def status(self):
        run = self._run
        if run is not None:
            ended = phase_of(self.app.process_state.state) in TERMINAL_PHASES
            run = {**run, "steps": [dict(s, state="bad") if ended and s["state"] == "busy" else dict(s)
                                    for s in run["steps"]]}
        return {
            "process_run": run,
            "cell": {
                "holding": self.cell.holding,
                "slots": {name: self.cell.slots().get(name, UNKNOWN) for name in self.tray.slots},
                "error": self.cell.error or self.tray.error or self.warehouse_error,
            },
            "import_grip": dict(self.import_grip.data, error=self.import_grip.error),
        }

    def busy(self):
        """A run is waiting or running, or another command owns the robot."""
        return (self._running or self.app.mqtt_workflow.is_active() or self.app._task_thread_active()
                or self.app._command_owner is not None)

    def on_reset(self):
        self._run = None       # the progress column is empty again

    def _start_run_status(self, plan):
        self._run = {"seq": (self._run or {}).get("seq", 0) + 1, "list": plan.process.name, "kind": plan.process.kind,
                     "code": plan.cell_name, "now": plan.now, "detail": "", "wait_sec": None,
                     "steps": [{"title": t, "state": "pending", "started": None, "ended": None} for t in plan.titles]}

    def _mark(self, index, state, detail=""):
        """Set the state of step ``index`` (1-based) and tell the GUI."""
        run = self._run
        if run is None or not 1 <= index <= len(run["steps"]):
            return
        step, now = run["steps"][index - 1], time.time()
        if state == "busy" and step["state"] != "busy":
            step["started"], step["ended"] = now, None
        elif state != "busy" and step["started"] is not None and step["ended"] is None:
            step["ended"] = now
        step["state"], run["detail"] = state, detail
        self.app._emit_status(force=True)

    def _refuse(self, reason):
        self.app._gui_log(f"Quy trình bị từ chối: {reason}")
        return False, reason

    # ------------------------------------------------------------------ editing
    def _edit(self, action):
        """Run a file change; refused while a run is waiting or running."""
        if self.busy():
            return self._refuse("không sửa được khi đang chờ hoặc đang chạy")
        try:
            result = action()
        except (DataFileError, OSError, ValueError) as exc:
            return self._refuse(str(exc))
        self.app._emit_status(force=True)
        return True, result

    def names(self):
        try:
            self.store.ensure_defaults()
            return self.store.names()
        except (DataFileError, OSError) as exc:
            self.app._gui_log(f"Không đọc được danh sách quy trình: {exc}")
            return []

    def load(self, name):
        """``(Process, "")`` or ``(None, reason)``."""
        try:
            return self.store.load(name), ""
        except (DataFileError, OSError) as exc:
            return None, str(exc)

    def save(self, process):
        return self._edit(lambda: self.store.save(process))

    def duplicate(self, process):
        return self._edit(lambda: self.store.duplicate(process))

    def delete(self, name):
        return self._edit(lambda: self.store.delete(name))

    def check(self, process):
        return check_process(process, len(self.tray.slots))

    def save_warehouse(self, data):
        def action():
            self.warehouse = self._warehouse_repository.save(data, self.app.mqtt_flow_config)
            self.warehouse_error = ""
        return self._edit(action)

    def _remember_cell(self, cell):
        """Convenience only: the run tab opens on this cell next time. A failure is logged, never fatal."""
        try:
            self.warehouse = self._warehouse_repository.remember_cell(self.warehouse, *cell)
        except (OSError, ValueError) as exc:
            self.app._gui_log(f"Không lưu được ô kho vừa dùng: {exc}")

    # ------------------------------------------------------------------ poses, tray slots
    def capture_pose(self):
        """``(pose, "")`` of the standing robot, or ``(None, reason)``."""
        app = self.app
        reason = app._robot_still()
        pose = app.get_current_tcp_pose()
        if reason or pose is None:
            return None, reason or "chưa có vị trí TCP"
        return {"joints": [float(v) for v in app.get_current_joint()],
                "tcp": {"pos": list(pose["pos"]), "rot": list(pose["rot"])}}, ""

    def test_point(self, pose):
        """MoveJoint to a taught point at the test speed (the GUI asked first)."""
        return self.app.go_to_joints(pose["joints"], TEST_JOINT_SPEED_DEG_S, self.app.get_current_joint())

    def teach_slot(self, name=None):
        """Save the pose as a slot's grip height, then lift 100 mm straight up and save that as well."""
        app = self.app
        if self.busy():
            return self._refuse("robot đang bận")
        name = name or self.tray.next_name()
        grip, reason = self.capture_pose()
        if grip is None:
            return self._refuse(reason)
        start = grip["tcp"]["pos"]
        target = [start[0], start[1], start[2] + TRAY_LIFT_MM]
        ok, reason = check_xyz_target(start, target, TEACH_LIFT_SPEED_MM_S)
        if not ok:
            return self._refuse(reason)

        def body():
            reason = app._go_to_ready()
            pose = app.get_current_tcp_pose()
            if reason or pose is None:
                return False, reason or "chưa có vị trí TCP"
            if max(abs(a - b) for a, b in zip(pose["pos"], start)) > 1.0:
                return False, "robot đã bị dời từ lúc bấm"
            ok, reason = self._straight(target, grip["tcp"]["rot"], TEACH_LIFT_SPEED_MM_S, f"Lưu ô {name}: nâng thẳng")
            if not ok:
                return False, f"chưa lưu ô {name}: {reason}"
            above, reason = self.capture_pose()
            if above is None:
                return False, f"chưa lưu ô {name}: {reason}"
            try:
                self.tray.set_slot(name, grip, above)
            except (DataFileError, OSError) as exc:
                return False, f"chưa lưu ô {name}: {exc}"
            app._gui_log(f"Đã lưu ô khay {name}")
            return True, ""
        return app._start_go_to("slot", body)

    def test_slot(self, name, part="place"):
        """Above the slot -> straight down to Z đặt ("place") or Z lấy ("take") -> straight up, gripper untouched."""
        app = self.app
        slot = self.tray.slots.get(name)
        if slot is None:
            return self._refuse(f"chưa dạy ô {name}")
        down = dict(slot["grip"]["tcp"])
        if part == "take":
            reason = self.import_grip.take_reason()
            if reason:
                return self._refuse(reason)
            down = {"pos": [*down["pos"][:2], down["pos"][2] + self.import_grip.offset], "rot": down["rot"]}
        if self.busy():
            return self._refuse("robot đang bận")
        starts = {"HOME": HOME_JOINTS_DEG, **{n: s["above"]["joints"] for n, s in self.tray.slots.items()}}
        near, nearest, error = check_start_pose(app.get_current_joint(), starts, START_POSE_TOLERANCE_DEG)
        if not near:
            return self._refuse(f"robot phải ở HOME hoặc ở trên một ô khay (đang cách {nearest} {error:.1f}°)")

        def body():
            reason = app._go_to_ready()
            if reason:
                return False, reason
            label = f"Thử {'lấy' if part == 'take' else 'đặt'} {name}"
            ok, reason = app._execute_move(list(slot["above"]["joints"]), TEST_JOINT_SPEED_DEG_S, label)
            for tcp in (down, slot["above"]["tcp"]):
                if not ok:
                    return False, reason
                ok, reason = self._straight(tcp["pos"], tcp["rot"], TEST_LINEAR_SPEED_MM_S, label)
            return ok, reason
        return app._start_go_to("slot", body)

    def _straight(self, target, rot, speed, name):
        """One checked MoveLinear inside a running command worker."""
        app = self.app
        reason = app._go_to_ready()
        pose = app.get_current_tcp_pose()
        if reason or pose is None:
            return False, reason or "chưa có vị trí TCP"
        if app._task_abort.is_set():
            return False, "đã bấm DỪNG TÁC VỤ"
        delta = [float(b) - float(a) for a, b in zip(pose["pos"], target)]
        check = app._go_to_path_check(app.get_current_joint(), [delta])
        if not check.ok:
            return False, f"đường đi không an toàn: {check.reason}"
        if app._task_abort.is_set():
            return False, "đã bấm DỪNG TÁC VỤ"
        return app._execute_linear_target(list(target), list(rot), float(speed), name, 30.0)

    def step_height(self, delta_mm, low_z, high_z, speed):
        """Raise/lower the tool a little, inside [low_z, high_z] (mold release height test)."""
        app = self.app
        pose = app.get_current_tcp_pose()
        if pose is None:
            return self._refuse("chưa có vị trí TCP")
        start = list(pose["pos"])
        target = [start[0], start[1], start[2] + float(delta_mm)]
        if not low_z - 0.05 <= target[2] <= high_z + 0.05:
            return self._refuse(f"Z {target[2]:.1f} ngoài khoảng {low_z:.1f}–{high_z:.1f} mm")
        if self.busy():
            return self._refuse("robot đang bận")

        def body():
            now = app.get_current_tcp_pose()
            if now is None or max(abs(a - b) for a, b in zip(now["pos"], start)) > 0.5:
                return False, "robot đã bị dời từ lúc bấm"
            return self._straight(target, pose["rot"], speed, "Thử độ cao")
        return app._start_go_to("height", body)

    def delete_slot(self, name):
        def action():
            self.tray.delete_slot(name)
            self.cell.forget_slot(name)
        return self._edit(action)

    def set_slot_state(self, name, state):
        """Operator correction: the application cannot see the tray."""
        if self.busy():
            return self._refuse("không sửa được khi đang chờ hoặc đang chạy")
        reason = self.cell.set_slot(name, state)
        if reason:
            return self._refuse(reason)
        self.app._emit_status(force=True)
        return True, ""

    # ------------------------------------------------------------------ IMPORT grip (spec 2026-12-16 §5.3)
    def take_offset_preview(self, name=None):
        """``(offset_mm, "")`` the robot's pose would teach at slot ``name``, or ``(None, reason)``. Nothing moves."""
        name = name or next(iter(self.tray.slots), "K1")
        slot = self.tray.slots.get(name)
        if slot is None:
            return None, f"chưa dạy ô {name}"
        if not self.cell.holding:
            return None, "bấm Đóng gripper trước (kẹp vật đúng như khi Nhập)"
        pose, reason = self.capture_pose()
        if pose is None:
            return None, reason
        grip = slot["grip"]["tcp"]
        xy = ((pose["tcp"]["pos"][0] - grip["pos"][0]) ** 2 + (pose["tcp"]["pos"][1] - grip["pos"][1]) ** 2) ** 0.5
        turned = max(abs((a - b + 180.0) % 360.0 - 180.0) for a, b in zip(pose["tcp"]["rot"], grip["rot"]))
        if xy > TAKE_TEACH_XY_MM or turned > TAKE_TEACH_DEG:
            return None, (f"robot cách ô {name} {xy:.1f} mm / {turned:.1f}° (tối đa {TAKE_TEACH_XY_MM:g} mm / "
                          f"{TAKE_TEACH_DEG:g}°): chỉ hạ/nâng thẳng trên ô")
        offset = pose["tcp"]["pos"][2] - grip["pos"][2]
        if abs(offset) > TAKE_OFFSET_MAX_MM:
            return None, f"chênh lệch {offset:+.1f} mm vượt ±{TAKE_OFFSET_MAX_MM:g} mm"
        return round(offset, 2), ""

    def teach_take_offset(self, name=None, expected=None):
        """Save Z lấy - Z đặt from the standing robot (no motion). ``expected``: the value the operator confirmed."""
        if self.busy():
            return self._refuse("robot đang bận")
        name = name or next(iter(self.tray.slots), "K1")
        offset, reason = self.take_offset_preview(name)
        if offset is None:
            return self._refuse(reason)
        if expected is not None and abs(offset - float(expected)) > 0.2:
            return self._refuse("robot đã dịch từ lúc hỏi: bấm lại")
        old = self.import_grip.offset
        try:
            self.import_grip.set_offset(offset, name)
        except (DataFileError, OSError) as exc:
            return self._refuse(str(exc))
        changed = old is not None and abs(old - offset) > 1e-9
        self.app._gui_log(f"Đã dạy kiểu kẹp khay ở {name}: chênh lệch {offset:+.2f} mm"
                          + ("; độ cao thả khi Nhập phải dạy lại" if changed else ""))
        self.app._emit_status(force=True)
        return True, ""

    def import_drop_heights(self):
        """Numbers of the card "Độ cao thả khi Nhập" (None without a mold calibration)."""
        cal, reason = self.app._camera_pick_calibration("mold")
        g = self.import_grip
        out = {"grip_z": None, "offset": g.offset, "predicted": None, "touch_z": g.touch_z, "release_z": g.release_z,
               "low": None, "high": None, "reason": "", "warn": "", "error": g.error}
        if cal is None:
            out["reason"] = f"hiệu chuẩn khuôn: {reason}"
            return out
        out["grip_z"] = float(cal.pick_tcp[2])
        if g.offset is None:
            out["reason"] = g.take_reason()
            return out
        touch = predicted_touch_z(cal, g.offset)
        out.update(predicted=touch, low=max(GO_TO_MIN_Z_MM, touch - IMPORT_STEP_BELOW_MM),
                   high=clear_z(cal) + max(0.0, g.offset), reason=g.drop_reason(cal.pick_tcp[2]))
        if not g.touch_valid(cal.pick_tcp[2]):
            out["touch_z"] = out["release_z"] = None
        elif abs(g.touch_z - touch) > IMPORT_WARN_MM:
            out["warn"] = f"Z chạm đáy lệch dự đoán {g.touch_z - touch:+.1f} mm"
        return out

    def step_import_height(self, delta_mm):
        """Release height test: 1 mm down/up between predicted - 5 mm (>= GO_TO_MIN_Z_MM) and the approach Z."""
        if abs(float(delta_mm)) > HEIGHT_STEP_MM:
            return self._refuse(f"mỗi lần tối đa {HEIGHT_STEP_MM:g} mm")
        h = self.import_drop_heights()
        if h["predicted"] is None:
            return self._refuse(h["reason"])
        return self.step_height(float(delta_mm), h["low"], h["high"], DROP_SLOW_SPEED_MM_S)

    def _standing_z(self):
        pose, reason = self.capture_pose()
        return (None, reason) if pose is None else (float(pose["tcp"]["pos"][2]), "")

    def save_import_touch(self):
        if self.busy():
            return self._refuse("không sửa được khi đang chờ hoặc đang chạy")
        h = self.import_drop_heights()
        if h["predicted"] is None:
            return self._refuse(h["reason"])
        z, reason = self._standing_z()
        if z is None:
            return self._refuse(reason)
        if abs(z - h["predicted"]) > IMPORT_TOUCH_WINDOW_MM:
            return self._refuse(f"Z {z:.1f} cách dự đoán {h['predicted']:.1f} hơn {IMPORT_TOUCH_WINDOW_MM:g} mm")
        try:
            self.import_grip.set_touch(z, h["grip_z"])
        except (DataFileError, OSError) as exc:
            return self._refuse(str(exc))
        self.app._gui_log(f"Độ cao thả khi Nhập: Z chạm đáy {z:.1f} (dự đoán {h['predicted']:.1f})")
        self.app._emit_status(force=True)
        return True, ""

    def save_import_release(self):
        if self.busy():
            return self._refuse("không sửa được khi đang chờ hoặc đang chạy")
        h = self.import_drop_heights()
        if h["touch_z"] is None:
            return self._refuse("lưu Z chạm đáy trước" if h["predicted"] is not None else h["reason"])
        z, reason = self._standing_z()
        if z is None:
            return self._refuse(reason)
        if not h["touch_z"] - 0.05 <= z <= h["touch_z"] + IMPORT_RELEASE_ABOVE_MM + 0.05:
            return self._refuse(f"Z thả phải trong {h['touch_z']:.1f}–{h['touch_z'] + IMPORT_RELEASE_ABOVE_MM:.1f} mm "
                                f"(đang {z:.1f})")
        try:
            self.import_grip.set_release(z)
        except (DataFileError, OSError) as exc:
            return self._refuse(str(exc))
        self.app._gui_log(f"Độ cao thả khi Nhập: Z thả {z:.1f} (cao hơn chạm đáy {z - h['touch_z']:.1f} mm)")
        self.app._emit_status(force=True)
        return True, ""

    def import_trial_plan(self, speeds=None):
        """Fixed sequence "Thử Nhập tới trên khuôn" as a RunPlan (no list, no code, no MQTT)."""
        app = self.app
        speeds, reason = validate_speeds(speeds)
        if speeds is None:
            return None, reason
        reason = self.import_grip.take_reason()
        if reason:
            return None, reason
        for error in (self.cell.error, self.tray.error):
            if error:
                return None, error
        process = Process("Thử Nhập tới trên khuôn", "normal",
                          [{"type": "camera_mold"}, {"type": "tray_take"}, {"type": "mold_drop"}])
        steps = full_steps(process)
        slots, reason = choose_slots(steps, list(self.tray.slots), self.cell.slots())
        if slots is None:
            return None, reason
        cal, reason = app._camera_pick_calibration("mold")
        if cal is None:
            return None, f"hiệu chuẩn khuôn: {reason}"
        return RunPlan(process=process, now=True, cell=(), cell_name="", messages=(), returns=(), topic="", wait_sec=0.0,
                       speeds=speeds,
                       slots=slots, tray={n: self.tray.slots[n] for n in slots.values()},
                       calibrations={"mold": cal}, take_offset_mm=self.import_grip.offset, release_z_mm=None,
                       steps=steps, drop_trial=True), ""

    def import_trial(self, plan):
        """Run the confirmed trial plan, with the gates of "Chạy ngay"."""
        app = self.app
        epoch = app._abort_epoch
        current, reason = self.import_trial_plan(plan.speeds)
        if current is None:
            return self._refuse(reason)
        if not plan.same_as(current):
            return self._refuse("ô khay, kiểu kẹp hoặc hiệu chuẩn vừa thay đổi: bấm lại")
        reason = self.gate(current)
        if reason:
            return self._refuse(reason)
        started = app._start_task_thread(lambda: self._run_task(current, open_first=True), current.task_name,
                                         epoch=epoch)
        return (True, "") if started else self._refuse("robot đang bận (xem Nhật ký)")

    # ------------------------------------------------------------------ "may be holding"
    def confirm_gripper_empty(self):
        if self.busy():
            return self._refuse("robot đang bận")
        reason = self.cell.clear_holding()
        if reason:
            return self._refuse(reason)
        self.app._gui_log("Người vận hành xác nhận gripper đã trống")
        self.app._emit_status(force=True)
        return True, ""

    def note_manual_gripper(self, closing):
        """Manual Open (after its acknowledgement) clears the note; manual Close sets it before the command."""
        reason = self.cell.set_holding("đóng gripper bằng tay") if closing else self.cell.clear_holding()
        if reason:
            self.app._gui_log(f"Không lưu được ghi nhận cầm vật: {reason}")
        self.app._emit_status(force=True)

    # ------------------------------------------------------------------ plan and gates
    def prepare(self, name, *, now, cell=None, speeds=None):
        """What pressing the button would run: ``(RunPlan, "")`` or ``(None, reason)``. Sends nothing."""
        app = self.app
        speeds, reason = validate_speeds(speeds)
        if speeds is None:
            return None, reason
        process, reason = self.load(name)
        if process is None:
            return None, reason
        now = bool(now) or process.kind == "normal"
        steps = full_steps(process)
        issues = self.check(process)
        if issues:
            return None, f"list “{name}” chưa chạy được. {issues[0]}"
        for error in (self.cell.error, self.tray.error):
            if error:
                return None, error
        slots, reason = choose_slots(steps, list(self.tray.slots), self.cell.slots())
        if slots is None:
            return None, reason
        warehouse, chosen, cell_name, messages, returns = self.warehouse, (), "", (), ()
        if not now:
            if self.warehouse_error:
                return None, self.warehouse_error
            if warehouse.mode == MODE_APP:
                if not warehouse.topic:
                    return None, "chưa nhập Topic gửi lệnh (tab MQTT → Kho)"
                if not cell:
                    return None, "chưa chọn ô kho"
                try:
                    chosen = (cell[0], cell[1])
                    cell_name = warehouse.cell(*chosen)
                    messages = warehouse.fetch_messages(*chosen)
                    returns = warehouse.return_messages(*chosen)
                except (TypeError, ValueError, IndexError):
                    return None, "ô kho không hợp lệ"
                route = app.mqtt_flow_config        # the conveyor signals may have changed since saving
                signals = {(route.trigger_topic, normalize_payload(route.trigger_payload)): "đã dừng",
                           (route.done_topic, normalize_payload(route.done_payload)): "chạy tiếp"}
                for payload, _label in messages + returns:
                    clash = signals.get((warehouse.topic, normalize_payload(payload)))
                    if clash:
                        return None, f"lệnh {payload} trùng tín hiệu băng tải “{clash}”"
        calibrations = {}
        for target, wanted in (("disc", uses(process, "camera_pick")),
                               ("mold", uses(process, "camera_mold", "mold_drop"))):
            if wanted:
                part = "vật" if target == "disc" else "khuôn"
                if not Path(app.camera_calibration_path(target)).exists():
                    tab = "Vật" if target == "disc" else "Khuôn"
                    return None, (f"chưa hiệu chuẩn {part}: tab Camera gắp → {tab} → làm đủ 5 bước hiệu chỉnh, "
                                  f"rồi chạy thử và bấm xác nhận")
                cal, reason = app._camera_pick_calibration(target)
                if cal is None:
                    return None, f"hiệu chuẩn {part} bị lỗi: {reason}"
                calibrations[target] = cal
        return RunPlan(process=process, now=now, cell=chosen, cell_name=cell_name, messages=messages,
                       returns=returns, topic=warehouse.topic if messages or returns else "", wait_sec=warehouse.wait_sec, speeds=speeds,
                       slots=slots, tray={n: self.tray.slots[n] for n in slots.values()}, calibrations=calibrations,
                       take_offset_mm=self.import_grip.offset, release_z_mm=self.import_grip.release_z,
                       steps=steps), ""

    def gate(self, plan):
        """Why ``plan`` may not start now, or ""."""
        app = self.app
        if not app.app_enabled:
            return "ĐIỀU KHIỂN đang tắt"
        state = app._process_snapshot().get("process_state", "IDLE")
        if start_blocked(state):
            return "cần bấm RESET tác vụ trước"
        if self.busy() or app.motion_busy or app.gripper_busy or app.camera_pick_wizard_busy():
            return "robot đang bận"
        if self.cell.holding:
            return "robot có thể đang cầm vật: lấy vật ra rồi bấm “Gripper đã trống”"
        reason = self.cell.check_writable()
        if reason:
            return reason
        reason = self.home_reason()
        if reason:
            return reason
        if plan.calibrations:
            if not app.camera_pick_enabled:
                return "camera chưa bật (KR810_CAMERA_PICK=1)"
            worker = app.camera_pick_worker_info()
            if worker["state"] != "ready":
                return f"camera chưa sẵn sàng: {worker['detail'] or worker['state']}"
            for target, cal in plan.calibrations.items():
                if not cal.verified:
                    return f"hiệu chuẩn {'vật' if target == 'disc' else 'khuôn'} chưa kiểm chứng (tab Camera gắp)"
                reason = height_error(cal)
                if reason:
                    return reason
        if uses(plan.process, "tray_take"):
            reason = self.import_grip.take_reason()
            if reason:
                return reason
        if uses(plan.process, "mold_drop") and not plan.drop_trial:
            cal = plan.calibrations["mold"]
            reason = self.import_grip.drop_reason(cal.pick_tcp[2]) or drop_error(cal, plan.take_offset_mm,
                                                                                 plan.release_z_mm)
            if reason:
                return reason
        if not plan.now and not app.mqtt_connected:
            return "MQTT chưa kết nối"
        return ""

    def home_reason(self):
        app = self.app
        if not app._joint_state_is_fresh():
            return "mất dữ liệu khớp"
        near, _, error = check_start_pose(app.get_current_joint(), {"HOME": HOME_JOINTS_DEG}, START_POSE_TOLERANCE_DEG)
        return "" if near else f"robot chưa ở HOME (lệch {error:.1f}°)"

    # ------------------------------------------------------------------ start
    def start(self, plan):
        """Run what the operator confirmed. Returns ``(accepted, reason)``; refused = nothing was sent."""
        app = self.app
        epoch = app._abort_epoch            # a later ABORT/RESET refuses the start
        current, reason = self.prepare(plan.process.name, now=plan.now, cell=plan.cell or None, speeds=plan.speeds)
        if current is None:
            return self._refuse(reason)
        if not plan.same_as(current):
            return self._refuse("list, ô khay, cài đặt kho hoặc hiệu chuẩn vừa thay đổi: bấm lại")
        plan = current              # freshly read: e.g. a calibration may no longer be verified
        reason = self.gate(plan)
        if reason:
            return self._refuse(reason)
        if plan.now:
            started = app._start_task_thread(lambda: self._run_task(plan, open_first=True), plan.task_name, epoch=epoch)
            return (True, "") if started else self._refuse("robot đang bận (xem Nhật ký)")

        token, conflict = app._try_acquire_command("manual", plan.task_name)
        if token is None:
            return self._refuse(conflict)
        if not app._begin_claimed(token, lambda: app._begin_manual_command(plan.task_name)):
            return self._refuse("đang có tác vụ khác")
        if app._abort_epoch is not epoch:
            app._release_command(token)
            return self._refuse("vừa bấm DỪNG TÁC VỤ hoặc RESET")

        def worker():
            try:
                self._open_and_arm(plan, token, epoch)
            except Exception as exc:  # never leave the cell half started
                app._mqtt_fail_flow(f"lỗi nội bộ: {exc}")
                self._fail_start(plan, "INTERNAL", f"{type(exc).__name__}: {exc}")
            finally:
                app._release_command(token)

        app._start_command_worker(token, worker, "process-start-worker")
        if plan.cell:
            self._remember_cell(plan.cell)
        return True, ""

    def _fail_start(self, plan, step, reason, index=1):
        """The run ended before the robot task: ERROR, or ABORTED when the operator stopped it."""
        app = self.app
        aborted = app._task_abort.is_set()
        self._mark(index, "bad")
        app._set_process_state("ABORTED" if aborted else "ERROR", step, reason)
        app._gui_log(f"✗ {plan.task_name}: {reason}")

    def _open_gripper(self, plan):
        """Preflight and the opening release. Returns "" or the reason it failed."""
        app = self.app
        app._set_process_state("STARTING", f"{plan.task_name}: kiểm tra trước khi chạy")
        self._mark(1, "busy", "kiểm tra")
        step, reason = app._preflight()
        if step is not None:
            return f"{step}: {reason}"
        self._mark(1, "busy", "mở gripper")
        ok, reason = app.gripper_controller.release()
        if not ok:
            return f"mở gripper: {reason}"
        self._mark(1, "ok")
        return ""

    def _open_and_arm(self, plan, token, epoch):
        app = self.app
        self._start_run_status(plan)
        reason = self._open_gripper(plan)
        if reason:
            return self._fail_start(plan, "QT_1_OPEN_GRIPPER", reason)
        app._set_process_state("MQTT_WAIT_CONVOFF", f"{plan.task_name}: chờ cảm biến")
        route = app.mqtt_flow_config
        # Waiting starts before the code is sent, so a fast answer is never missed. The claim ends together
        # with arming: from then on only this job's trigger (or ABORT/RESET) acts on the robot.
        with app._command_lock:
            armed, detail = False, "vừa bấm DỪNG TÁC VỤ hoặc RESET"
            if app._abort_epoch is epoch and app.app_enabled:
                armed, detail = app.mqtt_workflow.arm(
                    plan.process.kind, route, {"runner": lambda accepted: self._run_triggered(plan, accepted)},
                    timeout_sec=plan.wait_sec, task_name=plan.task_name)
                if armed and app._command_owner is token:
                    app._command_owner = None
        if armed and app._abort_epoch is not epoch:     # ABORT between the check and arming
            app.cancel_mqtt_process("operator_abort")
            return
        if not armed:
            return self._fail_start(plan, "QT_2_SEND_CODE", detail, index=2)
        run = self._run
        run["wait_sec"] = plan.wait_sec
        self._mark(2, "busy", f"gửi lệnh ô {plan.cell_name}…" if plan.messages else "chờ kho gửi lệnh")
        app._start_mqtt_flow_monitor()
        app._gui_log(f"{plan.task_name}: chờ {route.trigger_topic} = {route.trigger_payload} "
                     f"tối đa {plan.wait_sec:.0f} s (job {detail})")
        self._send_messages(plan, epoch)

    def _send_messages(self, plan, epoch):
        """The warehouse commands, in order. Stops at the first failure or after ABORT/RESET; the step detail
        claims a send only once every command went out."""
        app = self.app
        for index, (payload, label) in enumerate(plan.messages):
            if index:
                time.sleep(WAREHOUSE_MESSAGE_GAP_SEC)
            if app._abort_epoch is not epoch or not app.mqtt_workflow.is_active():
                app._gui_log("Không gửi tiếp lệnh kho (đã dừng)")
                self._mark(2, "busy", f"đã dừng: gửi {index}/{len(plan.messages)} lệnh kho")
                return
            sent = app.mqtt_connected and app._mqtt_publish_topic(plan.topic, payload, retain=False)
            if not sent:
                app._gui_log(f"✗ gửi lệnh kho thất bại: {plan.topic} -> {payload} ({label})")
                self._mark(2, "busy", f"gửi lệnh kho thất bại ({index}/{len(plan.messages)} đã gửi)")
                app._mqtt_fail_flow("gửi lệnh kho thất bại")
                return
            app._gui_log(f"MQTT gửi: {plan.topic} -> {payload} ({label})")
        if plan.messages:
            self._mark(2, "busy", f"đã gửi lệnh ô {plan.cell_name}")

    def _send_returns(self, plan, last):
        """RFID then import after the steps finished, before CONVON. "" = all sent (or none to send),
        "aborted" = ABORT/RESET stopped it, else the failure in Vietnamese."""
        app = self.app
        total = len(plan.returns)
        for index, (payload, label) in enumerate(plan.returns):
            if index:
                time.sleep(WAREHOUSE_MESSAGE_GAP_SEC)
            if app._task_abort.is_set() or not app.mqtt_workflow.is_active():
                app._gui_log(f"Không gửi tiếp lệnh trả khuôn (đã dừng, {index}/{total} đã gửi)")
                return "aborted"
            sent = app.mqtt_connected and app._mqtt_publish_topic(plan.topic, payload, retain=False)
            if not sent:
                reason = f"chưa trả khuôn về kho: gửi lệnh thất bại ({index}/{total} đã gửi)"
                app._gui_log(f"✗ {reason}: {plan.topic} -> {payload} ({label})")
                return reason
            app._gui_log(f"MQTT gửi: {plan.topic} -> {payload} ({label})")
            self._mark(last, "busy", f"trả khuôn ô {plan.cell_name}: đã gửi {index + 1}/{total}")
        return ""

    # ------------------------------------------------------------------ the robot task
    def _run_triggered(self, plan, accepted):
        """The job's CONVOFF arrived. ``(True, "")`` when the robot task started, else ``(False, reason)``."""
        epoch, job_id = accepted
        reason = "ĐIỀU KHIỂN đang tắt" if not self.app.app_enabled else self.home_reason()
        if reason:
            return False, reason
        self._mark(2, "ok")
        started = self.app._start_task_thread(lambda: self._run_task(plan, open_first=False), plan.task_name,
                                              epoch=epoch, mqtt_job_id=job_id)
        return started, "" if started else "robot đang bận hoặc vừa bấm DỪNG TÁC VỤ"

    def _run_task(self, plan, open_first):
        """Body of the task thread."""
        app = self.app
        self._belt = ""
        self._running = True
        try:
            status, step, reason, task = self._steps(plan, open_first)
        except Exception as exc:  # never leave the cell in a running state
            status, step, reason, task = "failed", "INTERNAL", f"{type(exc).__name__}: {exc}", None
        finally:
            self._running = False
        run = self._run
        if run is not None:
            for index, item in enumerate(run["steps"], 1):
                if item["state"] == "busy":
                    self._mark(index, "ok" if status == "completed" else "bad")
        if status == "completed" and plan.now:
            app._set_process_state("DONE", f"{plan.task_name}: xong")
            app._gui_log(f"✓ {plan.task_name}: xong (không gửi MQTT)")
            app._gui_completed(plan.task_name)
        elif status == "completed":
            last = len(plan.steps)
            self._mark(last, "busy", f"trả khuôn ô {plan.cell_name}…" if plan.returns else "")
            failure = self._send_returns(plan, last)
            if not failure and (app._task_abort.is_set() or not app.mqtt_workflow.is_active()):
                failure = "aborted late"        # ABORT landed after the last check: the commands went, no CONVON
            if failure:         # the telemetry cycle ends with what really happened
                aborted = failure in ("aborted", "aborted late")
                status, step = ("aborted" if aborted else "failed"), f"QT_{last}_RUN_BELT"
                reason = {"aborted": "đã dừng trước khi trả khuôn về kho",
                          "aborted late": "đã dừng sau khi gửi lệnh trả khuôn: chưa cho băng tải chạy"}.get(failure, failure)
            if failure in ("aborted", "aborted late"):
                self._mark(last, "bad", "đã dừng: chưa trả khuôn về kho" if failure == "aborted" else reason)
                app._set_process_state("ABORTED", f"QT_{last}_RUN_BELT", reason)
                app.cancel_mqtt_process("operator_abort")
            elif failure:
                self._mark(last, "bad", failure)
                app._set_process_state("ERROR", f"QT_{last}_RUN_BELT", failure)
                app._task_failed(plan.task_name, failure)
            else:
                app._set_process_state("DONE", f"{plan.task_name}: xong")
                app._task_completed(plan.task_name)     # publishes CONVON through the workflow
                done = app.mqtt_workflow.state.value == "DONE"
                self._mark(last, "ok" if done else "bad",
                           f"đã trả khuôn ô {plan.cell_name}" if plan.returns and done else "")
        elif status == "aborted":
            app._set_process_state("ABORTED", step, reason or "task aborted")
            app._gui_log(f"{plan.task_name} đã dừng ở {step}: {reason}")
        else:
            app._set_process_state("ERROR", step, reason)
            if plan.now:
                app._gui_log(f"✗ {plan.task_name} lỗi ở {step}: {reason}")
            else:
                app._task_failed(plan.task_name, f"{step}: {reason}")
        if task is not None and task.facts:
            app.telemetry.event("process_facts", **task.facts)
        app.telemetry.end_cycle(status, step, reason)
        app._emit_status(force=True)

    def _steps(self, plan, open_first):
        app = self.app
        if open_first:
            self._start_run_status(plan)
        self._start_telemetry(plan)
        if open_first:
            reason = self.home_reason() or self._open_gripper(plan)
            if reason:
                return "aborted" if app._task_abort.is_set() else "failed", "QT_1_OPEN_GRIPPER", reason, None
            first = 2
        else:
            app._set_process_state("STARTING", f"{plan.task_name}: kiểm tra trước khi chạy")
            step, reason = app._preflight()
            # The robot stood still while waiting; look again right before the first step.
            reason = f"{step}: {reason}" if step is not None else self.home_reason()
            if reason:
                return "aborted" if app._task_abort.is_set() else "failed", "QT_2_SEND_CODE", reason, None
            first = 3
        task = self._make_task(plan)
        result = task.run(first=first)
        return result.status, result.step, result.reason, task

    def _make_task(self, plan):
        app = self.app
        motion = app._camera_pick_recording_motion()

        def on_event(event):
            index = int(event.step.split("_")[1]) if event.step.startswith("QT_") else 0
            if event.kind == "step_changed":
                app._set_process_state(event.step, plan.titles[index - 1])
                app.telemetry.event("step", step=event.step, message=plan.titles[index - 1])
                self._mark(index, "busy")
            elif event.kind == "step_done":
                self._mark(index, "ok")
            elif event.kind == "detail":
                self._mark(index, "busy", event.message)

        def camera_task(target):
            cal = plan.calibrations[target]

            def on_camera(event):
                if event.kind == "measurement":
                    fields = {k: v for k, v in (task.last or {}).items() if k != "step"}
                    app.telemetry.event("camera_measurement", step=event.step, **fields)
                if event.kind in ("step_changed", "measurement"):
                    app._gui_log(f"{plan.task_name}: {event.message}")
                    busy = next((i for i, s in enumerate((self._run or {"steps": []})["steps"], 1)
                                 if s["state"] == "busy"), 0)
                    self._mark(busy, "busy", event.message)

            task = make_camera_task(app, cal, target, motion, plan.speeds, on_camera)
            return task

        return ProcessTask(
            plan.steps, motion=motion, gripper=RecordingGripper(app.gripper_controller, app.telemetry),
            home_joints=HOME_JOINTS_DEG, speeds=plan.speeds, points=plan.process.points, slots=plan.slots,
            tray=plan.tray, camera_task=camera_task, take_offset_mm=plan.take_offset_mm,
            release_z_mm=plan.release_z_mm, drop_trial=plan.drop_trial,
            get_tcp_pose=app.get_current_tcp_pose, get_joints=app.get_current_joint,
            wait_settled=app._camera_pick_wait_settled, line_check=app._camera_pick_line_check,
            aborted=app._task_abort.is_set, stop_reason=lambda: self._belt, on_event=on_event,
            set_holding=self.cell.set_holding, clear_holding=self.cell.clear_holding, set_slot=self.cell.set_slot)

    def _start_telemetry(self, plan):
        app = self.app
        workflow = app.mqtt_workflow.snapshot()
        app.telemetry.start_cycle(
            backend=app.backend_name, direction={"export": "EXPORT", "import": "IMPORT"}.get(plan.process.kind, "PROCESS"),
            task=plan.task_name, mode="manual" if plan.now else "mqtt", process=plan.process.kind,
            process_list=plan.process.name, code=plan.cell_name, tray_slots=list(plan.slots.values()),
            job_id="" if plan.now else workflow["mqtt_flow_job_id"],
            mqtt_timestamps={} if plan.now else app.mqtt_workflow.timestamps(),
            mqtt_route=app.mqtt_flow_config.to_dict(), joint_speed=plan.speeds["joint_deg_s"],
            linear_speed=plan.speeds["linear_mm_s"], descent_speed=plan.speeds["descent_mm_s"],
            home=list(HOME_JOINTS_DEG), points=plan.process.points, start_joints=app.get_current_joint(),
            master_speed_pct=app._get_master_speed(),
            calibrations={k: c.created for k, c in plan.calibrations.items()},
            take_offset_mm=plan.take_offset_mm, release_z_mm=plan.release_z_mm, drop_trial=plan.drop_trial)

    # ------------------------------------------------------------------ MQTT observer
    def on_belt_running(self):
        """A fresh "conveyor runs" message. While our robot is working it can only come from someone else."""
        if self._running and not self._belt:
            self._belt = "băng tải chạy lại khi robot đang làm"
            self.app._gui_log("Băng tải được cho chạy từ nơi khác: dừng trước bước kế tiếp")


def make_camera_task(app, cal, target, motion, speeds, on_event):
    """CameraPickTask wired to the application's camera, for a "disc" or an empty "mold"."""
    mold = target == "mold"
    return CameraPickTask(
        motion, cal,
        measure=lambda not_before, frames, background=False: app._camera_pick_frames(
            not_before, frames,
            {"image": str(cal.background_image), "rows": list(cal.background_rows)} if background else None),
        get_tcp_pose=app.get_current_tcp_pose, get_joints=app.get_current_joint,
        wait_settled=app._camera_pick_wait_settled, kord_live=app._camera_pick_kord_live,
        line_check=app._camera_pick_line_check, aborted=app._task_abort.is_set, on_event=on_event, speeds=speeds,
        summarizer=summarize_mold if mold else summarize, part="mold" if mold else "disc",
        part_vi="khuôn" if mold else "vật")
