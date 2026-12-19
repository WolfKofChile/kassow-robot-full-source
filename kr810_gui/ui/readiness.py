"""Run-readiness rows for the "Điều kiện chạy" panel.

Display only. Every row mirrors a check that already exists in the
application (status fields, ``ProcessControl.prepare``, the HOME check). Nothing here decides whether the robot may move: the
start button, the confirmation dialog and the backend gates are unchanged.
Checks that only run in the backend preflight are shown as *pending*, never
as passed, and no row or summary ever claims the cell is "safe".

Pure module: no Qt, ROS, MQTT or filesystem.
"""

from dataclasses import dataclass

from ..application.process_state import phase_of, start_blocked, ProcessPhase
from ..settings.motion import STATE_STALE_SEC


@dataclass(frozen=True)
class Check:
    key: str
    label: str
    state: str  # "ok" | "warn" | "bad" | "pending"
    detail: str
    tooltip: str = ""


def _enable(status):
    if status.get("app_enabled"):
        return Check("enable", "ĐIỀU KHIỂN bật", "ok", "Đang bật")
    return Check("enable", "ĐIỀU KHIỂN bật", "bad", "Đang tắt",
                 "Không phải enable an toàn.")


def _robot_state(status):
    label = "Trạng thái robot"
    if "system_state_age" not in status:
        return Check("robot_state", label, "pending", "Chưa có dữ liệu")
    age = status.get("system_state_age")
    if age is None:
        return Check("robot_state", label, "bad", "Chưa nhận được")
    age = float(age)
    if age <= STATE_STALE_SEC:
        return Check("robot_state", label, "ok", f"{age:.1f} s trước")
    return Check("robot_state", label, "bad", f"Cũ {age:.0f} s", f"Giới hạn {STATE_STALE_SEC:.0f} s")


def _kord(status):
    label = "KORD"
    if "kord_live" not in status:
        return Check("kord", label, "pending", "Chưa có dữ liệu")
    if status.get("kord_live"):
        return Check("kord", label, "ok", "Live")
    return Check(
        "kord", label, "warn", "Chưa live",
        "Sẽ thử lại khi bắt đầu; không có KORD thì không chạy.",
    )


def joint_feedback_stale(status):
    """Same freshness rule as RobotApplication._joint_state_is_fresh, from the status field.

    ``joint_feedback_age`` is the age of the sample check_start_pose reads. A
    missing key (older backend) means "unknown" and leaves the check result as is.
    """
    if "joint_feedback_age" not in status:
        return False
    age = status.get("joint_feedback_age")
    try:
        return age is None or float(age) > STATE_STALE_SEC
    except (TypeError, ValueError):
        return True  # an unreadable age cannot prove fresh feedback


def _home(reason, status):
    label = "Robot ở HOME"
    if joint_feedback_stale(status):
        # The pose cannot be verified; telling the operator to move the robot would be wrong.
        return Check("home", label, "pending", "Thiếu phản hồi khớp", "Chưa có phản hồi khớp mới nên chưa kiểm tra được.")
    if reason is None:
        return Check("home", label, "pending", "Chưa kiểm tra được")
    if reason:
        return Check("home", label, "bad", "Chưa ở HOME", "Đưa robot về HOME (tab Thủ công).\n" + str(reason))
    return Check("home", label, "ok", "Đạt")


def _gripper(status):
    cell = status.get("cell") or {}
    if cell.get("holding"):
        return Check("gripper", "Gripper trống", "bad", "Có thể đang cầm vật",
                     "Lấy vật ra rồi bấm “Gripper đã trống” ở cột bên trái.")
    return Check("gripper", "Gripper trống", "ok", "Không có ghi nhận")


def _list(reason):
    if reason:
        return Check("list", "Quy trình", "bad", "Chưa chạy được", str(reason))
    return Check("list", "Quy trình", "ok", "Đạt")


def _camera(reason):
    if reason:
        return Check("camera", "Camera", "bad", "Chưa dùng được", str(reason))
    return Check("camera", "Camera", "ok", "Sẵn sàng")


def _task(status):
    label = "Tác vụ trước"
    if "process_state" not in status:
        return Check("task", label, "pending", "Chưa có dữ liệu")
    state = str(status.get("process_state") or "IDLE")
    if start_blocked(state):
        return Check("task", label, "bad", "Cần RESET", state)
    if phase_of(state) not in (ProcessPhase.IDLE, ProcessPhase.DONE):
        return Check("task", label, "warn", "Đang có tác vụ", state)
    return Check("task", label, "ok", "Không có", state)


def _mqtt(status):
    if status.get("mqtt_connected"):
        return Check("mqtt", "Broker MQTT", "ok", "Đã kết nối")
    return Check("mqtt", "Broker MQTT", "bad", "Mất kết nối")


def evaluate_readiness(status, *, home=None, list_reason="", camera=None, mqtt=False):
    """Display rows. ``home``: "" = at HOME, None = unknown; ``camera``: None = not needed by the list."""
    status = status or {}
    checks = [
        _enable(status),
        _robot_state(status),
        _kord(status),
        _home(home, status),
        _gripper(status),
        _task(status),
        _list(list_reason),
    ]
    if camera is not None:
        checks.append(_camera(camera))
    if mqtt:
        checks.append(_mqtt(status))
    checks.append(Check(
        "services", "Dịch vụ robot", "pending",
        "Khi bắt đầu",
        "Kiểm tra khi bắt đầu chạy.",
    ))
    return checks


def summarize(checks):
    """Return ``(state, text)``; wording is about software conditions only."""
    checks = list(checks)
    bad = sum(1 for c in checks if c.state == "bad")
    warn = sum(1 for c in checks if c.state == "warn")
    known = [c for c in checks if c.state != "pending"]
    if any(c.key == "task" and c.state == "warn" for c in checks):
        return "busy", "Đang có tác vụ"
    if bad:
        return "bad", f"{bad} điều kiện chưa đạt"
    if not known or any(c.state == "pending" for c in checks if c.key != "services"):
        return "idle", "Chưa đủ dữ liệu"
    if warn:
        return "warn", f"Có thể bắt đầu · {warn} mục cần chú ý"
    return "ok", "Đủ điều kiện phần mềm"
