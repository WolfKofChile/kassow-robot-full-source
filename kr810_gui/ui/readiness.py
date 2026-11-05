"""Run-readiness rows for the "Điều kiện chạy" panel.

Display only. Every row mirrors a check that already exists in the
application (status fields, taught-point badges, ``validate_vertical_pair``,
``check_start_pose``). Nothing here decides whether the robot may move: the
start button, the confirmation dialog and the backend gates are unchanged.
Checks that only run in the backend preflight are shown as *pending*, never
as passed, and no row or summary ever claims the cell is "safe".

Pure module: no Qt, ROS, MQTT or filesystem.
"""

from dataclasses import dataclass

from ..application.process_state import phase_of, start_blocked, ProcessPhase
from ..settings.motion import STATE_STALE_SEC

POINT_ORDER = ("A", "A'", "B", "B'")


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
                 "Cổng phần mềm, không phải enable an toàn của robot.")


def _robot_state(status):
    label = "Trạng thái robot (SystemState)"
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
    label = "Phản hồi KORD trực tiếp"
    if "kord_live" not in status:
        return Check("kord", label, "pending", "Chưa có dữ liệu")
    if status.get("kord_live"):
        return Check("kord", label, "ok", "Live")
    return Check(
        "kord", label, "warn", "Chưa live",
        "Sẽ thử kết nối lại khi bắt đầu. Preflight chờ KORD tối đa vài giây; MoveJoint tự động không chạy nếu KORD không live.",
    )


def _points(points_ready):
    missing = [name for name in POINT_ORDER if not points_ready.get(name)]
    if not missing:
        return Check("points", "Đủ 4 điểm dạy", "ok", "A · A' · B · B'")
    return Check("points", "Đủ 4 điểm dạy", "bad", "Thiếu " + ", ".join(missing))


def _geometry(points_ready, geometry):
    label = "Hình học A/A' và B/B'"
    if any(not points_ready.get(name) for name in POINT_ORDER) or not geometry:
        return Check("geometry", label, "pending", "Cần đủ điểm dạy")
    failed = [name for name, (ok, _detail) in sorted(geometry.items()) if not ok]
    tooltip = "\n".join(f"{name}: {detail}" for name, (_ok, detail) in sorted(geometry.items()))
    if failed:
        return Check("geometry", label, "bad", "Chưa đạt ở " + ", ".join(failed), tooltip)
    return Check("geometry", label, "ok", "Đạt", tooltip)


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


def _start_pose(start_pose, status):
    label = "Vị trí xuất phát (HOME / điểm tiếp cận)"
    if joint_feedback_stale(status):
        # The pose cannot be verified; telling the operator to move the robot would be wrong.
        detail = "" if start_pose is None else str(start_pose[1])
        return Check("start_pose", label, "pending", "Thiếu phản hồi khớp",
                     "Chưa có phản hồi khớp mới nên chưa kiểm tra được.\n" + detail)
    if start_pose is None:
        return Check("start_pose", label, "pending", "Chưa kiểm tra được")
    ok, detail = start_pose
    if ok:
        return Check("start_pose", label, "ok", "Đạt", str(detail))
    return Check("start_pose", label, "bad", "Chưa đạt", "Đưa robot về HOME (tab Thủ công).\n" + str(detail))


def _task(status):
    label = "Không có tác vụ dở dang"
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


def evaluate_readiness(status, points_ready, geometry, start_pose, mode):
    """Return display rows; ``start_pose`` is ``(ok, detail)`` or ``None`` if unavailable."""
    status = status or {}
    points_ready = points_ready or {}
    geometry = geometry or {}
    checks = [
        _enable(status),
        _robot_state(status),
        _kord(status),
        _points(points_ready),
        _geometry(points_ready, geometry),
        _start_pose(start_pose, status),
        _task(status),
    ]
    if mode == "mqtt":
        checks.append(_mqtt(status))
    checks.append(Check(
        "services", "Dịch vụ chuyển động & gripper", "pending",
        "Khi bắt đầu",
        "Chỉ được kiểm tra trong preflight sau khi xác nhận chạy.",
    ))
    return checks


def summarize(checks):
    """Return ``(state, text)``; wording is about software conditions only."""
    checks = list(checks)
    bad = sum(1 for c in checks if c.state == "bad")
    warn = sum(1 for c in checks if c.state == "warn")
    known = [c for c in checks if c.state != "pending"]
    if any(c.key == "task" and c.state == "warn" for c in checks):
        return "busy", "Đang có tác vụ — theo dõi tiến trình ở cột trái"
    if bad:
        return "bad", f"Còn {bad} điều kiện chưa đạt"
    if not known or any(c.state == "pending" for c in checks if c.key != "services"):
        return "idle", "Chưa đủ dữ liệu để đánh giá"
    if warn:
        return "warn", f"Có thể bắt đầu — {warn} mục cần chú ý"
    return "ok", "Đủ điều kiện phần mềm — dịch vụ được kiểm tra khi bắt đầu"
