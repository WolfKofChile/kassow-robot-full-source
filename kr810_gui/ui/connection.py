"""Header connection chips: ROS 2 (Kassow SystemState), KORD, MQTT, Teach Pendant speed.

Pure presentation of fields the application already emits. Pure module.
"""

from ..settings.motion import STATE_STALE_SEC


def _age(value):
    return None if value is None else float(value)


def _ros(status):
    if "system_state_age" not in status:
        return "—", "idle", "Chưa có dữ liệu trạng thái."
    age = _age(status.get("system_state_age"))
    mode = f"Chế độ robot: {status.get('robot_mode', '—')} · {status.get('robot_state', '—')}"
    if age is None:
        return "Chưa có", "bad", "Chưa nhận được Kassow SystemState (/kr/system/state).\n" + mode
    detail = f"Kassow SystemState cập nhật {age:.1f} s trước (giới hạn {STATE_STALE_SEC:.0f} s).\n{mode}"
    if age <= STATE_STALE_SEC:
        return "Live", "ok", detail
    return f"Mất {age:.0f} s", "bad", detail


def _kord(status):
    source = status.get("joint_source", "—")
    age = _age(status.get("joint_feedback_age"))
    age_text = "—" if age is None else f"{age * 1000:.0f} ms"
    tooltip = (
        "Phản hồi khớp trực tiếp từ robot (bắt buộc cho MoveJoint tự động).\n"
        f"Nguồn hiển thị khớp: {source} · mẫu mới nhất {age_text}"
    )
    if "kord_live" not in status:
        return "—", "idle", tooltip
    if status.get("kord_live"):
        return "Live", "ok", tooltip
    return "Chưa có", "warn", tooltip


def _mqtt(status):
    if "mqtt_connected" not in status:
        return "—", "idle", "Chưa có dữ liệu broker."
    if status.get("mqtt_connected"):
        return "Kết nối", "ok", "Đã kết nối broker MQTT."
    return "Mất kết nối", "bad", "Không kết nối được broker MQTT."


def _tp(status):
    tooltip = "Master Speed trên Teach Pendant (chỉ hiển thị, không phải giới hạn của ứng dụng)."
    pct = status.get("master_speed_pct")
    if pct is None:
        return "—", "idle", tooltip
    return f"{float(pct):.0f}%", "idle", tooltip


def connection_chips(status):
    """Return ``{key: (value, state, tooltip)}`` for ``ros``, ``kord``, ``mqtt`` and ``tp``."""
    status = status or {}
    return {"ros": _ros(status), "kord": _kord(status), "mqtt": _mqtt(status), "tp": _tp(status)}
