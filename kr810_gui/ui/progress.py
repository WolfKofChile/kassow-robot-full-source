"""Progress rows of the running list and the error text of the status banner.

Pure presentation of the status the application emits (``process_run``,
``process_state``, ``process_step``, ``process_error``); never control flow.
No Qt, ROS, MQTT or filesystem.
"""

import re
from dataclasses import dataclass

_STEP_RE = re.compile(r"^QT_(\d+)_")
# Structured MQTT workflow event set by MqttWorkflow.on_done_published(False).
COMPLETION_FAILED_EVENT = "CONVON_PUBLISH_FAILED"


@dataclass(frozen=True)
class StepRow:
    title: str
    state: str                  # "pending" | "busy" | "ok" | "bad" | "warn"
    seconds: float = None       # how long it took / has been running
    detail: str = ""
    wait_sec: float = None      # total of the waiting bar, only while waiting for the sensor


def run_rows(status, now):
    """Rows of the current (or last) run; ``now`` is wall time like the start stamps."""
    run = (status or {}).get("process_run") or {}
    stopping = str((status or {}).get("process_state") or "").upper() == "ABORT_REQUESTED"
    rows = []
    for number, step in enumerate(run.get("steps") or (), 1):
        state, started, ended = step["state"], step.get("started"), step.get("ended")
        seconds = None if started is None else max(0.0, (now if ended is None else ended) - started)
        active = state in ("busy", "bad")
        waiting = state == "busy" and run.get("wait_sec") and number == 2 and not run.get("now")
        rows.append(StepRow(step["title"], "warn" if state == "busy" and stopping else state, seconds,
                            str(run.get("detail") or "") if active else "", run["wait_sec"] if waiting else None))
    return rows


def step_number(step):
    match = _STEP_RE.match(str(step or "").upper())
    return int(match.group(1)) if match else None


PREFLIGHT_TEXT = {
    "PREFLIGHT_STATE": "Preflight: không có trạng thái robot (SystemState)",
    "PREFLIGHT_KORD": "Preflight: không có phản hồi KORD trực tiếp",
    "PREFLIGHT_MOVEJOINT": "Preflight: dịch vụ MoveJoint chưa sẵn sàng",
    "PREFLIGHT_MOVELINEAR": "Preflight: dịch vụ MoveLinear chưa sẵn sàng",
    "PREFLIGHT_GRIPPER": "Preflight: dịch vụ gripper chưa sẵn sàng",
}


def describe_process_error(state, step, error, flow_event=""):
    """Return ``(Vietnamese headline, raw backend text)`` for the status banner."""
    state, step, error = str(state or "").upper(), str(step or ""), str(error or "")
    raw = f"{step}: {error}" if step else error
    if flow_event == COMPLETION_FAILED_EVENT:
        return "Robot đã hoàn tất, nhưng gửi tín hiệu hoàn tất MQTT thất bại", raw
    number = step_number(step)
    where = f" ở bước {number}" if number else ""
    if state == "ABORTED" and ("abort" in error.lower() or "DỪNG TÁC VỤ" in error):
        return f"Đã dừng theo yêu cầu DỪNG TÁC VỤ{where}", raw
    for key, text in PREFLIGHT_TEXT.items():
        if step.upper() == key or error.startswith(key):
            return text, raw
    if step.upper() == "INTERNAL":
        return "Lỗi nội bộ phần mềm — xem Nhật ký", raw
    if number:
        return f"Lỗi{where}: {error}", raw
    return (f"Lỗi: {error}" if error else "Tác vụ đã dừng"), raw
