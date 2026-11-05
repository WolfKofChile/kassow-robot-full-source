"""Cycle progress rows (preflight + the five pick/place steps) and error copy.

Pure presentation helpers derived from the status dict the application
already emits (``process_state``, ``process_step``, ``process_error``). They
never influence control flow. Pure module: no Qt, ROS, MQTT or filesystem.
"""

import re
from dataclasses import dataclass

_STEP_RE = re.compile(r"^STEP_([1-5])_")
_LETTER_RE = re.compile(r"^STEP_([1-4])_[A-Z]+_([AB])(?:_|$)")
PREFLIGHT_STATES = {"STARTING", "MQTT_ROBOT_TASK"}
# Structured MQTT workflow event set by MqttWorkflow.on_done_published(False).
COMPLETION_FAILED_EVENT = "CONVON_PUBLISH_FAILED"
COMPLETION_TITLE = ("Gửi tín hiệu hoàn tất", "MQTT, chỉ sau khi robot hoàn tất")

SUB_ACTIONS = (
    ("DESCEND", "MoveLinear xuống trạm"),
    ("GRIP", "đang gắp (xung DO 1)"),
    ("RELEASE", "đang thả (xung DO 2)"),
    ("RETRACT", "MoveLinear nâng lên"),
    ("LINEAR", "MoveLinear"),
    ("MOVEJOINT", "MoveJoint"),
    ("HOME", "MoveJoint về HOME"),
)


@dataclass(frozen=True)
class StepRow:
    index: int
    title: str
    state: str  # "pending" | "busy" | "ok" | "bad" | "warn"
    detail: str = ""


def step_index(state):
    """0 for preflight, 1..5 for task steps, ``None`` otherwise."""
    key = str(state or "").strip().upper()
    if not key:
        return None
    if key in PREFLIGHT_STATES or key.startswith("PREFLIGHT"):
        return 0
    match = _STEP_RE.match(key)
    return int(match.group(1)) if match else None


def _letters(state, direction_hint):
    source, destination = ("B", "A") if direction_hint == "B_TO_A" else ("A", "B")
    match = _LETTER_RE.match(str(state or "").upper())
    if match:
        step, letter = int(match.group(1)), match.group(2)
        other = "B" if letter == "A" else "A"
        source, destination = (letter, other) if step <= 2 else (other, letter)
    return source, destination


def _titles(source, destination):
    return (
        ("Kiểm tra trước khi chạy", "trạng thái · KORD · dịch vụ"),
        (f"MoveJoint → {source}'", "di chuyển xa tới điểm tiếp cận"),
        (f"Gắp tại {source}", "xuống · GẮP · lên"),
        (f"MoveJoint {source}' → {destination}'", "mang vật"),
        (f"Thả tại {destination}", "xuống · THẢ · lên"),
        ("MoveJoint → HOME", "kết thúc chu trình"),
    )


def _sub_action(state):
    key = str(state or "").upper()
    for token, text in SUB_ACTIONS:
        if token in key:
            return text
    return ""


def _completion_row(status, motion_rows):
    flow_state = str(status.get("mqtt_flow_state") or "").upper()
    event = str(status.get("mqtt_flow_last_event") or "")
    title, detail = COMPLETION_TITLE
    if event == COMPLETION_FAILED_EVENT:
        row_state = "bad"
    elif flow_state == "DONE" and all(row.state == "ok" for row in motion_rows):
        row_state = "ok"
    else:
        row_state = "pending"
    return StepRow(6, title, row_state, detail)


def cycle_progress(status, direction_hint="A_TO_B", last_index=None, mqtt_cycle=False):
    """Rows for the current cycle.

    ``mqtt_cycle`` must say whether *this* cycle ran under the MQTT workflow.
    The ``mqtt_flow_*`` fields keep the last job's values after it ends, so
    they only describe the current cycle when the caller has established that
    (see ``ProgressPanel``, which latches it from ``mqtt_flow_active``).
    """
    status = status or {}
    rows = _motion_progress(status, direction_hint, last_index, mqtt_cycle)
    if mqtt_cycle:
        rows.append(_completion_row(status, rows))
    return rows


def _motion_progress(status, direction_hint, last_index, mqtt_cycle):
    state = str(status.get("process_state") or "IDLE").upper()
    step = str(status.get("process_step") or "")
    letter_source = state if _LETTER_RE.match(state) else step
    titles = _titles(*_letters(letter_source, direction_hint))

    current, mark = None, None
    robot_completed = (
        mqtt_cycle and state == "ERROR"
        and status.get("mqtt_flow_last_event") == COMPLETION_FAILED_EVENT
    )
    if state == "DONE" or robot_completed:
        return [StepRow(i, t, "ok", d) for i, (t, d) in enumerate(titles)]
    if state in ("ERROR", "ABORTED"):
        current, mark = step_index(step), "bad"
    elif state == "ABORT_REQUESTED":
        current, mark = last_index, "warn"
    else:
        current = step_index(state)
        mark = "busy" if current is not None else None

    rows = []
    for index, (title, detail) in enumerate(titles):
        if current is None:
            row_state = "pending"
        elif index < current:
            row_state = "ok"
        elif index == current:
            row_state = mark
            if mark == "busy":
                detail = _sub_action(state) or detail
        else:
            row_state = "pending"
        rows.append(StepRow(index, title, row_state, detail))
    return rows


PREFLIGHT_TEXT = {
    "PREFLIGHT_STATE": "Preflight: không có trạng thái robot (SystemState)",
    "PREFLIGHT_KORD": "Preflight: không có phản hồi KORD trực tiếp",
    "PREFLIGHT_MOVEJOINT": "Preflight: dịch vụ MoveJoint chưa sẵn sàng",
    "PREFLIGHT_MOVELINEAR": "Preflight: dịch vụ MoveLinear chưa sẵn sàng",
    "PREFLIGHT_GRIPPER": "Preflight: dịch vụ gripper chưa sẵn sàng",
}


def describe_process_error(state, step, error, flow_event=""):
    """Return ``(Vietnamese headline, raw backend text)`` for the status banner."""
    state = str(state or "").upper()
    step = str(step or "")
    error = str(error or "")
    raw = f"{step}: {error}" if step else error
    if flow_event == COMPLETION_FAILED_EVENT:
        return "Robot đã hoàn tất, nhưng gửi tín hiệu hoàn tất MQTT thất bại", raw
    if state == "ABORTED" and "abort" in error.lower():
        index = step_index(step)
        where = f" ở bước {index}/5" if index else ""
        return f"Đã dừng theo yêu cầu DỪNG TÁC VỤ{where}", raw
    if step.upper() in PREFLIGHT_TEXT:
        return PREFLIGHT_TEXT[step.upper()], raw
    if step.upper() == "INTERNAL":
        return "Lỗi nội bộ phần mềm — xem Nhật ký", raw
    index = step_index(step)
    if index:
        title = _titles(*_letters(step, "A_TO_B"))[index][0]
        return f"Lỗi ở bước {index}/5: {title}", raw
    return (f"Lỗi: {error}" if error else "Tác vụ đã dừng"), raw


class StepClock:
    """Measures how long each displayed step lasted (UI timing, not telemetry)."""

    def __init__(self):
        self._starts = {}
        self._ends = {}
        self._current = None
        self._stopped_at = None

    def update(self, index, now):
        if index is None or index == self._current:
            return
        if index == 0 or (self._current is not None and index < self._current):
            self._starts, self._ends = {}, {}
        if self._current is not None and self._current in self._starts:
            self._ends[self._current] = now
        self._starts[index] = now
        self._current = index
        self._stopped_at = None

    def stop(self, now):
        if self._current is not None and self._stopped_at is None:
            self._ends.setdefault(self._current, now)
            self._stopped_at = now
        self._current = None

    def durations(self, now):
        return {
            index: self._ends.get(index, now) - start
            for index, start in self._starts.items()
        }
