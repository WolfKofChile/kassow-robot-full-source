"""Strict validation for MQTT messages that can advance robot interlocks."""

import math
import re
import time
from dataclasses import dataclass

from ..settings.mqtt import (
    EVENT_CONVEYOR_STOPPED,
    EVENT_ITEM_AT_STATION,
    MQTT_CONVEYOR_TOPIC,
    MQTT_INTERLOCK_FUTURE_TOLERANCE_SEC,
    MQTT_INTERLOCK_MAX_AGE_SEC,
    MQTT_SENSOR_TOPIC,
)
from .protocol import event_for_process


JOB_ID_PATTERN = re.compile(r"^(EXP|IMP)_\d{8}_\d{6}$")


@dataclass(frozen=True)
class InterlockValidation:
    accepted: bool
    reason: str
    event: str = ""
    fingerprint: tuple = ()


def validate_job_id(job_id, process=None):
    value = str(job_id or "").strip()
    match = JOB_ID_PATTERN.fullmatch(value)
    if match is None:
        return False
    if process is None:
        return True
    expected_prefix = "EXP" if str(process).strip().lower() == "export" else "IMP"
    return match.group(1) == expected_prefix


def expected_interlock(process, state):
    process_key = str(process).strip().lower()
    table = {
        "WAIT_READY": (MQTT_SENSOR_TOPIC, event_for_process(process_key, "ready")),
        "WAIT_ITEM": (MQTT_SENSOR_TOPIC, EVENT_ITEM_AT_STATION),
        "WAIT_CONVEYOR_STOP": (MQTT_CONVEYOR_TOPIC, EVENT_CONVEYOR_STOPPED),
    }
    return table.get(str(state).strip().upper())


def validate_interlock_message(topic, payload, flow, *, retained=False, now=None):
    if retained:
        return InterlockValidation(False, "retained interlock messages are forbidden")
    if not isinstance(payload, dict):
        return InterlockValidation(False, "payload must be a JSON object")
    if not isinstance(flow, dict) or not flow.get("active"):
        return InterlockValidation(False, "no active process")

    required = ("event", "process", "job_id", "source", "timestamp")
    missing = [key for key in required if key not in payload]
    if missing:
        return InterlockValidation(False, f"missing required fields: {', '.join(missing)}")

    expected_process = str(flow.get("process", "")).strip().lower()
    process = str(payload.get("process", "")).strip().lower()
    if process not in {"export", "import"} or process != expected_process:
        return InterlockValidation(False, "process does not match the active process")

    current_job = str(flow.get("job_id", "")).strip()
    job_id = str(payload.get("job_id", "")).strip()
    if not validate_job_id(job_id, process) or job_id != current_job:
        return InterlockValidation(False, "job_id is invalid or does not match the active job")

    source = payload.get("source")
    if not isinstance(source, str) or not source.strip():
        return InterlockValidation(False, "source must be a non-empty string")

    state = str(flow.get("state", "")).strip().upper()
    expected = expected_interlock(process, state)
    if expected is None:
        return InterlockValidation(False, f"state {state or 'UNKNOWN'} does not accept interlocks")
    expected_topic, expected_event = expected

    event = payload.get("event")
    if not isinstance(event, str) or event.strip() != expected_event:
        return InterlockValidation(False, f"event does not match state {state}")
    if str(topic) != expected_topic:
        return InterlockValidation(False, f"topic does not match state {state}")

    timestamp = payload.get("timestamp")
    if isinstance(timestamp, bool) or not isinstance(timestamp, (int, float)):
        return InterlockValidation(False, "timestamp must be a finite number")
    timestamp = float(timestamp)
    if not math.isfinite(timestamp):
        return InterlockValidation(False, "timestamp must be a finite number")
    current_time = time.time() if now is None else float(now)
    if timestamp < current_time - MQTT_INTERLOCK_MAX_AGE_SEC:
        return InterlockValidation(False, "interlock message is stale")
    if timestamp > current_time + MQTT_INTERLOCK_FUTURE_TOLERANCE_SEC:
        return InterlockValidation(False, "interlock timestamp is too far in the future")

    fingerprint = (job_id, event)
    if fingerprint in flow.get("seen_interlocks", set()):
        return InterlockValidation(False, "duplicate interlock message")

    return InterlockValidation(True, "accepted", event=event, fingerprint=fingerprint)
