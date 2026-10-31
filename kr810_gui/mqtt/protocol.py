"""Central KR810 MQTT vocabulary and payload construction/parsing."""

import json
import time

from ..settings.mqtt import (
    EVENT_CONVEYOR_STOPPED,
    EVENT_EXPORT_ABORTED,
    EVENT_EXPORT_DONE,
    EVENT_EXPORT_FAULT,
    EVENT_EXPORT_READY,
    EVENT_EXPORT_START,
    EVENT_IMPORT_ABORTED,
    EVENT_IMPORT_DONE,
    EVENT_IMPORT_FAULT,
    EVENT_IMPORT_READY,
    EVENT_IMPORT_START,
    EVENT_ITEM_AT_STATION,
    MQTT_APP_SOURCE,
    MQTT_EXPORT_TOPIC,
    MQTT_IMPORT_TOPIC,
)


EVENT_ALIASES = {
    "item_received": EVENT_ITEM_AT_STATION,
    "item_detected": EVENT_ITEM_AT_STATION,
    "detected": EVENT_ITEM_AT_STATION,
    "sensor_detected": EVENT_ITEM_AT_STATION,
    "conveyor_stop": EVENT_CONVEYOR_STOPPED,
    "stopped": EVENT_CONVEYOR_STOPPED,
    "stop": EVENT_CONVEYOR_STOPPED,
}

PROCESS_EVENTS = {
    "export": {
        "start": EVENT_EXPORT_START,
        "ready": EVENT_EXPORT_READY,
        "done": EVENT_EXPORT_DONE,
        "fault": EVENT_EXPORT_FAULT,
        "aborted": EVENT_EXPORT_ABORTED,
    },
    "import": {
        "start": EVENT_IMPORT_START,
        "ready": EVENT_IMPORT_READY,
        "done": EVENT_IMPORT_DONE,
        "fault": EVENT_IMPORT_FAULT,
        "aborted": EVENT_IMPORT_ABORTED,
    },
}


def normalize_event(value):
    event = str(value or "").strip().lower().replace(" ", "_").replace("-", "_")
    return EVENT_ALIASES.get(event, event)


def parse_payload(raw):
    """Parse JSON object payloads; preserve raw text for legacy event extraction."""
    try:
        text = raw.decode("utf-8").strip() if isinstance(raw, bytes) else str(raw).strip()
    except UnicodeDecodeError:
        return "", {}
    try:
        payload = json.loads(text)
    except (json.JSONDecodeError, TypeError, UnicodeDecodeError):
        payload = {}
    return text, payload if isinstance(payload, dict) else {}


def extract_event(raw, payload):
    if isinstance(payload, dict):
        for key in ("event", "status", "payload", "message", "command"):
            if payload.get(key) not in (None, ""):
                return normalize_event(payload[key])
    return normalize_event(raw)


def process_topic(process):
    key = str(process).strip().lower()
    if key == "export":
        return MQTT_EXPORT_TOPIC
    if key == "import":
        return MQTT_IMPORT_TOPIC
    raise ValueError(f"unsupported MQTT process: {process!r}")


def event_for_process(process, kind):
    process_key = str(process).strip().lower()
    kind_key = str(kind).strip().lower()
    try:
        return PROCESS_EVENTS[process_key][kind_key]
    except KeyError as exc:
        raise ValueError(
            f"unsupported MQTT process event: process={process!r}, kind={kind!r}"
        ) from exc


def build_payload(event, process, job_id, *, source=MQTT_APP_SOURCE, timestamp=None, extra=None):
    payload = {
        "event": str(event),
        "process": str(process),
        "job_id": str(job_id),
        "source": str(source),
        "timestamp": time.time() if timestamp is None else float(timestamp),
    }
    if isinstance(extra, dict):
        reserved = payload.keys() & extra.keys()
        if reserved:
            raise ValueError(
                "extra payload fields cannot override protocol fields: "
                + ", ".join(sorted(reserved))
            )
        payload.update(extra)
    return payload
