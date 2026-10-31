"""Operator-selectable MQTT trigger/completion route for the lab workflow.

The lab-standard workflow is plain text:

    trigger:    <trigger_topic> = <trigger_payload>   (default MASTER = CONVOFF)
    completion: <done_topic>    = <done_payload>      (default MASTER = CONVON)

This module is pure: it owns the data shape and validation only. It never
connects to a broker, publishes, or touches the filesystem.
"""

from dataclasses import asdict, dataclass

from ..settings.mqtt import (
    MQTT_CONVOFF_PAYLOAD,
    MQTT_CONVON_PAYLOAD,
    MQTT_MASTER_TOPIC,
    MQTT_PREFIX,
)


MAX_TOPIC_LENGTH = 200
MAX_PAYLOAD_LENGTH = 128
FIELDS = ("trigger_topic", "trigger_payload", "done_topic", "done_payload")


class MqttFlowConfigError(ValueError):
    """The requested MQTT route is unsafe or malformed."""


@dataclass(frozen=True)
class MqttFlowConfig:
    trigger_topic: str = MQTT_MASTER_TOPIC
    trigger_payload: str = MQTT_CONVOFF_PAYLOAD
    done_topic: str = MQTT_MASTER_TOPIC
    done_payload: str = MQTT_CONVON_PAYLOAD

    def to_dict(self):
        return asdict(self)

    def trigger_matches(self, raw_payload):
        """Plain-text, whitespace-trimmed, case-insensitive trigger match."""
        return normalize_payload(raw_payload) == normalize_payload(self.trigger_payload)

    def describe(self):
        return (
            f"{self.trigger_topic}={self.trigger_payload} -> robot -> "
            f"{self.done_topic}={self.done_payload}"
        )


def normalize_payload(value):
    if isinstance(value, bytes):
        value = value.decode("utf-8", errors="replace")
    return str(value or "").strip().upper()


def default_flow_config():
    return MqttFlowConfig()


def _validate_topic(value, field):
    topic = str(value or "").strip()
    if not topic:
        raise MqttFlowConfigError(f"{field} must not be empty")
    if len(topic) > MAX_TOPIC_LENGTH:
        raise MqttFlowConfigError(f"{field} is longer than {MAX_TOPIC_LENGTH} characters")
    if "+" in topic or "#" in topic:
        raise MqttFlowConfigError(f"{field} must be an exact topic (no + or # wildcards)")
    if topic.startswith("$"):
        raise MqttFlowConfigError(f"{field} must not be a broker system ($) topic")
    if any(ch.isspace() for ch in topic) or "\x00" in topic:
        raise MqttFlowConfigError(f"{field} must not contain spaces or control characters")
    reserved_prefix = f"{MQTT_PREFIX.rstrip('/')}/"
    if topic.startswith(reserved_prefix) or topic == MQTT_PREFIX:
        raise MqttFlowConfigError(
            f"{field} must not use the application status/command prefix {reserved_prefix}"
        )
    return topic


def _validate_payload(value, field):
    payload = str(value or "").strip()
    if not payload:
        raise MqttFlowConfigError(f"{field} must not be empty")
    if len(payload) > MAX_PAYLOAD_LENGTH:
        raise MqttFlowConfigError(f"{field} is longer than {MAX_PAYLOAD_LENGTH} characters")
    if any(ord(ch) < 32 for ch in payload):
        raise MqttFlowConfigError(f"{field} must be single-line printable text")
    return payload


def validate_flow_config(data):
    """Return a normalized :class:`MqttFlowConfig` or raise MqttFlowConfigError.

    Safety rule: the completion message must never be able to re-trigger the
    robot. If both routes use the same topic, their payloads must differ
    (case-insensitively, as the trigger match is case-insensitive).
    """
    if isinstance(data, MqttFlowConfig):
        data = data.to_dict()
    if not isinstance(data, dict):
        raise MqttFlowConfigError("MQTT flow config must be an object")
    missing = [field for field in FIELDS if field not in data]
    if missing:
        raise MqttFlowConfigError("missing fields: " + ", ".join(missing))

    config = MqttFlowConfig(
        trigger_topic=_validate_topic(data["trigger_topic"], "trigger_topic"),
        trigger_payload=_validate_payload(data["trigger_payload"], "trigger_payload"),
        done_topic=_validate_topic(data["done_topic"], "done_topic"),
        done_payload=_validate_payload(data["done_payload"], "done_payload"),
    )
    if config.trigger_topic == config.done_topic and normalize_payload(
        config.trigger_payload
    ) == normalize_payload(config.done_payload):
        raise MqttFlowConfigError(
            "completion message equals the trigger message on the same topic; "
            "the robot would re-trigger itself"
        )
    return config
