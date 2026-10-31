"""Persistence for the operator-selected MQTT trigger/completion route.

Stored outside the repository (default ``~/.config/kr810_control/mqtt_flow.json``).
A missing or invalid file falls back to the source defaults
(``MASTER=CONVOFF`` / ``MASTER=CONVON``) so a corrupt file can never produce
an unvalidated route.
"""

import json
from pathlib import Path

from ..mqtt.flow_config import (
    MqttFlowConfigError,
    default_flow_config,
    validate_flow_config,
)
from ..settings.runtime import MQTT_FLOW_CONFIG_PATH


class MqttFlowConfigRepository:
    def __init__(self, path=None):
        self.path = MQTT_FLOW_CONFIG_PATH if path is None else Path(path).expanduser()
        self.last_error = ""

    def load(self):
        """Return the saved route, or the defaults when absent/invalid."""
        self.last_error = ""
        if not self.path.is_file():
            return default_flow_config()
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            return validate_flow_config(data)
        except (OSError, json.JSONDecodeError, MqttFlowConfigError) as exc:
            self.last_error = f"invalid MQTT flow file {self.path}: {exc}; using defaults"
            return default_flow_config()

    def save(self, config):
        config = validate_flow_config(config)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix(".tmp")
        temporary.write_text(json.dumps(config.to_dict(), indent=2), encoding="utf-8")
        temporary.replace(self.path)
        return config
