"""Persistence for the operator-selected MQTT broker address.

Stored outside the repository (default ``~/.config/kr810_control/mqtt_broker.json``).
When present and valid it overrides ``KR810_MQTT_HOST``/``KR810_MQTT_PORT``; a
missing or invalid file falls back to those environment values.
"""

import json
from pathlib import Path

from ..mqtt.broker_config import MqttBrokerConfigError, validate_broker
from ..settings.runtime import MQTT_BROKER_CONFIG_PATH


class MqttBrokerRepository:
    def __init__(self, path=None):
        self.path = MQTT_BROKER_CONFIG_PATH if path is None else Path(path).expanduser()
        self.last_error = ""

    def load(self, default_host, default_port):
        """Return the saved ``(host, port)``, or the defaults when absent/invalid."""
        self.last_error = ""
        if not self.path.is_file():
            return str(default_host), int(default_port)
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                raise MqttBrokerConfigError("not a JSON object")
            return validate_broker(data.get("host"), data.get("port"))
        except (OSError, ValueError) as exc:  # JSON/Unicode decode and MqttBrokerConfigError are ValueErrors
            self.last_error = (
                f"invalid MQTT broker file {self.path}: {exc}; using {default_host}:{default_port}"
            )
            return str(default_host), int(default_port)

    def save(self, host, port):
        host, port = validate_broker(host, port)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix(".tmp")
        temporary.write_text(json.dumps({"host": host, "port": port}, indent=2), encoding="utf-8")
        temporary.replace(self.path)
        return host, port
