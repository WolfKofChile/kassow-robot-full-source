"""Validation of the operator-selected MQTT broker address (pure, no I/O)."""

import re

MAX_HOST_LENGTH = 253
_HOST_PATTERN = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9.-]*[A-Za-z0-9])?$")


class MqttBrokerConfigError(ValueError):
    """The broker host or port is not acceptable."""


def validate_broker(host, port):
    """Return ``(host, port)`` normalized, or raise :class:`MqttBrokerConfigError`.

    Host: IPv4 address or hostname (letters, digits, ``.``, ``-``), at most 253
    characters, not starting or ending with ``.``/``-``. Port: 1-65535 as an int
    or a string of digits.
    """
    text = str(host or "").strip()
    if not text:
        raise MqttBrokerConfigError("chưa nhập địa chỉ broker")
    if len(text) > MAX_HOST_LENGTH or not _HOST_PATTERN.match(text) or ".." in text:
        raise MqttBrokerConfigError(f"địa chỉ broker không hợp lệ: {text!r} (chỉ IP hoặc tên máy)")
    if isinstance(port, bool):
        raise MqttBrokerConfigError("port không hợp lệ")
    if isinstance(port, int):
        number = port
    else:
        digits = str(port or "").strip()
        if not (digits.isascii() and digits.isdecimal()):
            raise MqttBrokerConfigError(f"port không hợp lệ: {port!r}")
        number = int(digits)
    if not 1 <= number <= 65535:
        raise MqttBrokerConfigError(f"port phải trong khoảng 1-65535, nhận {number}")
    return text, number
