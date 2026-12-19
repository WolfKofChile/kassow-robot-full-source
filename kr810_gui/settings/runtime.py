import os
from pathlib import Path


PHASE1_POINTS_PATH = Path(
    os.getenv(
        "KR810_PHASE1_POINTS_PATH",
        str(Path.home() / ".config" / "kr810_control" / "phase1_points.json"),
    )
).expanduser()


MQTT_FLOW_CONFIG_PATH = Path(
    os.getenv(
        "KR810_MQTT_FLOW_CONFIG_PATH",
        str(Path.home() / ".config" / "kr810_control" / "mqtt_flow.json"),
    )
).expanduser()


MQTT_BROKER_CONFIG_PATH = Path(
    os.getenv(
        "KR810_MQTT_BROKER_CONFIG_PATH",
        str(Path.home() / ".config" / "kr810_control" / "mqtt_broker.json"),
    )
).expanduser()


# Cycle telemetry (JSONL, one file per cycle). Measurement data for evaluation,
# not configuration; written outside the repository.
TELEMETRY_DIR = Path(
    os.getenv(
        "KR810_TELEMETRY_DIR",
        str(Path.home() / ".local" / "share" / "kr810_control" / "telemetry"),
    )
).expanduser()
TELEMETRY_ENABLED = os.getenv("KR810_TELEMETRY_ENABLED", "1").strip().lower() not in {"0", "false", "no", "off"}
TELEMETRY_SAMPLE_HZ = float(os.getenv("KR810_TELEMETRY_SAMPLE_HZ", "20"))


# Operator-captured (joints, TCP) poses for kinematics validation (S2 input).
# Separate from telemetry and taught points; written only on operator request.
POSE_CAPTURE_DIR = Path(
    os.getenv(
        "KR810_POSE_CAPTURE_DIR",
        str(Path.home() / ".local" / "share" / "kr810_control" / "pose_capture"),
    )
).expanduser()
