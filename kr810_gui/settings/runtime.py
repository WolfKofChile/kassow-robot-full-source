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
