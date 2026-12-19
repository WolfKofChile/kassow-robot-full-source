"""Offline sandbox for runtime data (no settings import here).

:func:`configure_sandbox` redirects the taught-point file, MQTT route file,
telemetry directory and pose-capture directory to a sandbox via environment
variables. It must run before ``kr810_gui.settings`` is first imported, because settings read the
environment at import time; it refuses to continue otherwise so an offline run
can never touch the real ``~/.config/kr810_control`` data.
"""

import json
import os
import sys
from pathlib import Path

DEFAULT_SANDBOX = Path.home() / ".local" / "share" / "kr810_control" / "offline"

# Plausible demo cell: stations A and B 500 mm apart, approaches 100 mm above.
DEMO_POINTS = {
    "point_a_prime": [-30.0, 25.0, 0.0, 70.0, 0.0, 85.0, 0.0],
    "point_a": [-30.0, 32.0, 0.0, 62.0, 0.0, 86.0, 0.0],
    "point_b_prime": [30.0, 25.0, 0.0, 70.0, 0.0, 85.0, 0.0],
    "point_b": [30.0, 32.0, 0.0, 62.0, 0.0, 86.0, 0.0],
    "point_a_prime_tcp": {"pos": [500.0, -250.0, 300.0], "rot": [180.0, 0.0, 0.0]},
    "point_a_tcp": {"pos": [500.0, -250.0, 200.0], "rot": [180.0, 0.0, 0.0]},
    "point_b_prime_tcp": {"pos": [500.0, 250.0, 300.0], "rot": [180.0, 0.0, 0.0]},
    "point_b_tcp": {"pos": [500.0, 250.0, 200.0], "rot": [180.0, 0.0, 0.0]},
    "point_a_ready": True,
    "point_a_prime_ready": True,
    "point_b_ready": True,
    "point_b_prime_ready": True,
    "speed_deg_s": 20.0,
    "cartesian_speed_mm_s": 50.0,
}

SANDBOX_ENV = {
    "KR810_PHASE1_POINTS_PATH": "phase1_points.json",
    "KR810_MQTT_FLOW_CONFIG_PATH": "mqtt_flow.json",
    "KR810_MQTT_BROKER_CONFIG_PATH": "mqtt_broker.json",
    "KR810_TELEMETRY_DIR": "telemetry",
    # Explicit opt-in read by OfflineBackend (unit tests leave it unset).
    "KR810_TELEMETRY_SANDBOX_DIR": "telemetry",
    "KR810_POSE_CAPTURE_DIR": "pose_capture",
    "KR810_PROCESS_DIR": "process",
    "KR810_CALIBRATION_CHECK_DIR": "calibration_checks",
}


def configure_sandbox(base=None, *, seed_demo_points=True):
    """Point all runtime-data paths at an offline sandbox.

    Must run before ``kr810_gui.settings`` is imported, because settings read
    the environment at import time. Returns the sandbox directory.
    """
    base = Path(base or os.getenv("KR810_OFFLINE_DIR", DEFAULT_SANDBOX)).expanduser()
    base.mkdir(parents=True, exist_ok=True)
    for name, relative in SANDBOX_ENV.items():
        os.environ[name] = str(base / relative)
    if "kr810_gui.settings.runtime" in sys.modules:
        from ..settings import runtime

        if Path(runtime.PHASE1_POINTS_PATH) != base / SANDBOX_ENV["KR810_PHASE1_POINTS_PATH"]:
            raise RuntimeError(
                "configure_sandbox() must run before kr810_gui.settings is imported; "
                "refusing to run offline against the real taught-point file"
            )
    points = base / SANDBOX_ENV["KR810_PHASE1_POINTS_PATH"]
    if seed_demo_points and not points.exists():
        points.write_text(json.dumps(DEMO_POINTS, indent=2), encoding="utf-8")
    return base


def demo_task_kwargs():
    p = DEMO_POINTS
    return {
        "point_a": p["point_a"],
        "point_b": p["point_b"],
        "point_a_prime": p["point_a_prime"],
        "point_b_prime": p["point_b_prime"],
        "point_a_tcp": p["point_a_tcp"],
        "point_b_tcp": p["point_b_tcp"],
        "point_a_prime_tcp": p["point_a_prime_tcp"],
        "point_b_prime_tcp": p["point_b_prime_tcp"],
        "speed": p["speed_deg_s"],
        "cartesian_speed_mm_s": p["cartesian_speed_mm_s"],
    }
