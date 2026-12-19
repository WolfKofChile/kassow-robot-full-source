#!/usr/bin/env bash
# Safe, offline project check. Never starts the application, never contacts
# the robot, ROS graph, KORD, MQTT broker, ESP32 or PLC.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

echo "=== Python syntax (all packages) ==="
python3 -m compileall -q main.py kr810_gui tests scripts
echo "PASS"

echo
echo "=== Optional runtime packages ==="
python3 - <<'PY'
import importlib
for name in ("PySide6", "paho.mqtt.client", "vtk"):
    try:
        importlib.import_module(name)
        print(f"{name}: OK")
    except Exception as exc:  # pragma: no cover - informational only
        print(f"{name}: MISSING ({exc.__class__.__name__})")
PY

echo
echo "=== Pure unit tests ==="
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests

if git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    echo
    echo "=== Git whitespace check ==="
    git diff --check
    echo
    echo "=== Git status ==="
    git status --short --branch
fi

echo
echo "No robot motion, gripper, KORD or MQTT command was executed."
