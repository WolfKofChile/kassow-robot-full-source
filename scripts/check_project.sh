#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

echo "=== Python syntax ==="
python3 -m py_compile main.py kr810_gui/*.py
echo "PASS"

echo
echo "=== MQTT Python package ==="
python3 -c "import paho.mqtt.client; print('paho-mqtt: OK')"

echo
echo "=== Git whitespace check ==="
git diff --check

echo
echo "=== Git status ==="
git status --short

echo
echo "No robot motion command was executed."
