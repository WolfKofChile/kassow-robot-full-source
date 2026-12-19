#!/usr/bin/env bash
# Create the SEPARATE vision virtualenv (phase V2, run manually after approval).
#
# It never touches the ROS 2 Humble / system Python: no --system-site-packages,
# so its NumPy / OpenCV / torch versions cannot change the ones the operator
# app uses. The app talks to this environment only through a worker process.
set -euo pipefail

VENV="${KR810_VISION_VENV:-$HOME/.local/share/kr810_control/vision-venv}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ "${1:-}" != "--yes" ]]; then
    echo "This will create $VENV and pip-install $ROOT/requirements-vision.txt into it."
    echo "Re-run with --yes to proceed. Nothing was changed."
    exit 0
fi

python3 -m venv "$VENV"
"$VENV/bin/python" -m pip install --upgrade pip
"$VENV/bin/python" -m pip install -r "$ROOT/requirements-vision.txt"
echo "Vision env ready: set KR810_VISION_PYTHON=$VENV/bin/python in .env.local"
