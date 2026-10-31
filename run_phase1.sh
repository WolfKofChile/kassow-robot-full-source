#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -f "$ROOT/.env.local" ]; then
    set -a
    source "$ROOT/.env.local"
    set +a
fi

source /opt/ros/humble/setup.bash
source "$HOME/dew_ws/install/setup.bash"
source "$HOME/kassow_ws/install/setup.bash"

cd "$ROOT"
exec python3 main.py
