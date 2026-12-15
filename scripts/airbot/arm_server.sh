#!/usr/bin/env bash
# Start one AIRBOT arm server from the pixi `ros` environment:
#   pixi run -e ros2 arm-server left --station <station> [--config-root DIR]
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
SETUP="$ROOT/ros_ws/install/setup.bash"
[[ -f "$SETUP" ]] || { printf 'error: run `pixi run -e ros2 build-msgs` first\n' >&2; exit 1; }
set +u
source "$SETUP"
set -u
exec python "$@"
