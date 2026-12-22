#!/usr/bin/env bash
# Start the Flask + WebSocket dashboard (Python 3). Independent of ROS.
#
# Usage:
#   scripts/start_web.sh                 # default profile for this platform
#   scripts/start_web.sh --nano          # Jetson Nano profile (~/venvs/mx Python)
#   scripts/start_web.sh --port 5001     # other arguments go to webapp/app.py
#
# The Python 3 interpreter comes from the machine profile (LIDAR_PYTHON3), so
# the venv does not have to be activated in the calling shell.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

PROFILE_REQUESTED=""
APP_ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --nano) PROFILE_REQUESTED="nano"; shift ;;
    --laptop) PROFILE_REQUESTED="laptop"; shift ;;
    --profile)
      [ $# -ge 2 ] || { echo "start_web: --profile needs a name" >&2; exit 2; }
      PROFILE_REQUESTED="$2"; shift 2 ;;
    --profile=*) PROFILE_REQUESTED="${1#*=}"; shift ;;
    *) APP_ARGS+=("$1"); shift ;;
  esac
done

# shellcheck source=scripts/machine_profile.sh
source "$HERE/scripts/machine_profile.sh"
if ! machine_profile_apply "$HERE" "$PROFILE_REQUESTED"; then
  exit 2
fi
PYBIN="$(lidar_python3)" || exit 2

if ! "$PYBIN" -c 'import flask, flask_sock' >/dev/null 2>&1; then
  echo "[lidar-web] ERROR: $PYBIN cannot import flask / flask_sock" >&2
  echo "[lidar-web]        activate the venv or set LIDAR_PYTHON3=<python3 with Flask>" >&2
  exit 2
fi

# 0.0.0.0 = every network interface, so the dashboard is reachable from other
# devices on the same LAN (e.g. a laptop and a Jetson Nano).  Set
# LIDAR_WEB_HOST=127.0.0.1 to keep it local-only.
HOST="${LIDAR_WEB_HOST:-0.0.0.0}"
PORT="${LIDAR_WEB_PORT:-5000}"
LAN_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"

echo "[lidar-web] profile: $(machine_profile_summary)"
echo "[lidar-web] python:  $PYBIN"
echo "[lidar-web] starting dashboard on port ${PORT} (bind ${HOST})"
echo "[lidar-web] local:   http://127.0.0.1:${PORT}"
if [ -n "$LAN_IP" ]; then
  echo "[lidar-web] network: http://${LAN_IP}:${PORT}  (same LAN)"
fi
exec "$PYBIN" webapp/app.py --host "$HOST" --port "$PORT" "${APP_ARGS[@]}"
