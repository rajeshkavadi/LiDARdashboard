#!/usr/bin/env bash
# Start the Flask + WebSocket dashboard (Python 3). Independent of ROS.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

# 0.0.0.0 = every network interface, so the dashboard is reachable from other
# devices on the same LAN (e.g. a laptop and a Jetson Nano).  Set
# LIDAR_WEB_HOST=127.0.0.1 to keep it local-only.
HOST="${LIDAR_WEB_HOST:-0.0.0.0}"
PORT="${LIDAR_WEB_PORT:-5000}"
LAN_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"

echo "[lidar-web] starting dashboard on port ${PORT} (bind ${HOST})"
echo "[lidar-web] local:   http://127.0.0.1:${PORT}"
if [ -n "$LAN_IP" ]; then
  echo "[lidar-web] network: http://${LAN_IP}:${PORT}  (same LAN)"
fi
exec python3 webapp/app.py --host "$HOST" --port "$PORT" "$@"
