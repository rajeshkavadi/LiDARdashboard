#!/usr/bin/env bash
# Start the incremental DSM (Digital Surface Model) worker.
#
# It reads the global map and trajectory from the backend over loopback and
# builds a surface grid with NumPy only (no PDAL, no ground classification).
# It is a separate process, so a slow DSM can never delay LiDAR, SLAM or the
# viewer.  See webapp/dem_service.py for the stage pipeline and options.
#
# Usage:
#   scripts/start_dem.sh                 # default profile for this platform
#   scripts/start_dem.sh --nano          # Jetson Nano profile (~/venvs/mx Python)
#   scripts/start_dem.sh --resolution 1.0   # other arguments go to dem_service.py
#
# Environment (DSM_* is the documented name, DEM_RESOLUTION is the older
# alias that is still honoured):
#   DSM_RESOLUTION  cell size in metres            (default 0.5)
#   DSM_FLUSH_S     seconds before a batch flushes (default 2)
#   DSM_CORRIDOR_M  trajectory corridor radius     (default 30, 0 = off)
#   LIDAR_DEM_DIR   output directory for exports   (default /tmp/lidar_dem)
#   LIDAR_DEM_BACKEND backend URL                  (default http://127.0.0.1:5000)
# Explicit extra flags are forwarded last, so they win over the environment.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

PROFILE_REQUESTED=""
DEM_ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --nano) PROFILE_REQUESTED="nano"; shift ;;
    --laptop) PROFILE_REQUESTED="laptop"; shift ;;
    --profile)
      [ $# -ge 2 ] || { echo "start_dem: --profile needs a name" >&2; exit 2; }
      PROFILE_REQUESTED="$2"; shift 2 ;;
    --profile=*) PROFILE_REQUESTED="${1#*=}"; shift ;;
    *) DEM_ARGS+=("$1"); shift ;;
  esac
done

# shellcheck source=scripts/machine_profile.sh
source "$HERE/scripts/machine_profile.sh"
if ! machine_profile_apply "$HERE" "$PROFILE_REQUESTED"; then
  exit 2
fi
PYBIN="$(lidar_python3)" || exit 2

exec "$PYBIN" -u webapp/dem_service.py \
  --backend "${LIDAR_DEM_BACKEND:-http://127.0.0.1:5000}" \
  --resolution "${DSM_RESOLUTION:-${DEM_RESOLUTION:-0.5}}" \
  --flush-interval "${DSM_FLUSH_S:-2}" \
  --corridor-radius "${DSM_CORRIDOR_M:-30}" \
  --out-dir "${LIDAR_DEM_DIR:-/tmp/lidar_dem}" \
  "${DEM_ARGS[@]}"
