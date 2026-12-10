#!/usr/bin/env bash
# Start the incremental DSM (Digital Surface Model) worker.
#
# It reads the global map and trajectory from the backend over loopback and
# builds a surface grid with NumPy only (no PDAL, no ground classification).
# It is a separate process, so a slow DSM can never delay LiDAR, SLAM or the
# viewer.  See webapp/dem_service.py for the stage pipeline and options.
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

exec python3 -u webapp/dem_service.py \
  --backend "${LIDAR_DEM_BACKEND:-http://127.0.0.1:5000}" \
  --resolution "${DSM_RESOLUTION:-${DEM_RESOLUTION:-0.5}}" \
  --flush-interval "${DSM_FLUSH_S:-2}" \
  --corridor-radius "${DSM_CORRIDOR_M:-30}" \
  --out-dir "${LIDAR_DEM_DIR:-/tmp/lidar_dem}" \
  "$@"
