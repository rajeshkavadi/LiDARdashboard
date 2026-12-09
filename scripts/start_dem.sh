#!/usr/bin/env bash
# Start the incremental DSM (Digital Surface Model) worker.
#
# It reads the global map and trajectory from the backend over loopback and
# builds a surface grid with NumPy only (no PDAL, no ground classification).
# It is a separate process, so a slow DSM can never delay LiDAR, SLAM or the
# viewer.  See webapp/dem_service.py for the stage pipeline and options.
#
# Environment:
#   DEM_RESOLUTION  cell size in metres            (default 0.5)
#   LIDAR_DEM_DIR   output directory for exports   (default /tmp/lidar_dem)
#   LIDAR_DEM_BACKEND backend URL                  (default http://127.0.0.1:5000)
#   (extra flags are forwarded, e.g. --corridor-radius 30 --voxel 0.3)
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

exec python3 -u webapp/dem_service.py \
  --backend "${LIDAR_DEM_BACKEND:-http://127.0.0.1:5000}" \
  --resolution "${DEM_RESOLUTION:-0.5}" \
  --out-dir "${LIDAR_DEM_DIR:-/tmp/lidar_dem}" \
  "$@"
