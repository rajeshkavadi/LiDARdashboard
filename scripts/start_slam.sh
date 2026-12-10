#!/usr/bin/env bash
# Start the SLAM stack that feeds the dashboard's GLOBAL MAP.
#
# Backends:
#   builtin  (default) portable ICP odometry (numpy/scipy only, no build)
#   fastlio2           FAST-LIO2 launched from a workspace that already has it:
#                      the build inside this checkout (slam_ws) when present,
#                      otherwise ~/mx_ws or the backup in ~/ws_livox. Starts the
#                      PointCloud2 -> CustomMsg converter with the message
#                      package that binary was built against, laserMapping and
#                      the exporter (mid360_slam_web.launch).
#   external           FAST-LIO2 / Point-LIO / LIO-SAM / DLIO already running;
#                      only the exporter is started, and it auto-detects the
#                      odometry and registered-cloud topics.
#
# The backend itself is a different script (scripts/start_web.sh); start it
# first, or use scripts/start_all.sh.
#
# Environment:
#   SLAM_BACKEND   "builtin" (default), "fastlio2" or "external"
#   FASTLIO_WS     explicit FAST-LIO2 workspace (default: this checkout's
#                  slam_ws if it has a build, then ~/mx_ws, then ~/ws_livox)
#   LIDAR_TOPIC    point cloud topic (default: /livox/lidar for fastlio2,
#                  auto-detect for the other backends)
#   IMU_TOPIC      IMU topic (default: auto-detect)
#   DESKEW         0 to disable per-point motion compensation (default 1)
#   LOOP_CLOSURE   1 to add the pose-graph loop-closure back end on top of
#                  FAST-LIO2 (default 0: the correction rebuilds the whole
#                  map and resets the DSM, so it is opt-in)
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

# --check resolves the backend (workspace, message package, binary) and exits
# without launching anything.  Without it, every "is FAST-LIO2 wired up?"
# question started a persistent roslaunch and left the dashboard attached to a
# second SLAM node.
CHECK_ONLY=0
for _arg in "$@"; do
  case "$_arg" in
    --check|--dry-run) CHECK_ONLY=1 ;;
    -h|--help)
      sed -n '2,24p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      echo "usage: $0 [--check]   (env: SLAM_BACKEND, FASTLIO_WS, LIDAR_TOPIC, LOOP_CLOSURE)" >&2
      exit 0
      ;;
  esac
done

# Jetson Nano: OpenBLAS otherwise guesses the wrong ARM core and Python dies
# with SIGILL. Only set it on ARMv8 so x86 hosts are untouched.
case "$(uname -m 2>/dev/null)" in
  aarch64|arm64) export OPENBLAS_CORETYPE="${OPENBLAS_CORETYPE:-ARMV8}" ;;
esac

# A Python 3 environment on PYTHONPATH (venv, ~/.local, conda) makes every ROS
# Python 2 tool fail at import time, so the SLAM exporter never starts and the
# dashboard shows the backend as OFFLINE. Keep only Python 2 paths, before ROS
# setup and all nodes are started.
# shellcheck source=scripts/ros_py2_env.sh
source "$HERE/scripts/ros_py2_env.sh"
ros_py2_sanitize

if [ -f /opt/ros/melodic/setup.bash ]; then
  # ROS's setup.sh forwards "$@" to _setup_util.py, so our own arguments (a bag
  # path, --help, --loop) would be handed to the ROS setup and replace its
  # generated script with something that is then sourced. Hide them while
  # sourcing, then restore them.
  _LIDAR_ARGS=("$@")
  set --
  # shellcheck disable=SC1091
  source /opt/ros/melodic/setup.bash
  set -- "${_LIDAR_ARGS[@]}"
  unset _LIDAR_ARGS
fi

export ROS_PACKAGE_PATH="${HERE}/slam_ws/src:${ROS_PACKAGE_PATH:-}"
BACKEND="${SLAM_BACKEND:-builtin}"
case "$BACKEND" in
  fastlio2|fast-lio2|fast_lio|fastlio) BACKEND=fastlio2 ;;
esac
MAP_PORT="${LIDAR_MAP_PORT:-8766}"
DESKEW="${DESKEW:-1}"
LOOP_CLOSURE="${LOOP_CLOSURE:-0}"

if ! command -v rosrun >/dev/null 2>&1; then
  echo "start_slam: ROS (rosrun) not found; source /opt/ros/melodic/setup.bash" >&2
  exit 2
fi

# The bundled odometry needs scipy (cKDTree).  Ubuntu's python2 has no pip, so
# vendor/py2 may hold a Python 2.7 scipy wheel that is used when the distro
# package is not installed.  Check up front instead of letting the import die
# in the middle of the bag playback log.
if [ -d "$HERE/vendor/py2/scipy" ]; then
  export PYTHONPATH="$HERE/vendor/py2:${PYTHONPATH:-}"
fi
if [ "$BACKEND" = "builtin" ] \
   && ! python2 -c "import scipy.spatial" >/dev/null 2>&1; then
  echo "start_slam: python-scipy is missing, so the built-in odometry cannot run." >&2
  echo "start_slam:   sudo apt install python-scipy" >&2
  echo "start_slam:   (or unpack a cp27 scipy wheel into $HERE/vendor/py2)" >&2
  exit 2
fi

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

if [ "$BACKEND" = "fastlio2" ]; then
  # Pick the first workspace that actually has the FAST-LIO2 binary: an
  # explicit FASTLIO_WS/LIVOX_WS, this checkout's slam_ws, ~/mx_ws, then
  # ~/ws_livox.
  # shellcheck source=scripts/fastlio2_ws.sh
  source "$HERE/scripts/fastlio2_ws.sh"
  if ! FASTLIO_WORKSPACE="$(fastlio2_find_workspace "$HERE")"; then
    echo "start_slam: no FAST-LIO2 build found. Checked:" >&2
    while IFS= read -r _ws; do
      [ -n "$_ws" ] || continue
      echo "start_slam:   $_ws/devel/lib/fast_lio/fastlio_mapping" >&2
    done < <(fastlio2_workspace_candidates "$HERE")
    echo "start_slam: build it in this checkout (slam_ws) or in ~/mx_ws / ~/ws_livox:" >&2
    echo "start_slam:   cd <workspace> && source /opt/ros/melodic/setup.bash" >&2
    echo "start_slam:   catkin_make && source devel/setup.bash" >&2
    echo "start_slam: or point FASTLIO_WS at a built workspace." >&2
    exit 2
  fi
  unset _ws
  FASTLIO_MSG_PKG="$(fastlio2_msg_package "$FASTLIO_WORKSPACE")"
  if ! command -v roslaunch >/dev/null 2>&1; then
    echo "start_slam: roslaunch not found; source /opt/ros/melodic/setup.bash" >&2
    exit 2
  fi
  echo "[slam] backend: FAST-LIO2 (workspace: $FASTLIO_WORKSPACE)"
  echo "[slam] FAST-LIO2 message package: $FASTLIO_MSG_PKG"
  if [ "$CHECK_ONLY" = 1 ]; then
    echo "[slam] --check: binary $FASTLIO_WORKSPACE/devel/lib/fast_lio/fastlio_mapping"
    echo "[slam] --check: launch lidar_slam_bridge mid360_slam_web.launch (not started)"
    exit 0
  fi
  # shellcheck disable=SC1090
  source "$FASTLIO_WORKSPACE/devel/setup.bash"
  # A catkin setup.bash rebuilds ROS_PACKAGE_PATH from its own workspace, so put
  # this checkout back: the launch file and exporter always come from here, even
  # when the FAST-LIO2 binary lives in ~/ws_livox.
  export ROS_PACKAGE_PATH="$HERE/slam_ws/src:${ROS_PACKAGE_PATH:-}"

  FASTLIO_ARGS=("map_port:=$MAP_PORT"
                "backend_name:=${SLAM_NAME:-$BACKEND}"
                "custom_msg_pkg:=$FASTLIO_MSG_PKG"
                "loop_closure:=$([ "$LOOP_CLOSURE" = "1" ] && echo true || echo false)")
  if [ -n "${LIDAR_TOPIC:-}" ]; then
    FASTLIO_ARGS+=("input_topic:=$LIDAR_TOPIC")
  fi
  # converter + laserMapping + exporter (8766)
  roslaunch lidar_slam_bridge mid360_slam_web.launch "${FASTLIO_ARGS[@]}" &
  PIDS+=("$!")
  wait
  exit 0
fi

if [ "$BACKEND" = "builtin" ]; then
  echo "[slam] backend: built-in ICP odometry (no FAST-LIO2, no build)"
  if [ "$CHECK_ONLY" = 1 ]; then
    echo "[slam] --check: python-scipy present, exporter would listen on ${MAP_PORT} (nothing started)"
    exit 0
  fi
  rosrun lidar_slam_bridge lidar_odometry.py \
    _lidar_topic:="${LIDAR_TOPIC:-}" \
    _imu_topic:="${IMU_TOPIC:-}" \
    _deskew:="$DESKEW" &
  PIDS+=("$!")
  sleep 1
else
  echo "[slam] backend: external SLAM node (expects /Odometry + registered cloud)"
  if [ "$CHECK_ONLY" = 1 ]; then
    echo "[slam] --check: exporter would listen on ${MAP_PORT} (nothing started)"
    exit 0
  fi
fi

echo "[slam] starting exporter -> tcp://127.0.0.1:${MAP_PORT}"
rosrun lidar_slam_bridge slam_web_bridge.py \
  _server_port:="$MAP_PORT" \
  _backend_name:="${SLAM_NAME:-$BACKEND}" &
PIDS+=("$!")

wait
