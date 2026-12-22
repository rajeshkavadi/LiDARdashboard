#!/usr/bin/env bash
# Start the SLAM stack that feeds the dashboard's GLOBAL MAP.
#
# Backends:
#   fastlio2  (default) FAST-LIO2 from a workspace that already has it built.
#             Starts the PointCloud2 -> CustomMsg converter with the message
#             package that binary was compiled against, laserMapping, and the
#             exporter (mid360_slam_web.launch).  The workspace and build are
#             validated before anything is launched.
#   builtin   portable ICP odometry (numpy/scipy only, no build).  Correct but
#             drifts and has no inertial compensation, so live mode refuses it
#             unless ALLOW_BUILTIN_LIVE=1 is set explicitly.
#   external  FAST-LIO2 / Point-LIO / LIO-SAM / DLIO already running; only the
#             exporter is started and it auto-detects the topics.
#
# There is no silent fallback: if FAST-LIO2 is asked for and cannot be
# validated, this script exits instead of starting a different backend.
#
# The web backend is a different script (scripts/start_web.sh).
#
# Usage:
#   scripts/start_slam.sh                # start the selected backend
#   scripts/start_slam.sh --check        # resolve + validate, start nothing
#   scripts/start_slam.sh --live         # assert live mode (builtin refused)
#   scripts/start_slam.sh --nano         # Jetson Nano profile (~/mx_ws)
#
# Environment:
#   SLAM_BACKEND   "fastlio2" (default), "builtin" or "external"
#   FASTLIO_WS     FAST-LIO2 workspace; when set it is authoritative and a bad
#                  value is an error, not a reason to search elsewhere
#   LIVOX_WS       same, for a Livox workspace
#   ALLOW_DEBUG_BUILD=1   permit a non-Release FAST-LIO2 build
#   ALLOW_BUILTIN_LIVE=1  permit the ICP backend in live mode
#   LIDAR_MODE     "live" when fed by the sensor (start_all --live sets it)
#   LIDAR_TOPIC    point cloud topic (default /livox/lidar for fastlio2)
#   IMU_TOPIC      IMU topic (default: auto-detect)
#   DESKEW         0 to disable per-point motion compensation (default 1)
#   LOOP_CLOSURE   1 to add the pose-graph loop-closure back end (default 0)
#   SLAM_VERIFY    0 to skip the post-launch runtime check (default 1)
#   LIDAR_QUEUE_SIZE  FAST-LIO2 LiDAR subscriber queue.  Default 3 in live
#                  mode (bounded memory; oldest scans drop and are logged) and
#                  200000 for bag playback (process every recorded scan).
#   IMU_QUEUE_SIZE  FAST-LIO2 IMU subscriber queue (default 200000).  Keep it
#                  large: dropping IMU samples corrupts pre-integration.
#   LIDAR_BUFFER_SIZE  FAST-LIO2's internal pending-scan buffer.  Default 3 in
#                  live mode and 0 (= keep every scan, upstream) for bag
#                  playback.  The subscriber queue does not bound this buffer,
#                  so it is the real limit on how stale the map can get.
#
# Machine-specific settings (workspace path, sensor IPs, Python 3) come from a
# profile in scripts/profiles/ (--nano, --laptop, --profile=<name>) and can be
# overridden per machine in ~/.config/lidar_dashboard.env (scripts/lidar_env.sh).
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

CHECK_ONLY=0
PROFILE_REQUESTED=""
# --check resolves the backend (workspace, build, message package) and exits
# without launching anything.  Without it, every "is FAST-LIO2 wired up?"
# question started a persistent roslaunch and left the dashboard attached to a
# second SLAM node.
while [ $# -gt 0 ]; do
  case "$1" in
    --check|--dry-run) CHECK_ONLY=1 ;;
    --live) LIDAR_MODE=live ;;
    --nano) PROFILE_REQUESTED="nano" ;;
    --laptop) PROFILE_REQUESTED="laptop" ;;
    --profile)
      [ $# -ge 2 ] || { echo "start_slam: --profile needs a name" >&2; exit 2; }
      PROFILE_REQUESTED="$2"; shift ;;
    --profile=*) PROFILE_REQUESTED="${1#*=}" ;;
    -h|--help)
      sed -n '2,42p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      echo "usage: $0 [--check] [--live] [--nano|--laptop|--profile=<name>]" >&2
      echo "  (env: SLAM_BACKEND, FASTLIO_WS, LIDAR_TOPIC, LOOP_CLOSURE)" >&2
      exit 0
      ;;
  esac
  shift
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

# Machine profile (scripts/profiles/<name>.env): FAST-LIO2 workspace, Livox
# port, Python 3 interpreter.  --nano/--laptop/--profile win, then
# $LIDAR_PROFILE, then the platform (aarch64/arm64 -> nano, else laptop).
# shellcheck source=scripts/machine_profile.sh
source "$HERE/scripts/machine_profile.sh"
if ! machine_profile_apply "$HERE" "$PROFILE_REQUESTED"; then
  exit 2
fi

# Machine-local pins (FASTLIO_WS, ...).  The environment always wins over the
# file, so `FASTLIO_WS=/other ./start_slam.sh` behaves like a command line
# override.
# shellcheck source=scripts/lidar_env.sh
source "$HERE/scripts/lidar_env.sh"
lidar_env_load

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

# shellcheck source=scripts/fastlio2_ws.sh
source "$HERE/scripts/fastlio2_ws.sh"

export ROS_PACKAGE_PATH="${HERE}/slam_ws/src:${ROS_PACKAGE_PATH:-}"

MODE="${LIDAR_MODE:-attached}"

# Default backend: FAST-LIO2.  The ICP backend is correct but drifts and has no
# inertial compensation; it used to be the default, which let a live run
# silently produce the "tornado" map.  It now has to be requested.
BACKEND="${SLAM_BACKEND:-fastlio2}"
case "$BACKEND" in
  fastlio2|fast-lio2|fast_lio|fastlio) BACKEND=fastlio2 ;;
  builtin|icp) BACKEND=builtin ;;
  external) ;;
  *)
    echo "start_slam: unknown SLAM_BACKEND '$BACKEND' (use fastlio2, builtin or external)" >&2
    exit 2
    ;;
esac

MAP_PORT="${LIDAR_MAP_PORT:-8766}"
DESKEW="${DESKEW:-1}"
LOOP_CLOSURE="${LOOP_CLOSURE:-0}"
SLAM_VERIFY="${SLAM_VERIFY:-1}"
# Live: a small queue bounds RAM and makes a slow estimator visible as dropped
# scans.  Bag: keep the upstream depth so every recorded scan can be processed
# (use `rosbag play -r 0.6` to give a slow host more time instead).
if [ "$MODE" = "live" ]; then
  LIDAR_QUEUE_SIZE="${LIDAR_QUEUE_SIZE:-3}"
  LIDAR_BUFFER_SIZE="${LIDAR_BUFFER_SIZE:-3}"
else
  LIDAR_QUEUE_SIZE="${LIDAR_QUEUE_SIZE:-200000}"
  LIDAR_BUFFER_SIZE="${LIDAR_BUFFER_SIZE:-0}"
fi
IMU_QUEUE_SIZE="${IMU_QUEUE_SIZE:-200000}"

if ! command -v rosrun >/dev/null 2>&1; then
  echo "start_slam: ROS (rosrun) not found; source /opt/ros/melodic/setup.bash" >&2
  exit 2
fi

# Live mode must not run the backend that produced the tornado map.  Allowing
# it requires an explicit, documented opt-in so it cannot happen by accident.
if [ "$MODE" = "live" ] && [ "$BACKEND" = "builtin" ] \
   && [ "${ALLOW_BUILTIN_LIVE:-0}" != "1" ]; then
  echo "start_slam: refusing the built-in ICP backend in live mode." >&2
  echo "start_slam:   LIVE mapping requires FAST-LIO2 (LiDAR + IMU), which is the" >&2
  echo "start_slam:   validated backend.  Start with SLAM_BACKEND=fastlio2." >&2
  echo "start_slam:   The ICP backend has no inertial compensation and produces the" >&2
  echo "start_slam:   unstable / 'tornado' registration this project avoids." >&2
  echo "start_slam:   For a deliberate diagnostic run only: ALLOW_BUILTIN_LIVE=1." >&2
  exit 3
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

# Wait for a ROS node name to appear, up to N seconds.
wait_for_node() {
  local name="$1" timeout="$2" i
  for i in $(seq 1 "$timeout"); do
    if rosnode list 2>/dev/null | grep -qx "$name"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

# Wait for one message on a topic, up to N seconds.  Uses --noarr so a
# PointCloud2 does not transfer its full payload.
wait_for_topic_message() {
  local topic="$1" timeout="$2" i
  for i in $(seq 1 "$timeout"); do
    if timeout 4 rostopic echo -n1 --noarr "$topic" >/dev/null 2>&1; then
      return 0
    fi
    sleep 1
  done
  return 1
}

# Post-launch verification: FAST-LIO2 is only "running" when the mapping node
# exists, the registered cloud and odometry are published, and the process that
# is actually running is the binary from the validated workspace.  On failure
# the roslaunch started *by this script* is terminated (its tracked PID), never
# anything else.
verify_fastlio2_runtime() {
  local roslaunch_pid="$1" workspace="$2"
  local lidar_topic="${LIDAR_TOPIC:-/livox/lidar}"
  local proc expected
  local lidar_timeout="${SLAM_LIDAR_TIMEOUT:-120}"
  local odom_timeout="${SLAM_ODOM_TIMEOUT:-20}"

  if ! wait_for_node /laserMapping "$lidar_timeout"; then
    echo "[slam] verify: ERROR /laserMapping never appeared after ${lidar_timeout}s" >&2
    echo "[slam] verify:        see the laserMapping output above for the real cause" >&2
    kill -TERM "$roslaunch_pid" 2>/dev/null || true
    return 1
  fi
  echo "[slam] verify: node /laserMapping is up"

  if ! wait_for_topic_message "$lidar_topic" "$lidar_timeout"; then
    echo "[slam] verify: ERROR no LiDAR data on $lidar_topic after ${lidar_timeout}s" >&2
    echo "[slam] verify:        (bag not playing, driver not publishing, or wrong topic)" >&2
    kill -TERM "$roslaunch_pid" 2>/dev/null || true
    return 1
  fi

  if ! wait_for_topic_message /Odometry "$odom_timeout"; then
    echo "[slam] verify: ERROR /Odometry did not publish within ${odom_timeout}s of the first LiDAR frame" >&2
    kill -TERM "$roslaunch_pid" 2>/dev/null || true
    return 1
  fi
  if ! wait_for_topic_message /cloud_registered "$odom_timeout"; then
    echo "[slam] verify: ERROR /cloud_registered did not publish within ${odom_timeout}s" >&2
    kill -TERM "$roslaunch_pid" 2>/dev/null || true
    return 1
  fi

  # Which binary is actually running?  roslaunch executes the path below, so
  # the process arguments are the end-to-end answer (a PATH entry or a stale
  # devel space would show up here).
  expected="$workspace/devel/lib/fast_lio/fastlio_mapping"
  proc=$(pgrep -af 'fastlio_mapping' 2>/dev/null | grep -v 'pgrep' | head -n 1 || true)
  if [ -z "$proc" ]; then
    echo "[slam] verify: ERROR no fastlio_mapping process found" >&2
    kill -TERM "$roslaunch_pid" 2>/dev/null || true
    return 1
  fi
  case "$proc" in
    *"$expected"*) ;;
    *)
      echo "[slam] verify: ERROR the running process is not the validated binary" >&2
      echo "[slam] verify:        expected: $expected" >&2
      echo "[slam] verify:        running : $proc" >&2
      kill -TERM "$roslaunch_pid" 2>/dev/null || true
      return 1
      ;;
  esac

  # The ICP backend publishes its own odometry under a different node name; if
  # it is somehow also running, the dashboard would mix two map sources.
  if rosnode list 2>/dev/null | grep -qx '/lidar_odometry'; then
    echo "[slam] verify: WARNING /lidar_odometry (built-in ICP) is also running;" >&2
    echo "[slam] verify:          two SLAM sources feed different topics, so make sure" >&2
    echo "[slam] verify:          nothing else consumes it." >&2
  fi

  echo "[slam] verify: OK backend=fastlio2 workspace=$workspace"
  echo "[slam] verify:    /laserMapping, $lidar_topic, /Odometry and /cloud_registered are live"
}

cleanup() {
  for pid in "${PIDS[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

if [ "$BACKEND" = "fastlio2" ]; then
  # Resolve the workspace.  An explicitly configured FASTLIO_WS is
  # authoritative (wrong value => error), otherwise the known locations and a
  # shallow search under $HOME are used.
  if ! fastlio2_resolve "$HERE"; then
    echo "start_slam: FAST-LIO2 workspace could not be resolved:" >&2
    echo "start_slam:   $FASTLIO_RESOLVE_ERROR" >&2
    echo "start_slam: workspaces that were checked:" >&2
    while IFS= read -r _ws; do
      [ -n "$_ws" ] || continue
      if fastlio2_has_build "$_ws"; then
        echo "start_slam:   $_ws (built)"
      else
        echo "start_slam:   $_ws (no build)"
      fi
    done < <(fastlio2_workspace_candidates "$HERE")
    echo "start_slam: pin the right one for this machine:" >&2
    echo "start_slam:   echo 'FASTLIO_WS=/path/to/ws' >> $(lidar_env_file)" >&2
    echo "start_slam: or export FASTLIO_WS=/path/to/ws for this run." >&2
    exit 2
  fi
  unset _ws
  FASTLIO_WORKSPACE="$FASTLIO_RESOLVED_WS"
  FASTLIO_MSG_PKG="$(fastlio2_msg_package "$FASTLIO_WORKSPACE")"
  FASTLIO_BUILD_TYPE="$(fastlio2_build_type "$FASTLIO_WORKSPACE")"
  FASTLIO_CMAKE_STATE="$(fastlio2_source_cmake_state "$FASTLIO_WORKSPACE")"
  FASTLIO_CACHE_TYPE="$(sed -n 's/^CMAKE_BUILD_TYPE:STRING=//p' \
    "$FASTLIO_WORKSPACE/build/CMakeCache.txt" 2>/dev/null | head -n 1)"

  if ! command -v roslaunch >/dev/null 2>&1; then
    echo "start_slam: roslaunch not found; source /opt/ros/melodic/setup.bash" >&2
    exit 2
  fi

  if [ "$FASTLIO_RESOLVED_SOURCE" = "auto" ]; then
    echo "[slam] WARNING FASTLIO_WS is not configured; using automatic discovery." >&2
    echo "[slam]         A validated run should pin the build it was measured with:" >&2
    echo "[slam]           echo 'FASTLIO_WS=$FASTLIO_WORKSPACE' >> $(lidar_env_file)" >&2
    echo "[slam]         resolved workspace: $FASTLIO_WORKSPACE" >&2
  fi

  # Release build required: the validated throughput numbers come from -O3
  # -DNDEBUG.  The cache alone is not trusted (upstream SET(CMAKE_BUILD_TYPE
  # "Debug") shadows it), so the effective compile flags decide.
  if [ "$FASTLIO_BUILD_TYPE" != "release" ]; then
    if [ "${ALLOW_DEBUG_BUILD:-0}" != "1" ]; then
      echo "start_slam: the FAST-LIO2 build in $FASTLIO_WORKSPACE is not a Release build." >&2
      echo "start_slam:   effective compiler flags: $FASTLIO_BUILD_TYPE" >&2
      echo "start_slam:   CMakeCache CMAKE_BUILD_TYPE: ${FASTLIO_CACHE_TYPE:-unknown}" >&2
      echo "start_slam:   source CMakeLists.txt: $FASTLIO_CMAKE_STATE" >&2
      echo "start_slam: rebuild it as Release (or set ALLOW_DEBUG_BUILD=1 for a" >&2
      echo "start_slam: diagnostic run only):" >&2
      echo "start_slam:   cd $FASTLIO_WORKSPACE && catkin_make -DCMAKE_BUILD_TYPE=Release" >&2
      exit 4
    fi
    echo "[slam] WARNING ALLOW_DEBUG_BUILD=1: using a non-Release FAST-LIO2 build" >&2
    echo "[slam]         (flags: $FASTLIO_BUILD_TYPE); throughput numbers do not apply" >&2
  fi
  if [ "$FASTLIO_CMAKE_STATE" = "hardcoded-debug" ]; then
    echo "[slam] WARNING $FASTLIO_WORKSPACE/src/FAST_LIO/CMakeLists.txt still hardcodes" >&2
    echo "[slam]         SET(CMAKE_BUILD_TYPE \"Debug\"); a rebuild would revert to Debug." >&2
    echo "[slam]         apply patches/fast_lio_release.patch to that checkout." >&2
  fi

  echo "[slam] backend: FAST-LIO2"
  echo "[slam] workspace: $FASTLIO_WORKSPACE (from ${FASTLIO_RESOLVED_SOURCE})"
  echo "[slam] binary: $FASTLIO_WORKSPACE/devel/lib/fast_lio/fastlio_mapping"
  echo "[slam] build: $FASTLIO_BUILD_TYPE (cache: ${FASTLIO_CACHE_TYPE:-unknown}, source: $FASTLIO_CMAKE_STATE)"
  echo "[slam] message package: $FASTLIO_MSG_PKG"
  echo "[slam] launch: lidar_slam_bridge mid360_slam_web.launch (converter + laserMapping + exporter)"
  echo "[slam] mode: $MODE; loop closure: $([ "$LOOP_CLOSURE" = "1" ] && echo on || echo off)"
  echo "[slam] queues: lidar=$LIDAR_QUEUE_SIZE imu=$IMU_QUEUE_SIZE lidar_buffer=$LIDAR_BUFFER_SIZE"
  echo "[slam] config: $(lidar_env_summary)"

  if [ "$CHECK_ONLY" = 1 ]; then
    echo "[slam] --check: OK, nothing was started."
    exit 0
  fi

  # shellcheck disable=SC1090
  source "$FASTLIO_WORKSPACE/devel/setup.bash"
  # A catkin setup.bash rebuilds ROS_PACKAGE_PATH from its own workspace, so put
  # this checkout back: the launch file and exporter always come from here, even
  # when the FAST-LIO2 binary lives elsewhere.
  export ROS_PACKAGE_PATH="$HERE/slam_ws/src:${ROS_PACKAGE_PATH:-}"

  FASTLIO_ARGS=("map_port:=$MAP_PORT"
                "backend_name:=${SLAM_NAME:-$BACKEND}"
                "custom_msg_pkg:=$FASTLIO_MSG_PKG"
                "lidar_queue_size:=$LIDAR_QUEUE_SIZE"
                "imu_queue_size:=$IMU_QUEUE_SIZE"
                "lidar_buffer_size:=$LIDAR_BUFFER_SIZE"
                "loop_closure:=$([ "$LOOP_CLOSURE" = "1" ] && echo true || echo false)")
  if [ -n "${LIDAR_TOPIC:-}" ]; then
    FASTLIO_ARGS+=("input_topic:=$LIDAR_TOPIC")
  fi
  # converter + laserMapping + exporter (8766)
  roslaunch lidar_slam_bridge mid360_slam_web.launch "${FASTLIO_ARGS[@]}" &
  ROSLAUNCH_PID="$!"
  PIDS+=("$ROSLAUNCH_PID")

  if [ "$SLAM_VERIFY" = "1" ]; then
    verify_fastlio2_runtime "$ROSLAUNCH_PID" "$FASTLIO_WORKSPACE" &
    VERIFY_PID="$!"
  fi

  RC=0
  wait "$ROSLAUNCH_PID" || RC=$?
  if [ -n "${VERIFY_PID:-}" ]; then
    wait "$VERIFY_PID" 2>/dev/null || true
  fi
  exit "$RC"
fi

if [ "$BACKEND" = "builtin" ]; then
  echo "[slam] backend: built-in ICP odometry (no FAST-LIO2, no build)"
  echo "[slam] WARNING this backend drifts and has no inertial compensation;" >&2
  echo "[slam]         do not use it for mapping runs." >&2
  if [ "$CHECK_ONLY" = 1 ]; then
    echo "[slam] --check: OK (python-scipy present), nothing was started."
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
    echo "[slam] --check: OK, nothing was started."
    exit 0
  fi
fi

echo "[slam] starting exporter -> tcp://127.0.0.1:${MAP_PORT}"
rosrun lidar_slam_bridge slam_web_bridge.py \
  _server_port:="$MAP_PORT" \
  _backend_name:="${SLAM_NAME:-$BACKEND}" &
PIDS+=("$!")

wait
