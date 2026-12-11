#!/usr/bin/env bash
# Start everything needed for the full dashboard, in the right order.
#
#   ROS master (roscore, reused when one is already running)
#   Flux/WebSocket dashboard + Cloudflare tunnel  (python3, port 5000)
#   live point-cloud bridge                       (ROS python2, tcp 8765)
#   SLAM (FAST-LIO2 or built-in ICP + exporter)    (ROS python2, tcp 8766)
#   incremental DSM worker                        (python3, NumPy only)
#
# Nothing is built and nothing is downloaded: if ROS Melodic and Python 3 are
# installed, this works on a fresh Ubuntu 18.04 machine.
#
# Usage:
#   scripts/start_all.sh                  # dashboard + bridge + SLAM + DEM (driver already running)
#   scripts/start_all.sh --live           # ... plus the Livox driver (direct sensor stream)
#   scripts/start_all.sh --bag            # ... and replay the default bag
#   scripts/start_all.sh /path/to/x.bag   # ... and replay that bag
#   scripts/start_all.sh --bag=/path/x.bag
#   scripts/start_all.sh --file /path/dir # ... and replay the clips in dir
#   scripts/start_all.sh --file --follow  # ... and stream clips as they arrive
#   scripts/start_all.sh --file           # ... from $LIDAR_BAG_DIR
#   scripts/start_all.sh --nano           # Jetson Nano: ~/mx_ws, eth0, venv Python
#   NO_TUNNEL=1 scripts/start_all.sh      # skip the Cloudflare tunnel
#   NO_SLAM=1 / NO_DEM=1 / NO_BRIDGE=1 to leave a component out
#
# Backend: FAST-LIO2 is the default (SLAM_BACKEND=fastlio2).  The drift-prone
# built-in ICP backend has to be requested explicitly and is refused in live
# mode unless ALLOW_BUILTIN_LIVE=1.  There is no silent fallback.
#
# Machine profiles (scripts/profiles/*.env) hold the hardware-specific values.
# --nano selects the Jetson profile; --laptop selects the laptop one; with
# neither, the platform decides (aarch64 -> nano, x86_64 -> laptop) and the
# choice is printed at startup.  An exported LIDAR_PROFILE overrides the
# platform default.
#
# A bag is played once.  When it reaches the end, every component is stopped
# and the script exits; Ctrl-C stops everything earlier.
#
# A folder of short clips (e.g. 10 s segments written by record_sensors.sh, one
# dated folder per recording day) is stitched into one bag on a continuous timeline (scripts/play_bag.sh, tools/
# stitch_clips.py) and replayed once, so the dashboard, global map, trajectory
# and DEM accumulate as if the whole run had arrived as one bag -- which is
# what the SLAM and DEM components need.  `--folder` is an alias for `--file`.
#
# Add --follow when the folder is still being written: each clip is then played
# as soon as it lands (the SLAM nodes stay up between clips) instead of waiting
# for a stitch of the whole recording.  It is chosen automatically when a clip
# arrived less than LIDAR_FOLLOW_WINDOW (default 120) seconds ago.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

# ROS Melodic is Python 2. If a Python 3 environment (venv, ~/.local, conda)
# has put its site-packages on PYTHONPATH, roscore/rosnode/roslaunch/rospy fail
# with a SyntaxError and the dashboard shows FAST-LIO2 as OFFLINE. Strip those
# entries before sourcing ROS; Python 3 still finds its own user site normally.
# shellcheck source=scripts/ros_py2_env.sh
source "$HERE/scripts/ros_py2_env.sh"
ros_py2_sanitize

# Jetson Nano: OpenBLAS otherwise guesses the wrong ARM core and the Python 3
# webapp dies with SIGILL. Only set it on ARMv8 so x86 hosts are untouched.
case "$(uname -m 2>/dev/null)" in
  aarch64|arm64) export OPENBLAS_CORETYPE="${OPENBLAS_CORETYPE:-ARMV8}" ;;
esac

# Folder used by a bare `--file`: the newest dated recording folder written by
# record_sensors.sh (~/sensor_recording/<YYYY-MM-DD>/lidar_data), falling back
# to the old flat layout.  LIDAR_BAG_DIR overrides it.
default_bag_dir() {
  local base="${LIDAR_BAG_DIR:-$HOME/sensor_recording}" d
  if [ -n "${LIDAR_BAG_DIR:-}" ]; then
    echo "$LIDAR_BAG_DIR"
    return
  fi
  while IFS= read -r d; do
    if [ -n "$(find "$d" -maxdepth 2 \( -type f -o -type l \) -name '*.bag' -print -quit 2>/dev/null)" ]; then
      echo "$d"
      return
    fi
  done < <(find "$base" -maxdepth 1 -type d \
             -name '[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9]' 2>/dev/null | LC_ALL=C sort -r)
  echo "$base/lidar_data"
}

# Clips are counted one level down too, so a dated folder works as well as the
# lidar_data folder inside it.
count_clips() {
  local n
  n=$(find "$1" -maxdepth 1 \( -type f -o -type l \) -name '*.bag' -print | wc -l | tr -d ' ')
  if [ "$n" = 0 ]; then
    n=$(find "$1" -maxdepth 2 \( -type f -o -type l \) -name '*.bag' -print | wc -l | tr -d ' ')
  fi
  echo "$n"
}

usage() {
  echo "usage: $0 [--live | --bag | --bag=<file> | <file.bag> | --file <dir>] [--help]" >&2
  echo "  (no argument)       live LiDAR from an already-running driver" >&2
  echo "  --live              start the Livox MID-360S driver, then use it directly" >&2
  echo "  --bag               replay the first .bag in $HERE (once)" >&2
  echo "  <file.bag>          replay that bag (also --bag=<file>)" >&2
  echo "  --file <dir>        stitch the .bag files in <dir> into one continuous run" >&2
  echo "  --file --follow     stream the clips in <dir> as they arrive (live-ish)" >&2
  echo "  --file --no-follow  always stitch, even if the folder is still growing" >&2
  echo "  --file              same, for the newest folder in ~/sensor_recording" >&2
  echo "  --file=<dir>        a dated folder or its lidar_data/ both work" >&2
  echo "  --nano              Jetson Nano profile (~/mx_ws, eth0, ~/venvs/mx)" >&2
  echo "  --laptop            laptop profile (default on x86_64)" >&2
  echo "  --profile=<name>    any profile in scripts/profiles/<name>.env" >&2
  echo "  env: NO_TUNNEL=1 NO_DEM=1 NO_SLAM=1 NO_BRIDGE=1 BAG_LOOP=--loop" >&2
  echo "       SLAM_BACKEND=fastlio2|builtin|external (default fastlio2)" >&2
  echo "       LIDAR_PROFILE=laptop|nano|auto  ALLOW_BUILTIN_LIVE=1" >&2
  echo "       LIDAR_FOLLOW=1/0 LIDAR_FOLLOW_IDLE=30 LIDAR_FOLLOW_WINDOW=120" >&2
  echo "       LIVOX_IP=10.77.77.193 LIVOX_HOST_IP=10.77.77.5 LIVOX_IFACE=enp0s31f6" >&2
  echo "       LIVOX_NM_UNMANAGE=0 LIVOX_READY_TIMEOUT=25 LIVOX_READY_CHECK=0" >&2
}

if [ -f /opt/ros/melodic/setup.bash ]; then
  # ROS's setup.sh forwards "$@" to _setup_util.py, so our own arguments
  # ("--bag", a bag path, "--help") would be handed to the ROS setup and
  # replace its generated script with something that is then sourced.
  # Hide them while sourcing, then restore them.
  _LIDAR_ARGS=("$@")
  set --
  # shellcheck disable=SC1091
  source /opt/ros/melodic/setup.bash
  set -- "${_LIDAR_ARGS[@]}"
  unset _LIDAR_ARGS
fi

PLAY_BAG=0
LIVE=0
BAG_PATH=""
BAG_DIR=""
DIR_REQUESTED=0
FOLLOW_ARGS=()
PROFILE_REQUESTED=""
while [ $# -gt 0 ]; do
  case "$1" in
    --live)
      LIVE=1
      ;;
    --nano)
      PROFILE_REQUESTED="nano"
      ;;
    --laptop)
      PROFILE_REQUESTED="laptop"
      ;;
    --profile)
      [ $# -ge 2 ] || { echo "start_all: --profile needs a name" >&2; exit 2; }
      PROFILE_REQUESTED="$2"
      shift
      ;;
    --profile=*)
      PROFILE_REQUESTED="${1#*=}"
      ;;
    --follow)
      FOLLOW_ARGS+=(--follow)
      ;;
    --no-follow|--stitch)
      FOLLOW_ARGS+=(--no-follow)
      ;;
    --bag)
      PLAY_BAG=1
      ;;
    --bag=*)
      PLAY_BAG=1
      BAG_PATH="${1#*=}"
      ;;
    --file|--folder)
      PLAY_BAG=1
      DIR_REQUESTED=1
      # `--file <dir>` takes the next argument when it is a path; a bare
      # `--file` (or one followed by another option) uses the default folder.
      if [ $# -ge 2 ] && [ "${2#-}" = "$2" ]; then
        BAG_DIR="$2"
        shift
      else
        BAG_DIR="$(default_bag_dir)"
      fi
      ;;
    --file=*|--folder=*)
      PLAY_BAG=1
      DIR_REQUESTED=1
      BAG_DIR="${1#*=}"
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --*)
      echo "start_all: unknown option: $1" >&2
      usage
      exit 2
      ;;
    *)
      # A bare argument is the bag to replay.
      PLAY_BAG=1
      BAG_PATH="$1"
      ;;
  esac
  shift
done

if [ "$LIVE" = "1" ] && [ "$PLAY_BAG" = "1" ]; then
  echo "start_all: --live cannot be combined with a bag/folder replay" >&2
  usage
  exit 2
fi

# Machine profile: hardware-specific values (FAST-LIO2 workspace, Livox port,
# Python 3 interpreter) live in scripts/profiles/<name>.env, never in this
# script.  The environment still wins, so `FASTLIO_WS=/other ./start_all.sh`
# works as before.  LIDAR_PROFILE is exported so every child script resolves
# the same profile.
# shellcheck source=scripts/machine_profile.sh
source "$HERE/scripts/machine_profile.sh"
if ! machine_profile_apply "$HERE" "$PROFILE_REQUESTED"; then
  exit 2
fi

# The default backend is FAST-LIO2 on both machines.  Resolve it here and
# export it, so start_slam.sh is told explicitly instead of falling back to
# whatever its own default happens to be.  An invalid value is left to
# start_slam.sh, which reports it and exits.
export SLAM_BACKEND="${SLAM_BACKEND:-fastlio2}"

# Dashboard + DSM worker (Python 3).  The nano profile points this at
# ~/venvs/mx/bin/python3, so the venv does not have to be activated.
PY3="$(lidar_python3)" || exit 2
export LIDAR_PYTHON3="$PY3"

if [ "$LIVE" = "1" ] && [ "$SLAM_BACKEND" = "builtin" ] \
   && [ "${ALLOW_BUILTIN_LIVE:-0}" != "1" ]; then
  echo "start_all: refusing to start the built-in ICP backend in live mode." >&2
  echo "start_all:   Live mapping needs FAST-LIO2.  Use SLAM_BACKEND=fastlio2" >&2
  echo "start_all:   (the default), or ALLOW_BUILTIN_LIVE=1 for a diagnostic run." >&2
  exit 3
fi

# Tell start_slam.sh which mode this is.  Live mode refuses the drift-prone ICP
# backend, so the mode has to be explicit rather than inferred from "a driver
# happens to be running".
if [ "$LIVE" = "1" ]; then
  export LIDAR_MODE="live"
elif [ "$PLAY_BAG" = "1" ]; then
  export LIDAR_MODE="replay"
fi

echo "[start_all] profile: $(machine_profile_summary)"
echo "[start_all] backend: $SLAM_BACKEND"

BAG_ARGS=()
if [ "$DIR_REQUESTED" = 1 ]; then
  case "$BAG_DIR" in
    "~"/*) BAG_DIR="$HOME/${BAG_DIR#\~/}" ;;
    /*) ;;                      # absolute, use as given
    *) BAG_DIR="$(pwd)/$BAG_DIR" ;;
  esac
  if [ ! -d "$BAG_DIR" ]; then
    echo "start_all: folder not found: $BAG_DIR" >&2
    usage
    exit 2
  fi
  CLIPS=$(count_clips "$BAG_DIR")
  if [ "$CLIPS" = 0 ]; then
    echo "start_all: no .bag files in $BAG_DIR (or in its lidar_data/ subfolder)" >&2
    exit 2
  fi
  BAG_PATH=""
  BAG_ARGS+=(--folder "$BAG_DIR")
  BAG_ARGS+=("${FOLLOW_ARGS[@]}")
  echo "start_all: folder playback: $CLIPS clip(s) from $BAG_DIR"
fi
if [ -n "$BAG_PATH" ]; then
  case "$BAG_PATH" in
    "~"/*) BAG_PATH="$HOME/${BAG_PATH#\~/}" ;;
    /*) ;;                      # absolute, use as given
    *) BAG_PATH="$(pwd)/$BAG_PATH" ;;
  esac
  if [ ! -f "$BAG_PATH" ]; then
    echo "start_all: bag not found: $BAG_PATH" >&2
    usage
    exit 2
  fi
  BAG_ARGS+=("$BAG_PATH")
fi

WEB_ARGS=()
if [ "${NO_TUNNEL:-0}" = "1" ]; then
  WEB_ARGS+=(--no-tunnel)
fi

PIDS=()
BAG_PID=""

# Refuse to attach to a stack that is already running.  The backend is the only
# process that binds the web port and both ingest ports, so if any of them is
# busy the new backend dies on bind while the readiness probe below answers
# from the *old* server -- the script then reports success and keeps feeding
# nothing.  Failing here is what makes a restart predictable.
port_in_use() {
  (exec 3<>"/dev/tcp/127.0.0.1/$1") >/dev/null 2>&1
}
check_port() {
  local name="$1" port="$2" var="$3"
  if port_in_use "$port"; then
    echo "[start_all] ERROR: port $port ($name) is already in use, so another" >&2
    echo "[start_all]        dashboard/SLAM stack is probably still running." >&2
    echo "[start_all]        stop it first (Ctrl+C in its terminal, or find it with" >&2
    echo "[start_all]        'ss -ltnp | grep :$port'), or use ${var}=<other port>." >&2
    exit 1
  fi
}
check_port "dashboard" "${LIDAR_WEB_PORT:-5000}" "LIDAR_WEB_PORT"
check_port "SLAM map ingest" "${LIDAR_MAP_PORT:-8766}" "LIDAR_MAP_PORT"
check_port "live bridge ingest" "${LIDAR_INGEST_PORT:-8765}" "LIDAR_INGEST_PORT"
# Stop a process and everything it spawned.  roslaunch is the parent of the
# actual ROS nodes, so killing only roslaunch can leave a driver/odometry node
# behind and holding the ROS master or a sensor socket.
kill_tree() {
  local pid="$1" sig="$2" child
  for child in $(pgrep -P "$pid" 2>/dev/null); do
    kill_tree "$child" "$sig"
  done
  kill -"$sig" "$pid" 2>/dev/null || true
}
cleanup() {
  for pid in "${PIDS[@]}"; do
    kill_tree "$pid" TERM
  done
  # A component that ignores SIGTERM would keep the port / ROS master busy for
  # the next run, so give everything a moment and then insist.
  sleep 1
  for pid in "${PIDS[@]}"; do
    kill_tree "$pid" KILL
  done
}
trap cleanup EXIT INT TERM

echo "== backend =="
"$LIDAR_PYTHON3" webapp/app.py "${WEB_ARGS[@]}" &
PIDS+=("$!")

WEB_URL="http://127.0.0.1:${LIDAR_WEB_PORT:-5000}"
WEB_PID="${PIDS[0]}"
WEB_READY=0
for _ in $(seq 1 30); do
  if curl -s --max-time 1 "$WEB_URL/api/status" >/dev/null 2>&1; then
    WEB_READY=1
    break
  fi
  # The backend died (bad port, missing dependency, traceback): stop here
  # rather than start three more processes that can only log connection
  # refused for the rest of the session.
  if ! kill -0 "$WEB_PID" 2>/dev/null; then
    break
  fi
  sleep 0.5
done

if [ "$WEB_READY" != "1" ]; then
  echo "[start_all] ERROR: the web backend never answered on $WEB_URL" >&2
  echo "[start_all]        see the traceback above; no other component was started." >&2
  exit 1
fi

# ROS master.  rosbag, the bridge, the odometry node and the exporter are all
# ROS nodes: without a master they exit with "Unable to communicate with
# master", which looks exactly like a dead bridge and an empty dashboard.
# Reuse a master that is already running, otherwise start one.
if [ "${NO_SLAM:-0}" != "1" ] || [ "${NO_BRIDGE:-0}" != "1" ] || [ "$PLAY_BAG" = "1" ] || [ "$LIVE" = "1" ]; then
  if ! command -v roscore >/dev/null 2>&1; then
    echo "[start_all] ERROR: ROS not found; source /opt/ros/melodic/setup.bash" >&2
    echo "[start_all]        no ROS component was started." >&2
    exit 1
  fi
  if rosnode list >/dev/null 2>&1; then
    echo "== ROS master (already running at ${ROS_MASTER_URI:-http://localhost:11311}) =="
  else
    echo "== ROS master (roscore) =="
    roscore >"${LIDAR_ROSCORE_LOG:-/tmp/lidar_roscore.log}" 2>&1 &
    PIDS+=("$!")
    ROS_READY=0
    for _ in $(seq 1 60); do
      if rosnode list >/dev/null 2>&1; then
        ROS_READY=1
        break
      fi
      sleep 0.25
    done
    if [ "$ROS_READY" != "1" ]; then
      echo "[start_all] ERROR: roscore never came up; see ${LIDAR_ROSCORE_LOG:-/tmp/lidar_roscore.log}" >&2
      exit 1
    fi
  fi
fi

if [ "${NO_DEM:-0}" != "1" ]; then
  echo "== DEM worker =="
  "$HERE/scripts/start_dem.sh" &
  PIDS+=("$!")
fi

# Direct sensor mode: bring up the Livox driver before the bridge and SLAM, so
# the same topic auto-detection they use for a bag finds /livox/lidar and
# /livox/imu as soon as they start.
if [ "$LIVE" = "1" ]; then
  # start_live.sh is backgrounded, so let it use non-interactive sudo.  Cache
  # the credentials here first when this script has a terminal.
  if [ "${LIVOX_SETUP_NET:-1}" != "0" ] && [ "$(id -u)" != "0" ] \
     && ! sudo -n true 2>/dev/null && [ -t 0 ]; then
    echo "== network setup needs sudo (assigns ${LIVOX_HOST_CIDR:-10.77.77.5/24}) =="
    sudo -v || true
  fi
  echo "== live LiDAR driver =="
  "$HERE/scripts/start_live.sh" &
  LIVE_PID="$!"
  PIDS+=("$LIVE_PID")
  sleep 2
  if ! kill -0 "$LIVE_PID" 2>/dev/null; then
    # start_live.sh exits 0 when a Livox driver is already publishing (it used
    # to park in `sleep 3600` forever, which looked like a hang).  Only a
    # non-zero status means the driver really failed.
    LIVE_RC=0
    wait "$LIVE_PID" || LIVE_RC=$?
    if [ "$LIVE_RC" != 0 ]; then
      echo "[start_all] ERROR: the Livox driver failed to start (rc $LIVE_RC); see the [live] messages above" >&2
      exit 1
    fi
    echo "[start_all] reusing the Livox driver that is already running"
  fi
fi

# Playback goes first so its topics exist before the ROS nodes look for them.
if [ "$PLAY_BAG" = "1" ]; then
  if [ "$DIR_REQUESTED" = 1 ]; then
    echo "== clip playback (stitched or streamed as clips arrive) =="
  else
    echo "== bag playback =="
  fi
  "$HERE/scripts/play_bag.sh" "${BAG_ARGS[@]}" &
  BAG_PID="$!"
  PIDS+=("$BAG_PID")
  sleep 2
fi

if [ "${NO_SLAM:-0}" != "1" ]; then
  echo "== SLAM =="
  "$HERE/scripts/start_slam.sh" &
  SLAM_PID="$!"
  PIDS+=("$SLAM_PID")
  # start_slam exits immediately (no FAST-LIO2 build, missing scipy, ...).
  # Without this check the dashboard just says "offline" forever and the
  # reason scrolls away with the startup output.
  sleep 2
  if ! kill -0 "$SLAM_PID" 2>/dev/null; then
    echo "[start_all] ERROR: the SLAM process exited during startup, so the" >&2
    echo "[start_all]        dashboard will show the SLAM backend as offline." >&2
    echo "[start_all]        see the start_slam messages above." >&2
  fi
fi

if [ "${NO_BRIDGE:-0}" != "1" ]; then
  echo "== live bridge =="
  "$HERE/scripts/start_bridge.sh" &
  PIDS+=("$!")
fi

echo
echo "dashboard: http://127.0.0.1:${LIDAR_WEB_PORT:-5000}/"
LAN_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
if [ -n "$LAN_IP" ]; then
  echo "dashboard: http://${LAN_IP}:${LIDAR_WEB_PORT:-5000}/  (same LAN)"
fi
if [ -n "$BAG_PID" ]; then
  if [ "$DIR_REQUESTED" = 1 ]; then
    echo "the clips play as one continuous run; everything stops at its end"
  else
    echo "the bag plays once; everything stops when it ends (Ctrl+C to stop early)"
  fi
  # Wait only for the playback: when the recording is over there is nothing
  # left to show, so the whole stack is torn down by the EXIT trap.
  wait "$BAG_PID" 2>/dev/null || true
  echo
  if [ "$DIR_REQUESTED" = 1 ]; then
    echo "[start_all] clip sequence finished; stopping the dashboard, bridge, SLAM and DEM"
  else
    echo "[start_all] bag finished; stopping the dashboard, bridge, SLAM and DEM"
  fi
  exit 0
fi
if [ "$LIVE" = "1" ]; then
  echo "the Livox MID-360S is live; everything runs until Ctrl+C"
fi
echo "press Ctrl+C to stop everything"
wait
