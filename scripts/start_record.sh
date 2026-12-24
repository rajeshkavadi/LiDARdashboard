#!/usr/bin/env bash
# Standalone LiDAR recording: Livox driver + FAST-LIO2 + one recording node.
#
#   Laptop:  ./scripts/start_record.sh --live
#   Jetson:  ./scripts/start_record.sh --nano --live
#   + raw bag (validation runs only):
#            ./scripts/start_record.sh --live --bag
#   No sensor attached (laptop validation):
#            ./scripts/start_record.sh --replay /path/to/livox.bag
#
# It starts:
#   1. the Livox MID-360S driver (reusing one that is already publishing),
#   2. the PointCloud2 -> CustomMsg converter + FAST-LIO2 (laserMapping), or
#      FAST-LIO2 directly when the driver publishes the CustomMsg type that the
#      build was compiled for (--custommsg),
#   3. record_session.py, which writes one PCD + IMU CSV + odometry CSV per
#      chunk (60 s by default) under ~/sayooj/sensor_recording/<date>/<time>/,
#   4. the stripped-down web UI: Flask, the ROS live bridge and the Cloudflare
#      tunnel.  The printed links are the local URL, the same-LAN URL and the
#      Cloudflare public URL.
#
# The web UI has LIVE VIEW (front/back/left/right/top/free, colour and
# max-points controls) and a DSM tab.  There is no map exporter and no map
# ingest (port 8766): the GLOBAL MAP is disabled.  The DSM tab renders the
# live preview snapshot that the incremental DSM worker publishes after each
# closed chunk (/api/dsm/live); the exact GeoTIFF is still written to the
# session folder when the recording stops.  Use --no-web (or RECORD_NO_WEB=1)
# to record without the web UI.  RViz and the built-in ICP backend are not
# started.  The backend is pinned to FAST-LIO2 and the actual running binary
# is verified before the recorder is allowed to open a file.
#
# Run it as your normal user.  Only the sensor network setup inside
# start_live.sh needs sudo, and it uses `sudo -n` for that.  A root run is
# supported for compatibility (files/dirs are chowned back), but it is not
# recommended.
#
# Session layout (per chunk, all three files share the same chunk number):
#   chunk_0000.pcd        binary PCD, x y z intensity (float32)
#   chunk_0000_imu.csv    acc in g, gyro in rad/s (Livox convention)
#   chunk_0000_odom.csv   /Odometry pose (+ twist as published)
#   index.csv             one row per closed chunk
#   health.csv            1 Hz CPU/mem/temp/freq/disk/queue/topic rates
#   session.json          machine + backend + format metadata
#   recording.log         recorder + shell log
#   final_report.txt      automatic quality report written when the run ends
#   gps_raw.nmea          whole-session raw NMEA stream from gpsd (live mode)
#   gps.csv               whole-session GPS fixes (one row per GGA fix)
#   gps.log               GPS logger output (gpsd connection / summary)
#   dsm_geo.tif           post-record georeferenced DSM (Float32 GeoTIFF,
#                         WGS-84 / UTM, metres above MSL) written after the
#                         recorder stops in --live mode when GPS is recorded
#   dsm_geo.json          CRS, georeferencing fit, counts, caveats/warnings
#   dsm_geo.log           post-record DSM processing log
#   dsm_geo_top.png       north-up top-view preview of the DSM (EPSG/bounds/
#                         georef mode embedded as PNG text metadata)
#   dsm_geo_iso.png       isometric 3-D preview of the DSM (same metadata)
#   .dsm_incremental/     incremental DSM worker state (atomic state.npz +
#                         worker_status.json; kept for crash recovery)
#   dsm_incremental.log   incremental DSM worker log (per-chunk progress)
#   raw_livox_*.bag       only with --bag
#
# DSM processing: in --live mode a low-priority worker
# (tools/incremental_dsm.py, nice 19, idle I/O, single-threaded BLAS)
# summarises each closed chunk while recording continues.  After Ctrl+C the
# recorder closes the last chunk, the worker drains the remaining chunks and
# applies the final corridor/voxel/rank merge, georeferencing, GeoTIFF and PNG
# previews (only at the end).  If the incremental path fails, the existing
# batch tools/post_record_dsm.py runs as fallback on the same session folder.
#
# Usage:
#   scripts/start_record.sh --live [options]
#   scripts/start_record.sh --nano --live [options]
#
# Options:
#   --nano | --laptop | --profile=<name>   machine profile (default: platform)
#   --bag                     also record a raw rosbag of /livox/lidar,
#                             /livox/imu and /Odometry in the session folder
#   --chunk-seconds <s>       PCD/CSV chunk length (default 60)
#   --queue-size <n>          base queue scale (default 40).  Derives the
#                             per-stream defaults imu=100n, odom=10n, cloud=n/2
#                             (min 4), i.e. 4000 / 400 / 20 for n=40.
#   --queue-imu <n>           override the IMU queue depth (messages)
#   --queue-odom <n>          override the odometry queue depth (messages)
#   --queue-cloud <n>         override the registered-cloud queue depth
#   --reorder-seconds <s>     keep a chunk open this long after its end so
#                             delayed IMU/odometry still reaches it (default 5)
#   --input-format <fmt>      auto | pointcloud2 | custommsg (default auto).
#                             auto: PointCloud2 -> converter, unless the driver
#                             already publishes the CustomMsg type this
#                             FAST-LIO2 build expects.
#   --pointcloud2             force the converter path (sensor_msgs/PointCloud2)
#   --custommsg               force direct CustomMsg input; requires a
#                             livox_ros_driver2 FAST-LIO2 build and a driver
#                             publishing livox_ros_driver2/CustomMsg
#   --min-free-gb <g>         stop recording below this free space (default 1)
#   --session-root <dir>      default ~/sayooj/sensor_recording
#   --no-web                  do not start the web UI / live bridge / tunnel
#   --no-email                do not email the Cloudflare/local links (also
#                             RECORD_EMAIL=0); the Cloudflare URL is still
#                             printed in the terminal when the tunnel is ready
#   --no-gps                  do not record GPS (gps_raw.nmea / gps.csv).
#                             GPS is recorded automatically in --live mode and
#                             skipped in --replay.  It never fails the run.
#   --no-dsm                  do not run the post-record georeferenced DSM
#                             step or its incremental worker
#                             (dsm_geo.tif / dsm_geo.json / dsm_geo.log).
#                             It runs automatically after a clean --live stop
#                             when GPS was recorded; a DSM failure never fails
#                             the recording.
#   --deg <degrees>           compass heading of the LiDAR forward (+Y in the
#                             SLAM map) direction, degrees clockwise from true
#                             north (0=north, 90=east, 180=south, 270=west),
#                             e.g. --deg=270 or --deg=270degree.  Passed to
#                             post_record_dsm.py and the incremental worker.
#                             Omit it or pass 0 to use the calibrated default
#                             heading (270 deg) for stationary sessions; an
#                             explicit nonzero value overrides the GPS/SLAM
#                             trajectory fit.
#   --replay <bag>            VALIDATION ONLY: feed /livox/lidar and /livox/imu
#                             from a bag instead of the physical sensor, so the
#                             whole recording path can be tested without
#                             hardware.  Replaces --live.  The run stops by
#                             itself when the bag (or --replay-seconds) ends.
#   -h | --help
#
# Environment:
#   LIDAR_PROFILE          laptop|nano|auto (platform default)
#   FASTLIO_WS             FAST-LIO2 catkin workspace (else profile/auto)
#   LIVOX_IP / LIVOX_HOST_IP / LIVOX_IFACE / LIVOX_NM_UNMANAGE ...
#                          forwarded to scripts/start_live.sh
#   LIVOX_XFER_FORMAT      set automatically from --input-format (0 or 1),
#                          forwarded to start_live.sh
#   LIDAR_TOPIC            LiDAR topic                   (default /livox/lidar)
#   IMU_TOPIC              IMU topic                    (default /livox/imu)
#   LIDAR_QUEUE_SIZE       FAST-LIO2 LiDAR subscriber queue (default 3)
#   LIDAR_BUFFER_SIZE      FAST-LIO2 internal pending-scan cap (default 3)
#   IMU_QUEUE_SIZE         FAST-LIO2 IMU queue (default 200000)
#   RECORD_REPLAY_SECONDS  --replay: play only this many seconds (0 = all)
#   RECORD_REORDER_SECONDS chunk reorder window (same as --reorder-seconds)
#   RECORD_INPUT_FORMAT    auto | pointcloud2 | custommsg (same as flag)
#   RECORD_STOP_TIMEOUT     seconds to wait for the recorder to finalize (30)
#   RECORD_DRIVER_TIMEOUT   seconds to wait for the first LiDAR frame (90)
#   SLAM_LIDAR_TIMEOUT      seconds to wait for /laserMapping (120)
#   RECORD_NO_WEB          1 = same as --no-web
#   RECORD_NO_GPS          1 = same as --no-gps
#   RECORD_POST_DSM        0 = same as --no-dsm (default 1)
#   RECORD_DSM_WAIT_TIMEOUT seconds to wait for incremental finalization after
#                          Ctrl+C (default 600; then fallback batch runs)
#   RECORD_DSM_TASKSET     optional CPU list for taskset on the DSM worker
#                          (default unset = no affinity pinning)
#   RECORD_DEG             LiDAR forward heading clockwise from north (same as --deg)
#   LIDAR_POST_PYTHON3     Python 3 interpreter for post_record_dsm.py and the
#                          incremental DSM worker (must import numpy and
#                          tifffile; auto-detected by default)
#   GPSD_HOST / GPSD_PORT  gpsd address (default localhost / 2947)
#   LIDAR_WEB_PORT          web UI port (default 5000)
#   LIDAR_WEB_HOST          web bind address (default 0.0.0.0 = local + LAN)
#   LIDAR_INGEST_PORT       ROS live bridge ingest port (default 8765)
#   NO_TUNNEL               1 = do not start the Cloudflare Quick Tunnel
#   RECORD_EMAIL            1 = email the Cloudflare/local/LAN links when the
#                           tunnel URL is ready (default 1).  Sends only when
#                           email_credentials has non-empty sender_email and
#                           sender_password (Gmail App Password) AND recivers/
#                           has at least one valid address; otherwise skips
#                           silently and the URL is still printed in the
#                           terminal/log.
#   LIDAR_EMAIL_CREDENTIALS credentials file path
#                           (default <repo>/email_credentials)
#   LIDAR_EMAIL_RECIPIENTS_DIR
#                           recipients folder path (default <repo>/recivers)
#
# Exit status: 0 when the recorder finalized cleanly (end of --replay, or a
# clean internal stop), 130 after Ctrl+C (SIGINT), 143 after SIGTERM, 1 on any
# recording failure, 2 on a bad invocation / missing dependency / failed
# preflight.  130/143 still mean "finalized cleanly": read the RESULT line.
set -e

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

# Recording files are meant to be readable/writable by everyone on the host
# (777 directories, 666 files).  chmod is applied explicitly as well; the umask
# just avoids creating 600 files in the first place.
umask 000

LIVE=0
BAG=0
REPLAY_BAG=""
PROFILE_REQUESTED=""
ORIG_ARGS=("$@")
CHUNK_SECONDS="${RECORD_CHUNK_SECONDS:-60}"
QUEUE_SIZE="${RECORD_QUEUE_SIZE:-40}"
QUEUE_IMU="${RECORD_QUEUE_IMU:-}"
QUEUE_ODOM="${RECORD_QUEUE_ODOM:-}"
QUEUE_CLOUD="${RECORD_QUEUE_CLOUD:-}"
REORDER_SECONDS="${RECORD_REORDER_SECONDS:-5.0}"
INPUT_FORMAT="${RECORD_INPUT_FORMAT:-auto}"
MIN_FREE_GB="${RECORD_MIN_FREE_GB:-1.0}"
NO_WEB="${RECORD_NO_WEB:-0}"
NO_GPS="${RECORD_NO_GPS:-0}"
POST_DSM="${RECORD_POST_DSM:-1}"
EMAIL_NOTIFY="${RECORD_EMAIL:-1}"
POST_DEG="${RECORD_DEG:-}"
WEB_PORT="${LIDAR_WEB_PORT:-5000}"
WEB_HOST="${LIDAR_WEB_HOST:-0.0.0.0}"
INGEST_PORT="${LIDAR_INGEST_PORT:-8765}"
SESSION_ROOT="${RECORD_ROOT:-$HOME/sayooj/sensor_recording}"
RECORDER="$HERE/slam_ws/src/lidar_slam_bridge/scripts/record_session.py"
GPS_RECORDER="$HERE/scripts/record_gps.py"
POST_DSM_SCRIPT="$HERE/tools/post_record_dsm.py"
INCREMENTAL_SCRIPT="$HERE/tools/incremental_dsm.py"
EMAIL_HELPER="$HERE/scripts/send_record_links.py"
EMAIL_CREDENTIALS="${LIDAR_EMAIL_CREDENTIALS:-$HERE/email_credentials}"
EMAIL_RECIPIENTS_DIR="${LIDAR_EMAIL_RECIPIENTS_DIR:-$HERE/recivers}"
LAUNCH_FILE="mid360_record.launch"
FASTLIO_CONFIG="$HERE/slam_ws/src/lidar_slam_bridge/config/mid360_web.yaml"

usage() {
  awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"
}

need_value() {
  [ $# -ge 2 ] || { echo "start_record: $1 needs a value" >&2; exit 2; }
}

while [ $# -gt 0 ]; do
  case "$1" in
    --live) LIVE=1 ;;
    --bag) BAG=1 ;;
    --nano) PROFILE_REQUESTED="nano" ;;
    --laptop) PROFILE_REQUESTED="laptop" ;;
    --profile) need_value "$@"; PROFILE_REQUESTED="$2"; shift ;;
    --profile=*) PROFILE_REQUESTED="${1#*=}" ;;
    --chunk-seconds) need_value "$@"; CHUNK_SECONDS="$2"; shift ;;
    --chunk-seconds=*) CHUNK_SECONDS="${1#*=}" ;;
    --queue-size) need_value "$@"; QUEUE_SIZE="$2"; shift ;;
    --queue-size=*) QUEUE_SIZE="${1#*=}" ;;
    --queue-imu) need_value "$@"; QUEUE_IMU="$2"; shift ;;
    --queue-imu=*) QUEUE_IMU="${1#*=}" ;;
    --queue-odom) need_value "$@"; QUEUE_ODOM="$2"; shift ;;
    --queue-odom=*) QUEUE_ODOM="${1#*=}" ;;
    --queue-cloud) need_value "$@"; QUEUE_CLOUD="$2"; shift ;;
    --queue-cloud=*) QUEUE_CLOUD="${1#*=}" ;;
    --reorder-seconds) need_value "$@"; REORDER_SECONDS="$2"; shift ;;
    --reorder-seconds=*) REORDER_SECONDS="${1#*=}" ;;
    --input-format) need_value "$@"; INPUT_FORMAT="$2"; shift ;;
    --input-format=*) INPUT_FORMAT="${1#*=}" ;;
    --custommsg) INPUT_FORMAT="custommsg" ;;
    --pointcloud2) INPUT_FORMAT="pointcloud2" ;;
    --min-free-gb) need_value "$@"; MIN_FREE_GB="$2"; shift ;;
    --min-free-gb=*) MIN_FREE_GB="${1#*=}" ;;
    --session-root) need_value "$@"; SESSION_ROOT="$2"; shift ;;
    --session-root=*) SESSION_ROOT="${1#*=}" ;;
    --no-web) NO_WEB=1 ;;
    --no-email) EMAIL_NOTIFY=0 ;;
    --no-gps) NO_GPS=1 ;;
    --no-dsm) POST_DSM=0 ;;
    --deg) need_value "$@"; POST_DEG="$2"; shift ;;
    --deg=*) POST_DEG="${1#*=}" ;;
    --replay) need_value "$@"; REPLAY_BAG="$2"; shift ;;
    --replay=*) REPLAY_BAG="${1#*=}" ;;
    -h|--help) usage; exit 0 ;;
    *)
      echo "start_record: unknown option: $1" >&2
      usage
      exit 2
      ;;
  esac
  shift
done

# --live is the normal input.  --replay exists so the complete recording path
# can be exercised on a machine without the sensor; it feeds the same topics
# from a bag and is never used for field recordings.
if [ -n "$REPLAY_BAG" ]; then
  case "$REPLAY_BAG" in
    "~") REPLAY_BAG="$HOME" ;;
    "~"/*) REPLAY_BAG="$HOME/${REPLAY_BAG#\~/}" ;;
  esac
  [ -f "$REPLAY_BAG" ] || {
    echo "start_record: --replay bag not found: $REPLAY_BAG" >&2
    exit 2
  }
  REPLAY_BAG="$(cd "$(dirname "$REPLAY_BAG")" && pwd)/$(basename "$REPLAY_BAG")"
  LIVE=0
elif [ "$LIVE" != "1" ]; then
  echo "start_record: --live is required (this tool records the physical sensor)." >&2
  echo "start_record: without a sensor, use --replay <bag> for a validation run," >&2
  echo "start_record: or ./scripts/start_all.sh <bag> for the dashboard replay." >&2
  exit 2
fi

# --deg accepts a number with an optional degree suffix (270, 270degree, 270°).
if [ -n "$POST_DEG" ]; then
  _deg="${POST_DEG//[[:space:]]/}"
  case "${_deg,,}" in
    *degrees) _deg="${_deg:0:${#_deg}-7}" ;;
    *degree)  _deg="${_deg:0:${#_deg}-6}" ;;
    *deg)     _deg="${_deg:0:${#_deg}-3}" ;;
    *°)       _deg="${_deg%°}" ;;
  esac
  if [[ ! "$_deg" =~ ^[+-]?([0-9]+([.][0-9]*)?|[.][0-9]+)$ ]]; then
    echo "start_record: invalid --deg value: $POST_DEG (expected e.g. 270 or 270degree)" >&2
    exit 2
  fi
  POST_DEG="$_deg"
  unset _deg
fi

# Numeric validation (bash integer/float check without bc).
case "$CHUNK_SECONDS" in
  ''|*[!0-9.]*|*.*.*) echo "start_record: --chunk-seconds must be a number" >&2; exit 2 ;;
esac
case "$QUEUE_SIZE" in
  ''|*[!0-9]*) echo "start_record: --queue-size must be an integer" >&2; exit 2 ;;
esac
for _q in "$QUEUE_IMU" "$QUEUE_ODOM" "$QUEUE_CLOUD"; do
  [ -n "$_q" ] || continue
  case "$_q" in
    *[!0-9]*) echo "start_record: --queue-imu/--queue-odom/--queue-cloud must be integers" >&2; exit 2 ;;
  esac
done
unset _q
case "$REORDER_SECONDS" in
  ''|*[!0-9.]*|*.*.*) echo "start_record: --reorder-seconds must be a number" >&2; exit 2 ;;
esac
case "$INPUT_FORMAT" in
  auto|pointcloud2|custommsg) ;;
  *)
    echo "start_record: --input-format must be auto, pointcloud2 or custommsg (got '$INPUT_FORMAT')" >&2
    exit 2
    ;;
esac
if awk -v v="$QUEUE_SIZE" 'BEGIN{exit !(v>=1)}'; then :; else
  echo "start_record: --queue-size must be >= 1" >&2; exit 2
fi
if awk -v v="$REORDER_SECONDS" 'BEGIN{exit !(v>=0)}'; then :; else
  echo "start_record: --reorder-seconds must be >= 0" >&2; exit 2
fi
# Per-stream queue capacities.  A shared queue let 200 Hz IMU messages occupy
# every slot a 10 Hz registered cloud needed; these are independent now.
case "$QUEUE_CLOUD" in
  "") QUEUE_CLOUD=$((QUEUE_SIZE / 2)); [ "$QUEUE_CLOUD" -lt 4 ] && QUEUE_CLOUD=4 ;;
esac
case "$QUEUE_IMU" in
  "") QUEUE_IMU=$((100 * QUEUE_SIZE)) ;;
esac
case "$QUEUE_ODOM" in
  "") QUEUE_ODOM=$((10 * QUEUE_SIZE)) ;;
esac
case "$MIN_FREE_GB" in
  ''|*[!0-9.]*|*.*.*) echo "start_record: --min-free-gb must be a number" >&2; exit 2 ;;
esac
case "${RECORD_REPLAY_SECONDS:-0}" in
  ''|*[!0-9]*) echo "start_record: RECORD_REPLAY_SECONDS must be an integer" >&2; exit 2 ;;
esac
for _p in "$WEB_PORT" "$INGEST_PORT"; do
  case "$_p" in
    ''|*[!0-9]*) echo "start_record: web/ingest port must be an integer" >&2; exit 2 ;;
  esac
done
unset _p
case "$NO_WEB" in
  0|1) ;;
  *) echo "start_record: RECORD_NO_WEB must be 0 or 1" >&2; exit 2 ;;
esac
case "$NO_GPS" in
  0|1) ;;
  *) echo "start_record: RECORD_NO_GPS must be 0 or 1" >&2; exit 2 ;;
esac
case "$POST_DSM" in
  0|1) ;;
  *) echo "start_record: RECORD_POST_DSM must be 0 or 1" >&2; exit 2 ;;
esac
if awk -v v="$CHUNK_SECONDS" 'BEGIN{exit !(v>0)}'; then :; else
  echo "start_record: --chunk-seconds must be > 0" >&2; exit 2
fi
# `sudo ./scripts/start_record.sh --live` gives root a $HOME of /root, which
# would put the session somewhere the invoking user cannot reach.  The default
# root is therefore resolved against $SUDO_USER's home; an explicit
# --session-root / RECORD_ROOT is always honoured.
if [ "$(id -u)" = "0" ] && [ -n "${SUDO_USER:-}" ] \
   && [ "$SESSION_ROOT" = "$HOME/sayooj/sensor_recording" ]; then
  _sudo_home="$(getent passwd "$SUDO_USER" 2>/dev/null | cut -d: -f6)"
  if [ -n "$_sudo_home" ]; then
    SESSION_ROOT="$_sudo_home/sayooj/sensor_recording"
  fi
fi
unset _sudo_home
if [ "$(id -u)" = "0" ]; then
  if [ -n "${SUDO_USER:-}" ]; then
    echo "[record] WARNING: running as root via sudo. ROS nodes and the recorder" >&2
    echo "[record]          will run as root; the session is chowned to $SUDO_USER" >&2
    echo "[record]          afterwards.  Running ./scripts/start_record.sh as your" >&2
    echo "[record]          normal user is preferred (sudo is only used for the" >&2
    echo "[record]          sensor network setup)." >&2
  else
    echo "[record] WARNING: running as root. The session will be owned by root;" >&2
    echo "[record]          run as your normal user unless you must not." >&2
  fi
fi
case "$SESSION_ROOT" in
  "~") SESSION_ROOT="$HOME" ;;
  "~"/*) SESSION_ROOT="$HOME/${SESSION_ROOT#\~/}" ;;
esac
SESSION_ROOT="${SESSION_ROOT%/}"
[ -n "$SESSION_ROOT" ] || { echo "start_record: empty --session-root" >&2; exit 2; }

# ROS Melodic is Python 2: strip Python 3 site-packages from PYTHONPATH before
# ROS is sourced, or roscore/roslaunch die with a SyntaxError and nothing is
# recorded.
# shellcheck source=scripts/ros_py2_env.sh
source "$HERE/scripts/ros_py2_env.sh"
ros_py2_sanitize

# Jetson Nano: OpenBLAS otherwise picks the wrong ARM core and Python nodes die
# with SIGILL.  Only on ARMv8, so x86 hosts are untouched.
case "$(uname -m 2>/dev/null)" in
  aarch64|arm64) export OPENBLAS_CORETYPE="${OPENBLAS_CORETYPE:-ARMV8}" ;;
esac

# Machine profile: FAST-LIO2 workspace, Livox interface/addresses, Python 3.
# --nano/--laptop/--profile win, then $LIDAR_PROFILE, then the platform.
# shellcheck source=scripts/machine_profile.sh
source "$HERE/scripts/machine_profile.sh"
if ! machine_profile_apply "$HERE" "$PROFILE_REQUESTED"; then
  exit 2
fi

# shellcheck source=scripts/lidar_env.sh
source "$HERE/scripts/lidar_env.sh"
lidar_env_load

# The backend is not negotiable: recording a drifting ICP map is not useful and
# silently using it is exactly the failure this script must prevent.
case "${SLAM_BACKEND:-fastlio2}" in
  fastlio2|fast-lio2|fast_lio|fastlio) ;;
  builtin|icp)
    echo "start_record: refusing SLAM_BACKEND=${SLAM_BACKEND}: recording requires" >&2
    echo "start_record: FAST-LIO2 (SLAM_BACKEND=fastlio2).  The built-in ICP" >&2
    echo "start_record: backend drifts and has no inertial compensation." >&2
    exit 2
    ;;
  external)
    echo "start_record: SLAM_BACKEND=external is not supported here; this tool" >&2
    echo "start_record: starts and verifies its own FAST-LIO2 (fastlio2)." >&2
    exit 2
    ;;
  *)
    echo "start_record: unknown SLAM_BACKEND='$SLAM_BACKEND' (need fastlio2)" >&2
    exit 2
    ;;
esac
export SLAM_BACKEND=fastlio2

if [ -f /opt/ros/melodic/setup.bash ]; then
  # ROS's setup.sh forwards "$@" to _setup_util.py; hide our (now empty)
  # argument list anyway, matching the other scripts in this repository.
  _LIDAR_ARGS=("$@")
  set --
  # shellcheck disable=SC1091
  source /opt/ros/melodic/setup.bash
  set -- "${_LIDAR_ARGS[@]}"
  unset _LIDAR_ARGS
fi

# shellcheck source=scripts/fastlio2_ws.sh
source "$HERE/scripts/fastlio2_ws.sh"
export ROS_PACKAGE_PATH="$HERE/slam_ws/src:$HERE/ros_pkg:${ROS_PACKAGE_PATH:-}"

for tool in roslaunch roscore rosnode rostopic python2; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo "start_record: '$tool' not found; source /opt/ros/melodic/setup.bash" >&2
    exit 2
  fi
done
if [ -n "$REPLAY_BAG" ] && ! command -v rosbag >/dev/null 2>&1; then
  echo "start_record: --replay needs 'rosbag' (ros-melodic-rosbag)" >&2
  exit 2
fi
[ -f "$RECORDER" ] || { echo "start_record: recorder missing: $RECORDER" >&2; exit 2; }
[ -f "$HERE/slam_ws/src/lidar_slam_bridge/launch/$LAUNCH_FILE" ] || {
  echo "start_record: launch file missing: $LAUNCH_FILE" >&2; exit 2; }
if [ "$BAG" = "1" ] && ! command -v rosbag >/dev/null 2>&1; then
  echo "start_record: --bag was requested but 'rosbag' is not installed." >&2
  echo "start_record: install ros-melodic-rosbag (apt) or rerun without --bag." >&2
  exit 2
fi

# ---------------------------------------------------------------------------
# FAST-LIO2 workspace / build validation (no silent fallback anywhere)
# ---------------------------------------------------------------------------
if ! fastlio2_resolve "$HERE"; then
  echo "start_record: FAST-LIO2 workspace could not be resolved:" >&2
  echo "start_record:   $FASTLIO_RESOLVE_ERROR" >&2
  while IFS= read -r _ws; do
    [ -n "$_ws" ] || continue
    if fastlio2_has_build "$_ws"; then
      echo "start_record:   $_ws (built)"
    else
      echo "start_record:   $_ws (no build)"
    fi
  done < <(fastlio2_workspace_candidates "$HERE")
  echo "start_record: pin the right one: export FASTLIO_WS=/path/to/ws" >&2
  exit 2
fi
unset _ws
FASTLIO_WS_RESOLVED="$FASTLIO_RESOLVED_WS"
FASTLIO_BIN="$FASTLIO_WS_RESOLVED/devel/lib/fast_lio/fastlio_mapping"
FASTLIO_MSG_PKG="$(fastlio2_msg_package "$FASTLIO_WS_RESOLVED")"
FASTLIO_BUILD="$(fastlio2_build_type "$FASTLIO_WS_RESOLVED")"
FASTLIO_CMAKE_STATE="$(fastlio2_source_cmake_state "$FASTLIO_WS_RESOLVED")"

# Input format, part 1 (static): a direct CustomMsg recording is only possible
# when this FAST-LIO2 build was compiled against the same CustomMsg package the
# driver publishes.  The laptop build uses livox_ros_driver; the Nano build uses
# livox_ros_driver2.  A mismatch cannot be converted, so refuse before any
# directory is created instead of producing an empty recording.
if [ "$INPUT_FORMAT" = "custommsg" ] && [ "$FASTLIO_MSG_PKG" != "livox_ros_driver2" ]; then
  echo "start_record: refusing --custommsg: this FAST-LIO2 build subscribes to" >&2
  echo "start_record: livox_ros_driver/CustomMsg (message package: $FASTLIO_MSG_PKG)," >&2
  echo "start_record: which the driver cannot publish directly.  Use" >&2
  echo "start_record: --pointcloud2 (the converter path) or rebuild FAST-LIO2" >&2
  echo "start_record: against livox_ros_driver2." >&2
  exit 2
fi
if [ -z "$REPLAY_BAG" ]; then
  case "$INPUT_FORMAT" in
    custommsg) LIVOX_XFER_FORMAT=1 ;;
    *)         LIVOX_XFER_FORMAT=0 ;;
  esac
  export LIVOX_XFER_FORMAT
fi

if [ "$FASTLIO_BUILD" != "release" ]; then
  if [ "${ALLOW_DEBUG_BUILD:-0}" != "1" ]; then
    echo "start_record: the FAST-LIO2 build in $FASTLIO_WS_RESOLVED is not Release." >&2
    echo "start_record:   effective flags: $FASTLIO_BUILD" >&2
    echo "start_record:   rebuild: cd $FASTLIO_WS_RESOLVED && catkin_make -DCMAKE_BUILD_TYPE=Release" >&2
    echo "start_record:   (ALLOW_DEBUG_BUILD=1 only for a diagnostic run)" >&2
    exit 2
  fi
  echo "[record] WARNING ALLOW_DEBUG_BUILD=1: non-Release FAST-LIO2 build" >&2
fi
if [ "$FASTLIO_CMAKE_STATE" = "hardcoded-debug" ]; then
  echo "[record] WARNING $FASTLIO_WS_RESOLVED/src/FAST_LIO/CMakeLists.txt still" >&2
  echo "[record]         hardcodes Debug; apply patches/fast_lio_release.patch." >&2
fi

# One FAST-LIO2 instance only: a second laserMapping gets the same ROS node
# name (roslaunch then kills the first) and both would publish /Odometry.
if pgrep -af 'fastlio_mapping' 2>/dev/null | grep -v 'start_record' >/dev/null 2>&1; then
  echo "start_record: a FAST-LIO2 laserMapping process is already running:" >&2
  pgrep -af 'fastlio_mapping' 2>/dev/null | sed 's/^/start_record:   /' >&2
  echo "start_record: stop it first (Ctrl+C in its terminal) - recording must" >&2
  echo "start_record: own the only SLAM instance." >&2
  exit 2
fi
if rosnode list 2>/dev/null | grep -qx '/lidar_odometry'; then
  echo "start_record: the built-in ICP backend (/lidar_odometry) is running;" >&2
  echo "start_record: stop it before recording (only FAST-LIO2 may publish" >&2
  echo "start_record: /Odometry and /cloud_registered)." >&2
  exit 2
fi

LIDAR_TOPIC="${LIDAR_TOPIC:-/livox/lidar}"
IMU_TOPIC="${IMU_TOPIC:-/livox/imu}"
LIDAR_QUEUE_SIZE="${LIDAR_QUEUE_SIZE:-3}"
LIDAR_BUFFER_SIZE="${LIDAR_BUFFER_SIZE:-3}"
IMU_QUEUE_SIZE="${IMU_QUEUE_SIZE:-200000}"
LIVOX_RUNTIME_DIR="${LIVOX_RUNTIME_DIR:-${TMPDIR:-/tmp}/lidar_live}"
SENSOR_CONFIG_TEMPLATE="$HERE/ros_pkg/lidar_web_bridge/config/livox_MID360s_live.json"
SENSOR_CONFIG_RUNTIME="$LIVOX_RUNTIME_DIR/MID360s_config.json"
RECORD_STOP_TIMEOUT="${RECORD_STOP_TIMEOUT:-30}"
RECORD_DRIVER_TIMEOUT="${RECORD_DRIVER_TIMEOUT:-90}"
SLAM_LIDAR_TIMEOUT="${SLAM_LIDAR_TIMEOUT:-120}"
DSM_WAIT_TIMEOUT="${RECORD_DSM_WAIT_TIMEOUT:-600}"
case "$DSM_WAIT_TIMEOUT" in
  ''|*[!0-9]*) echo "start_record: RECORD_DSM_WAIT_TIMEOUT must be an integer" >&2; exit 2 ;;
esac

# ---------------------------------------------------------------------------
# Live preflight: refuse to start when the input topic cannot be trusted.
# Runs before the session directory is created, so a refusal leaves nothing
# behind.  Nothing is ever killed here: the user is told what to stop.
# ---------------------------------------------------------------------------
ros_topic_publishers() {
  # `rostopic info` lists each publisher as " * /node (http://host:port/)".
  # Match on the first field instead of a [[:space:]] class: mawk 1.3.3 on
  # Ubuntu 18.04 silently fails to match that POSIX class, which would make
  # this check pass everything (a real bug found during validation).
  rostopic info "$1" 2>/dev/null | awk '
    /^Publishers:/ { on = 1; next }
    /^Subscribers:/ { on = 0; next }
    on && $1 == "*" { print $2 }'
}

live_preflight() {
  local rc=0 proc pub
  proc="$(pgrep -af 'rosbag[ ]play' 2>/dev/null | grep -v 'start_record' || true)"
  if [ -n "$proc" ]; then
    echo "start_record: refusing --live: a rosbag replay is already running:" >&2
    printf '%s\n' "$proc" | sed 's/^/start_record:   /' >&2
    echo "start_record: a replay publishes the same sensor topics and would fight" >&2
    echo "start_record: the live driver.  Stop it (Ctrl+C there) and rerun." >&2
    echo "start_record: nothing was killed." >&2
    rc=1
  fi
  if rosnode list >/dev/null 2>&1; then
    case "$(rosparam get /use_sim_time 2>/dev/null || echo false)" in
      true|True|TRUE|1)
        echo "start_record: refusing --live: /use_sim_time is true, so ROS time" >&2
        echo "start_record: is a simulated/bag clock, not the sensor clock." >&2
        echo "start_record: rosparam set /use_sim_time false  and rerun." >&2
        rc=1
        ;;
    esac
    for pub in $(ros_topic_publishers "$LIDAR_TOPIC"); do
      case "$pub" in
        *livox*) ;;  # the Livox driver (livox_lidar_publisher2)
        *)
          echo "start_record: refusing --live: $LIDAR_TOPIC is published by" >&2
          echo "start_record: unexpected node '$pub'; expected only the Livox" >&2
          echo "start_record: driver (a node name containing 'livox')." >&2
          echo "start_record: stop that publisher and rerun; nothing was killed." >&2
          rc=1
          ;;
      esac
    done
  else
    echo "[record] live preflight: no ROS master yet (nothing is publishing)"
  fi
  return "$rc"
}

if [ -z "$REPLAY_BAG" ]; then
  live_preflight || exit 2
fi

# ---------------------------------------------------------------------------
# Web UI preflight (live view only): Python 3 deps and free ports.  Runs
# before the session directory is created, so a refusal leaves nothing behind.
# ---------------------------------------------------------------------------
WEB_PY3=""
port_in_use() {
  (exec 3<>"/dev/tcp/127.0.0.1/$1") >/dev/null 2>&1
}
if [ "$NO_WEB" != "1" ]; then
  WEB_PY3="$(lidar_python3 2>/dev/null || true)"
  if [ -z "$WEB_PY3" ]; then
    echo "start_record: no Python 3 interpreter found for the web UI;" >&2
    echo "start_record: set LIDAR_PYTHON3=<python3 with Flask> or use --no-web." >&2
    exit 2
  fi
  if ! "$WEB_PY3" -c 'import flask, flask_sock' >/dev/null 2>&1; then
    echo "start_record: $WEB_PY3 cannot import flask / flask_sock (needed for the web UI)." >&2
    echo "start_record: activate the venv, set LIDAR_PYTHON3, or use --no-web." >&2
    exit 2
  fi
  if port_in_use "$WEB_PORT"; then
    echo "start_record: port $WEB_PORT (web UI) is already in use; stop that process," >&2
    echo "start_record: use LIDAR_WEB_PORT=<other port>, or use --no-web." >&2
    exit 2
  fi
  if port_in_use "$INGEST_PORT"; then
    echo "start_record: port $INGEST_PORT (live bridge ingest) is already in use;" >&2
    echo "start_record: stop that process, use LIDAR_INGEST_PORT=<other port>, or --no-web." >&2
    exit 2
  fi
fi

# ---------------------------------------------------------------------------
# Session directory: never reuse, never overwrite.  Local host time is the
# name.  A collision within the same second gets a numeric suffix.
# ---------------------------------------------------------------------------
SESSION_DATE="$(date +%Y-%m-%d)"
SESSION_TIME="$(date +%H-%M-%S)"
SESSION="$SESSION_ROOT/$SESSION_DATE/$SESSION_TIME"
_n=1
while [ -e "$SESSION" ]; do
  SESSION="$SESSION_ROOT/$SESSION_DATE/${SESSION_TIME}-${_n}"
  _n=$((_n + 1))
done
unset _n

CREATED_ROOT=0
[ -d "$SESSION_ROOT" ] || CREATED_ROOT=1
# Remember the topmost directory `mkdir -p` will create, so it can be handed to
# the invoking user (not root) after a `sudo` run.
MKDIR_TOP=""
_d="$SESSION_ROOT"
while [ -n "$_d" ] && [ "$_d" != "/" ] && [ ! -d "$_d" ]; do
  MKDIR_TOP="$_d"
  _d="$(dirname "$_d")"
done
unset _d
mkdir -p "$SESSION_ROOT/$SESSION_DATE" "$SESSION"
[ "$CREATED_ROOT" = "1" ] && chmod 777 "$SESSION_ROOT" 2>/dev/null || true
chmod 777 "$SESSION_ROOT/$SESSION_DATE" "$SESSION" 2>/dev/null || true
if [ "$(id -u)" = "0" ] && [ -n "${SUDO_USER:-}" ]; then
  # Hand the new session to the invoking user immediately, so a failure later
  # in startup still leaves a directory the user can remove without sudo.
  chown "$SUDO_USER" "$SESSION_ROOT/$SESSION_DATE" "$SESSION" 2>/dev/null || true
  if [ -n "$MKDIR_TOP" ]; then
    chown -R "$SUDO_USER" "$MKDIR_TOP" 2>/dev/null || true
  fi
fi

RECORD_LOG="$SESSION/recording.log"
touch "$RECORD_LOG"
chmod 666 "$RECORD_LOG" 2>/dev/null || true

log() {
  local line="[record] $*"
  printf '%s\n' "$line"
  printf '%s\n' "$line" >> "$RECORD_LOG" 2>/dev/null || true
}

die() {
  log "ERROR: $*"
  exit 1
}

# ---------------------------------------------------------------------------
# Metadata for session.json (the recorder writes the file; these are the actual
# values captured from this machine at start time).
# ---------------------------------------------------------------------------
power_mode() {
  if command -v nvpmodel >/dev/null 2>&1; then
    nvpmodel -q 2>/dev/null | sed '/^$/d' | tr '\n' ';' | sed 's/;$//'
  else
    printf 'not available (no nvpmodel on this host)'
  fi
}

cpu_info() {
  printf 'nproc=%s online=%s governor=%s' \
    "$(nproc 2>/dev/null || echo unknown)" \
    "$(cat /sys/devices/system/cpu/online 2>/dev/null || echo unknown)" \
    "$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null || echo unknown)"
}

yaml_block() {
  # Print the values inside the first "[...]" that follows the "$1:" key.
  # A plain sed range ("/key:/,/]/") cannot be used: GNU sed never tests the
  # end address on the start line, so a single-line block such as
  # `extrinsic_T: [...]` swallows the next block and reports the wrong values.
  awk -v key="$1" '
    index($0, key ":") { on = 1 }
    !on { next }
    {
      s = $0
      if (!collecting) {
        p = index(s, "[")
        if (p == 0) next
        collecting = 1
        s = substr(s, p + 1)
      }
      q = index(s, "]")
      if (q > 0) { out = out (out == "" ? "" : " ") substr(s, 1, q - 1); print out; exit }
      out = out (out == "" ? "" : " ") s
    }' "$FASTLIO_CONFIG" 2>/dev/null \
    | tr -s ' \n' ' ' | sed 's/ *, */, /g; s/^ *//; s/ *$//'
}

GIT_COMMIT="$(git -C "$HERE" rev-parse HEAD 2>/dev/null || true)"
GIT_BRANCH="$(git -C "$HERE" rev-parse --abbrev-ref HEAD 2>/dev/null || true)"
if [ -n "$(git -C "$HERE" status --porcelain 2>/dev/null || true)" ]; then
  GIT_DIRTY="yes"
else
  GIT_DIRTY="no"
fi

export RECORD_ROOT="$SESSION_ROOT"
export RECORD_PLATFORM="${LIDAR_PROFILE:-unknown}"
export RECORD_PROFILE_FILE="${MACHINE_PROFILE_FILE:-unknown}"
export RECORD_PLATFORM_SOURCE="${LIDAR_PROFILE_SOURCE:-auto}"
export RECORD_HOSTNAME="$(hostname 2>/dev/null || echo unknown)"
export RECORD_USER="${SUDO_USER:-$(id -un 2>/dev/null || echo unknown)}"
export RECORD_INVOCATION="$0 ${ORIG_ARGS[*]}"
export RECORD_BACKEND="fastlio2"
export RECORD_FASTLIO_WS="$FASTLIO_WS_RESOLVED"
export RECORD_FASTLIO_BIN="$FASTLIO_BIN"
export RECORD_FASTLIO_BUILD="$FASTLIO_BUILD"
export RECORD_MSG_PKG="$FASTLIO_MSG_PKG"
export RECORD_FASTLIO_CONFIG="$FASTLIO_CONFIG"
export RECORD_LAUNCH_FILE="$HERE/slam_ws/src/lidar_slam_bridge/launch/$LAUNCH_FILE"
export RECORD_LAUNCH_ARGS="input_topic=$LIDAR_TOPIC imu_topic=$IMU_TOPIC custom_msg_pkg=$FASTLIO_MSG_PKG lidar_queue_size=$LIDAR_QUEUE_SIZE imu_queue_size=$IMU_QUEUE_SIZE lidar_buffer_size=$LIDAR_BUFFER_SIZE"
export RECORD_INPUT_FORMAT="pending"
if [ -n "$REPLAY_BAG" ]; then
  # No sensor and no driver in validation-replay mode: do not claim a driver
  # config that was never used.
  export RECORD_SENSOR_CONFIG_TEMPLATE=""
  export RECORD_SENSOR_CONFIG_RUNTIME=""
  export RECORD_REPLAY_BAG="$REPLAY_BAG"
  export RECORD_REPLAY_SECONDS="${RECORD_REPLAY_SECONDS:-0}"
else
  export RECORD_SENSOR_CONFIG_TEMPLATE="$SENSOR_CONFIG_TEMPLATE"
  export RECORD_SENSOR_CONFIG_RUNTIME="$SENSOR_CONFIG_RUNTIME"
  export RECORD_REPLAY_BAG=""
  export RECORD_REPLAY_SECONDS="0"
fi
export RECORD_EXTRINSICS_T="$(yaml_block extrinsic_T)"
export RECORD_EXTRINSICS_R="$(yaml_block extrinsic_R)"
export RECORD_POWER_MODE="$(power_mode)"
export RECORD_CPU_INFO="$(cpu_info)"
export RECORD_ROS_DISTRO="${ROS_DISTRO:-unknown}"
export RECORD_REPO_ROOT="$HERE"
export RECORD_GIT_COMMIT="${GIT_COMMIT:-unknown}"
export RECORD_GIT_BRANCH="${GIT_BRANCH:-unknown}"
export RECORD_GIT_DIRTY="$GIT_DIRTY"
export RECORD_BAG="$BAG"
export RECORD_BAG_PATH=""
if [ "$BAG" = "1" ]; then
  export RECORD_BAG_PATH="$SESSION/raw_livox_$(date +%H%M%S).bag"
fi
log "session: $SESSION"
log "profile: ${LIDAR_PROFILE:-unknown} (${MACHINE_PROFILE_FILE:-no profile file})"
log "backend: FAST-LIO2 from $FASTLIO_WS_RESOLVED ($FASTLIO_BUILD, $FASTLIO_MSG_PKG)"
log "power: $(power_mode)"
log "chunk: ${CHUNK_SECONDS}s, reorder ${REORDER_SECONDS}s, min free ${MIN_FREE_GB} GB"
log "queues: cloud ${QUEUE_CLOUD}, imu ${QUEUE_IMU}, odom ${QUEUE_ODOM} messages (base $QUEUE_SIZE)"
case "$(power_mode)" in
  *"5 W"*|*"5W"*)
    log "WARNING Nano is in 5 W mode: FAST-LIO2 was measured at 7.7-8.5 Hz there"
    log "WARNING and about 20% of scans are skipped.  Recording still works but"
    log "WARNING the registered scan rate will be below the 10 Hz sensor rate."
    ;;
esac

PIDS=()
ROSCORE_PID=""
LIVE_PID=""
GPS_PID=""
ROSLAUNCH_PID=""
REC_PID=""
BAG_PID=""
WEB_PID=""
WEB_WATCH_PID=""
WEB_LOCAL_URL=""
WEB_LAN_URL=""
BRIDGE_PID=""
WORKER_PID=""
WORKER_PY=""
WORKER_STATE_DIR=""
WORKER_LOG=""
WORKER_STATUS=""
POST_PY=""
WEB_API="http://127.0.0.1:${WEB_PORT}"
SHUTTING_DOWN=0
RECORD_FAILED=0

kill_tree() {
  local pid="$1" sig="$2" child
  for child in $(pgrep -P "$pid" 2>/dev/null); do
    kill_tree "$child" "$sig"
  done
  kill -"$sig" "$pid" 2>/dev/null || true
}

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

topic_type_is() {
  local topic="$1" expected="$2" actual
  actual="$(rostopic type "$topic" 2>/dev/null || true)"
  if [ "$actual" != "$expected" ]; then
    log "ERROR: $topic is '${actual:-<not published>}', expected $expected"
    return 1
  fi
  return 0
}

finalize_permissions() {
  [ -d "$SESSION" ] || return 0
  find "$SESSION" -type d -exec chmod 777 {} + 2>/dev/null || true
  find "$SESSION" -type f -exec chmod 666 {} + 2>/dev/null || true
  if [ "$(id -u)" = "0" ] && [ -n "${SUDO_USER:-}" ]; then
    chown -R "$SUDO_USER" "$SESSION" 2>/dev/null || true
    chown "$SUDO_USER" "$SESSION_ROOT/$SESSION_DATE" 2>/dev/null || true
    if [ -n "$MKDIR_TOP" ] && [ -d "$MKDIR_TOP" ]; then
      chown -R "$SUDO_USER" "$MKDIR_TOP" 2>/dev/null || true
    fi
  fi
}

csv_sum() {
  # Sum a column selected by header name (not by position), so adding a column
  # to index.csv can never silently change these totals.
  awk -F, -v name="$2" '
    NR == 1 { for (i = 1; i <= NF; i++) if ($i == name) col = i; next }
    !col || $col == "" || $col == "n/a" { next }
    { sum += $col }
    END { printf "%d", sum + 0 }' "$1"
}

write_report() {
  # final_report.txt: automatic quality checks over the files this run wrote.
  # Written on every exit path (clean stop or failure) while the session
  # directory exists.  Never modifies a recording file.
  local py verdict
  [ -d "$SESSION" ] || return 0
  py=""
  if type lidar_python3 >/dev/null 2>&1; then
    py="$(lidar_python3 2>/dev/null || true)"
  fi
  if [ -z "$py" ] && command -v python3 >/dev/null 2>&1; then
    py="$(command -v python3)"
  fi
  if [ -z "$py" ] || [ ! -f "$HERE/scripts/record_report.py" ]; then
    log "WARNING: final_report.txt not written (python3 or record_report.py missing)"
    return 0
  fi
  if "$py" "$HERE/scripts/record_report.py" "$SESSION" --write \
       >/dev/null 2>>"$RECORD_LOG"; then
    verdict="$(sed -n 's/^result     : *//p' "$SESSION/final_report.txt" 2>/dev/null | head -n 1)"
    log "report  : $SESSION/final_report.txt"
    log "verdict : ${verdict:-unknown}"
  else
    log "WARNING: final_report.txt could not be written (see log above)"
  fi
}

# Pick a Python 3 that can import numpy and tifffile (the same packages the
# dashboard DSM export and post_record_dsm.py need).  Never activates a venv or
# installs anything.  Sets POST_PY on success; returns 1 when none works.
post_python3() {
  [ -n "${POST_PY:-}" ] && return 0
  local cand py=""
  for cand in "${LIDAR_POST_PYTHON3:-}" \
              "$(type lidar_python3 >/dev/null 2>&1 && lidar_python3 2>/dev/null || true)" \
              /usr/bin/python3 \
              "$(command -v python3 2>/dev/null || true)"; do
    [ -n "$cand" ] || continue
    if command -v "$cand" >/dev/null 2>&1 && \
       "$cand" -c 'import numpy, tifffile' >/dev/null 2>&1; then
      py="$cand"
      break
    fi
  done
  [ -n "$py" ] || return 1
  POST_PY="$py"
  return 0
}

pid_alive() {
  # kill -0 is also true for an unreaped zombie; treat /proc state Z/X as dead.
  local pid="$1" state
  [ -n "$pid" ] || return 1
  kill -0 "$pid" 2>/dev/null || return 1
  if [ -r "/proc/$pid/stat" ]; then
    state="$(awk '{ sub(/^.*\) /, ""); print substr($0, 1, 1) }' \
               "/proc/$pid/stat" 2>/dev/null || true)"
    case "$state" in
      Z|X|x) return 1 ;;
    esac
  fi
  return 0
}

start_incremental_dsm() {
  # Low-priority incremental DSM worker for live sessions (GPS present).  Runs
  # independently of the recorder; failure is never fatal to the recording.
  # Not added to PIDS: shutdown_all deliberately handles it separately.
  [ "$POST_DSM" = "1" ] || return 0
  [ -z "$REPLAY_BAG" ] || return 0
  [ "$NO_GPS" != "1" ] || return 0
  if [ ! -f "$INCREMENTAL_SCRIPT" ]; then
    log "WARNING: dsm-incremental: $INCREMENTAL_SCRIPT missing; batch DSM will run after recording"
    return 0
  fi
  if [ -z "$GPS_PID" ] || [ ! -f "$SESSION/gps.csv" ]; then
    log "dsm-incremental: not started (GPS logger unavailable); batch DSM will run after recording"
    return 0
  fi
  if ! post_python3; then
    log "WARNING: dsm-incremental: no Python 3 with numpy+tifffile found (set LIDAR_POST_PYTHON3); batch DSM will be tried after recording"
    return 0
  fi
  WORKER_PY="$POST_PY"
  WORKER_STATE_DIR="$SESSION/.dsm_incremental"
  WORKER_LOG="$SESSION/dsm_incremental.log"
  WORKER_STATUS="$WORKER_STATE_DIR/worker_status.json"
  mkdir -p "$WORKER_STATE_DIR"
  chmod 777 "$WORKER_STATE_DIR" 2>/dev/null || true

  local cmd=()
  if [ -n "${RECORD_DSM_TASKSET:-}" ] && command -v taskset >/dev/null 2>&1; then
    cmd+=(taskset -c "$RECORD_DSM_TASKSET")
  fi
  if command -v ionice >/dev/null 2>&1; then
    cmd+=(ionice -c3)
  fi
  cmd+=(nice -n 19)
  local wargs=("$SESSION" --state-dir "$WORKER_STATE_DIR")
  if [ -n "$POST_DEG" ]; then
    wargs+=(--deg "$POST_DEG")
  fi
  cmd+=("$WORKER_PY" "$INCREMENTAL_SCRIPT" "${wargs[@]}")
  log "dsm-incremental: worker starting (nice 19, idle I/O, state: $WORKER_STATE_DIR, log: $WORKER_LOG)"
  log "dsm-incremental: live preview -> DSM tab (/api/dsm/live), rebuilt per chunk"
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
    NUMEXPR_NUM_THREADS=1 "${cmd[@]}" >>"$WORKER_LOG" 2>&1 &
  WORKER_PID=$!
  sleep 0.2
  if ! pid_alive "$WORKER_PID"; then
    log "WARNING: dsm-incremental: worker exited immediately (see $WORKER_LOG); batch DSM will run after recording"
    wait "$WORKER_PID" 2>/dev/null || true
    WORKER_PID=""
  fi
}

stop_incremental_worker() {
  [ -n "$WORKER_PID" ] || return 0
  if pid_alive "$WORKER_PID"; then
    kill -TERM "$WORKER_PID" 2>/dev/null || true
    local i
    for i in $(seq 1 10); do
      pid_alive "$WORKER_PID" || break
      sleep 0.5
    done
    if pid_alive "$WORKER_PID"; then
      kill -KILL "$WORKER_PID" 2>/dev/null || true
    fi
  fi
  wait "$WORKER_PID" 2>/dev/null || true
  WORKER_PID=""
}

write_incremental_finalize_flag() {
  local tmp="$WORKER_STATE_DIR/.FINALIZE.tmp.$$"
  : > "$tmp"
  mv -f "$tmp" "$WORKER_STATE_DIR/FINALIZE"
}

incremental_status_line() {
  "$POST_PY" - "$WORKER_STATUS" <<'PY' 2>/dev/null || true
import json, sys
try:
    d = json.load(open(sys.argv[1]))
except Exception as exc:
    print("status unavailable (%s)" % exc)
    raise SystemExit(0)
t = d.get("timing") or {}
def num(v, default=0.0):
    try:
        return float(v)
    except Exception:
        return default
print("chunks=%s state_triples=%s state=%.2fMB "
      "total_dsm_time=%.2fs (chunks %.2fs + finalize %.2fs) "
      "worker_wall=%.2fs cpu_user=%.2fs cpu_sys=%.2fs max_rss=%.1fMB" % (
          d.get("chunks_processed", "?"),
          d.get("state_triples", "?"),
          num(d.get("state_bytes")) / 1048576.0,
          num(t.get("total_dsm_s")),
          num(t.get("chunk_processing_s")),
          num(t.get("finalize_s")),
          num(t.get("wall_s")),
          num(d.get("cpu_user_s")),
          num(d.get("cpu_sys_s")),
          num(d.get("max_rss_kb")) / 1024.0))
PY
}

run_incremental_dsm() {
  # Complete the incremental DSM after the recorder/GPS files are closed.
  # Returns 0 only on verified success (state success=true and dsm_geo.tif
  # present); otherwise preserves the state folder and returns 1 so the caller
  # runs the existing batch post_record_dsm.py as fallback.
  [ -n "$SESSION" ] && [ -d "$SESSION" ] || return 1
  [ -n "$WORKER_STATE_DIR" ] || WORKER_STATE_DIR="$SESSION/.dsm_incremental"
  [ -n "$WORKER_LOG" ] || WORKER_LOG="$SESSION/dsm_incremental.log"
  [ -n "$WORKER_STATUS" ] || WORKER_STATUS="$WORKER_STATE_DIR/worker_status.json"

  local chunks gps_rows
  chunks=$(find "$SESSION" -maxdepth 1 -name 'chunk_*.pcd' 2>/dev/null | wc -l | tr -d ' ')
  if [ "${chunks:-0}" -lt 1 ]; then
    stop_incremental_worker
    return 1
  fi
  gps_rows=0
  if [ -f "$SESSION/gps.csv" ]; then
    gps_rows=$(awk 'END{print (NR > 1 ? NR - 1 : 0)}' "$SESSION/gps.csv" 2>/dev/null || echo 0)
  fi
  if [ "${gps_rows:-0}" -lt 1 ]; then
    log "dsm-incremental: skipped (no GPS fixes); stopping worker"
    stop_incremental_worker
    return 1
  fi
  if ! post_python3; then
    log "WARNING: dsm-incremental: no Python 3 with numpy+tifffile; stopping worker"
    stop_incremental_worker
    return 1
  fi

  local worker_rc=0
  if [ -n "$WORKER_PID" ] && pid_alive "$WORKER_PID"; then
    log "dsm-incremental: finalizing (draining remaining chunks, then corridor/voxel/rank merge + georef + raster + previews)"
    write_incremental_finalize_flag
    local waited=0
    while pid_alive "$WORKER_PID"; do
      if [ "$waited" -ge "$DSM_WAIT_TIMEOUT" ]; then
        log "WARNING: dsm-incremental: worker did not finish within ${DSM_WAIT_TIMEOUT}s; stopping it"
        kill -TERM "$WORKER_PID" 2>/dev/null || true
        local k
        for k in $(seq 1 10); do
          pid_alive "$WORKER_PID" || break
          sleep 0.5
        done
        pid_alive "$WORKER_PID" && kill -KILL "$WORKER_PID" 2>/dev/null || true
        wait "$WORKER_PID" 2>/dev/null || true
        WORKER_PID=""
        return 1
      fi
      sleep 1
      waited=$((waited + 1))
    done
    wait "$WORKER_PID" || worker_rc=$?
    WORKER_PID=""
  elif [ -f "$WORKER_STATE_DIR/state.npz" ]; then
    log "dsm-incremental: worker is not running; resuming finalization from saved state (crash recovery)"
    local cmd=()
    if [ -n "${RECORD_DSM_TASKSET:-}" ] && command -v taskset >/dev/null 2>&1; then
      cmd+=(taskset -c "$RECORD_DSM_TASKSET")
    fi
    if command -v ionice >/dev/null 2>&1; then
      cmd+=(ionice -c3)
    fi
    cmd+=(nice -n 19)
    local wargs=("$SESSION" --state-dir "$WORKER_STATE_DIR" --finalize)
    if [ -n "$POST_DEG" ]; then
      wargs+=(--deg "$POST_DEG")
    fi
    cmd+=("$POST_PY" "$INCREMENTAL_SCRIPT" "${wargs[@]}")
    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
      NUMEXPR_NUM_THREADS=1 "${cmd[@]}" >>"$WORKER_LOG" 2>&1 || worker_rc=$?
  else
    log "WARNING: dsm-incremental: no state found in $WORKER_STATE_DIR"
    return 1
  fi

  local status_ok=""
  if [ -f "$WORKER_STATUS" ]; then
    status_ok="$(grep -c '"success": true' "$WORKER_STATUS" 2>/dev/null || true)"
  fi
  if [ "$worker_rc" -eq 0 ] && [ "$status_ok" = "1" ] && [ -f "$SESSION/dsm_geo.tif" ]; then
    local _line _bytes
    _line="$(incremental_status_line)"
    log "dsm-incremental: SUCCESS - ${_line:-chunks=$chunks}"
    log "dsm-incremental: state kept in $WORKER_STATE_DIR (state.npz + worker_status.json; log: dsm_incremental.log)"
    _bytes=$(stat -c %s "$SESSION/dsm_geo.tif" 2>/dev/null || echo 0)
    log "dsm: wrote $SESSION/dsm_geo.tif (${_bytes} bytes), $SESSION/dsm_geo.json, $SESSION/dsm_geo_top.png, $SESSION/dsm_geo_iso.png"
    if [ -f "$SESSION/dsm_geo.log" ]; then
      grep '^\[post_dsm\] WARNING:' "$SESSION/dsm_geo.log" 2>/dev/null \
        | sed 's/^\[post_dsm\] /dsm: /' \
        | while IFS= read -r _w; do log "$_w"; done || true
    fi
    unset _line _bytes
    return 0
  fi
  log "WARNING: dsm-incremental: finalization failed (worker rc $worker_rc; see $WORKER_LOG)"
  return 1
}

run_post_dsm() {
  # Post-record georeferenced DSM, written into the same session folder next
  # to the dataset (dsm_geo.tif + dsm_geo.json + dsm_geo.log).  Strictly
  # non-fatal: a failure here never changes the recording result or exit code.
  if [ "$POST_DSM" != "1" ]; then
    log "dsm: skipped (--no-dsm / RECORD_POST_DSM=0)"
    return 0
  fi
  if [ -n "$REPLAY_BAG" ]; then
    log "dsm: skipped (validation replay has no GPS)"
    return 0
  fi
  if [ "$NO_GPS" = "1" ]; then
    log "dsm: skipped (--no-gps: no GPS to georeference the DSM)"
    return 0
  fi
  if [ -z "$SESSION" ] || [ ! -d "$SESSION" ]; then
    return 0
  fi
  if [ ! -f "$SESSION/gps.csv" ]; then
    log "dsm: skipped (no gps.csv in session, so no georeference)"
    return 0
  fi
  local gps_rows
  gps_rows=$(awk 'END{print (NR > 1 ? NR - 1 : 0)}' "$SESSION/gps.csv" 2>/dev/null || echo 0)
  if [ "${gps_rows:-0}" -lt 1 ]; then
    log "dsm: skipped (gps.csv has no fixes)"
    return 0
  fi
  local chunks
  chunks=$(find "$SESSION" -maxdepth 1 -name 'chunk_*.pcd' 2>/dev/null | wc -l | tr -d ' ')
  if [ "${chunks:-0}" -lt 1 ]; then
    log "dsm: skipped (no complete chunk_*.pcd files)"
    return 0
  fi
  if [ ! -f "$POST_DSM_SCRIPT" ]; then
    log "WARNING: dsm: $POST_DSM_SCRIPT missing; skipping post-record DSM"
    return 0
  fi

  # Pick a Python 3 that can import numpy and tifffile (the same packages the
  # dashboard DSM export needs).  Never activates a venv or installs anything.
  if ! post_python3; then
    log "WARNING: dsm: no Python 3 with numpy+tifffile found (set LIDAR_POST_PYTHON3); skipping post-record DSM"
    return 0
  fi
  local py="$POST_PY"

  log "dsm: generating georeferenced DSM + PNG previews (python3: $py, log: $SESSION/dsm_geo.log)"
  # post_record_dsm.py writes <session>/dsm_geo.log itself; its stdout/stderr
  # are appended to recording.log as well so early interpreter errors are kept.
  local rc=0
  local deg_args=()
  if [ -n "$POST_DEG" ]; then
    deg_args=(--deg "$POST_DEG")
    log "dsm: manual heading --deg $POST_DEG (LiDAR forward clockwise from north)"
  fi
  "$py" "$POST_DSM_SCRIPT" "$SESSION" "${deg_args[@]}" >>"$SESSION/recording.log" 2>&1 || rc=$?
  if [ "$rc" -eq 0 ] && [ -f "$SESSION/dsm_geo.tif" ]; then
    local bytes
    bytes=$(stat -c %s "$SESSION/dsm_geo.tif" 2>/dev/null || echo 0)
    log "dsm: wrote $SESSION/dsm_geo.tif (${bytes} bytes), $SESSION/dsm_geo.json, $SESSION/dsm_geo_top.png, $SESSION/dsm_geo_iso.png"
    # Surface post_record_dsm warnings in the recording log too.
    if [ -f "$SESSION/dsm_geo.log" ]; then
      grep '^\[post_dsm\] WARNING:' "$SESSION/dsm_geo.log" 2>/dev/null \
        | sed 's/^\[post_dsm\] /dsm: /' \
        | while IFS= read -r _w; do log "$_w"; done || true
    fi
  else
    log "WARNING: dsm: post-record DSM failed (exit $rc); recording data is unaffected (see $SESSION/dsm_geo.log)"
  fi
  return 0
}

summary() {
  local chunks points scans input imu odom late_imu late_odom pct status_file
  chunks=$(find "$SESSION" -maxdepth 1 -name 'chunk_*.pcd' 2>/dev/null | wc -l | tr -d ' ')
  points=0
  scans=0
  input=0
  imu=0
  odom=0
  late_imu=0
  late_odom=0
  pct="n/a"
  if [ -f "$SESSION/index.csv" ]; then
    points=$(csv_sum "$SESSION/index.csv" points)
    scans=$(csv_sum "$SESSION/index.csv" registered_scans)
    input=$(csv_sum "$SESSION/index.csv" input_scans)
    imu=$(csv_sum "$SESSION/index.csv" imu_samples)
    odom=$(csv_sum "$SESSION/index.csv" odom_samples)
    late_imu=$(csv_sum "$SESSION/index.csv" late_imu)
    late_odom=$(csv_sum "$SESSION/index.csv" late_odom)
    if [ "$input" -gt 0 ]; then
      pct=$(awk -v r="$scans" -v i="$input" 'BEGIN{printf "%.1f%%", 100*r/i}')
    fi
  fi
  status_file="$SESSION/session.json"
  log "---------------- recording summary ----------------"
  log "session : $SESSION"
  log "chunks  : $chunks  (points $points)"
  log "scans   : $scans registered / $input input (${pct})"
  log "rows    : imu $imu, odom $odom, late imu $late_imu, late odom $late_odom"
  if [ -f "$SESSION/gps.csv" ]; then
    _gps_rows=$(awk 'END{print (NR > 0 ? NR - 1 : 0)}' "$SESSION/gps.csv" 2>/dev/null || echo 0)
    _gps_raw=$(wc -l < "$SESSION/gps_raw.nmea" 2>/dev/null | tr -d ' ')
    log "gps     : ${_gps_rows:-0} fixes, ${_gps_raw:-0} raw NMEA sentences (gps.csv, gps_raw.nmea)"
    unset _gps_rows _gps_raw
  elif [ "$NO_GPS" != "1" ] && [ -z "$REPLAY_BAG" ]; then
    log "gps     : no gps.csv written (see $SESSION/gps.log)"
  fi
  if [ -f "$SESSION/dsm_geo.tif" ]; then
    _dsm_bytes=$(stat -c %s "$SESSION/dsm_geo.tif" 2>/dev/null || echo 0)
    log "dsm     : $SESSION/dsm_geo.tif (${_dsm_bytes} bytes) + dsm_geo.json + dsm_geo_top.png + dsm_geo_iso.png"
    unset _dsm_bytes
  elif [ -f "$SESSION/dsm_geo.log" ]; then
    log "dsm     : not generated (see $SESSION/dsm_geo.log)"
  fi
  if [ -f "$SESSION/index.csv" ]; then
    log "index   : $SESSION/index.csv"
    awk -F, '
      NR == 1 { for (i = 1; i <= NF; i++) c[$i] = i; next }
      NR > 1 {
        printf "[record]   chunk %s: points=%s reg=%s in=%s (%s%%) imu=%s odom=%s %s\n",
               $c["chunk"], $c["points"], $c["registered_scans"],
               $c["input_scans"], $c["registered_pct"],
               $c["imu_samples"], $c["odom_samples"], $c["status"]
      }' "$SESSION/index.csv" | tail -n 5
  fi
  if [ -f "$status_file" ] && command -v python3 >/dev/null 2>&1; then
    _q="$(python3 - "$status_file" <<'PY' 2>/dev/null || true
import json, sys
try:
    d = json.load(open(sys.argv[1]))
except Exception:
    sys.exit(0)
r = d.get("recorder", {})
q = r.get("queue", {})
drops = q.get("dropped", {})
print("queue maxima: cloud %s, imu %s, odom %s; drops cloud %s, imu %s, odom %s; %s errors" % (
    q.get("high_water", {}).get("cloud", "?"),
    q.get("high_water", {}).get("imu", "?"),
    q.get("high_water", {}).get("odom", "?"),
    drops.get("cloud", 0), drops.get("imu", 0), drops.get("odom", 0),
    len(d.get("errors", []))))
PY
)"
    [ -n "$_q" ] && log "$_q"
    unset _q
    log "status  : $(sed -n 's/.*"status": "\([^"]*\)".*/\1/p' "$status_file" | head -n 1)"
  fi
  if [ "$RECORD_FAILED" = "1" ]; then
    log "RESULT  : FAILED - see recording.log / session.json"
  else
    log "RESULT  : OK (completed chunks are complete and self-contained)"
  fi
  write_report
  log "---------------------------------------------------"
  log "files are mode 777 (dirs) / 666 (files); owner $(stat -c '%U' "$SESSION" 2>/dev/null || echo unknown)"
}

# ---------------------------------------------------------------------------
# Web UI (live view only): Flask + Cloudflare tunnel, then the ROS live bridge
# ---------------------------------------------------------------------------
web_tunnel_info() {
  "$WEB_PY3" - "$WEB_API/api/status" <<'PY' 2>/dev/null
import json, sys
try:
    from urllib.request import urlopen
    data = json.load(urlopen(sys.argv[1], timeout=1.5))
except Exception:
    sys.exit(0)
t = data.get("tunnel") or {}
url = t.get("url")
if url:
    print("url=" + url)
elif t.get("installed") is False:
    print("state=unavailable")
else:
    print("state=%s" % (t.get("state") or "starting"))
PY
}

notify_links_email() {
  local cf_url="$1" py="${WEB_PY3:-}" rc=0 out line
  if [ "$EMAIL_NOTIFY" != "1" ]; then
    log "email: skipped (--no-email / RECORD_EMAIL=0); Cloudflare link above is still valid"
    return 0
  fi
  if [ ! -f "$EMAIL_HELPER" ]; then
    log "email: skipped (helper not found: $EMAIL_HELPER); Cloudflare link above is still valid"
    return 0
  fi
  if [ -z "$py" ] || ! command -v "$py" >/dev/null 2>&1; then
    py="$(command -v python3 2>/dev/null || true)"
  fi
  if [ -z "$py" ]; then
    log "email: skipped (python3 not found); Cloudflare link above is still valid"
    return 0
  fi
  out="$("$py" "$EMAIL_HELPER" \
      --credentials "$EMAIL_CREDENTIALS" \
      --recipients-dir "$EMAIL_RECIPIENTS_DIR" \
      --cloudflare-url "$cf_url" \
      --local-url "${WEB_LOCAL_URL:-}" \
      --lan-url "${WEB_LAN_URL:-}" \
      --session "$SESSION" 2>&1)" || rc=$?
  while IFS= read -r line; do
    [ -n "$line" ] && log "$line"
  done <<< "$out"
  if [ "$rc" -ne 0 ]; then
    log "WARNING: email notification failed (rc=$rc); Cloudflare link above is still valid; recording continues"
  fi
  return 0
}

watch_tunnel_url() {
  local i info
  for i in $(seq 1 120); do
    info="$(web_tunnel_info || true)"
    case "$info" in
      url=*)
        log "web UI (Cloudflare): ${info#url=}"
        notify_links_email "${info#url=}"
        return 0
        ;;
      state=unavailable)
        log "web UI (Cloudflare): unavailable (cloudflared not installed)"
        return 0
        ;;
      state=error)
        log "web UI (Cloudflare): error (see $SESSION/web.log)"
        return 0
        ;;
    esac
    sleep 1
  done
  log "web UI (Cloudflare): still starting (see $SESSION/web.log)"
}

start_web_ui() {
  [ "$NO_WEB" = "1" ] && return 0
  local args=(--live-only --host "$WEB_HOST" --port "$WEB_PORT"
              --ingest-port "$INGEST_PORT")
  # The incremental DSM worker publishes an LVD1 preview snapshot after each
  # closed chunk; the DSM tab renders it (no DemService in recording mode).
  if [ "$POST_DSM" = "1" ] && [ -z "$REPLAY_BAG" ] && [ "$NO_GPS" != "1" ]; then
    args+=(--live-dsm "$SESSION/.dsm_incremental/dsm_live.bin")
  fi
  if [ "${NO_TUNNEL:-0}" = "1" ]; then
    args+=(--no-tunnel)
  fi
  log "web UI: starting Flask live view on port ${WEB_PORT} (log: $SESSION/web.log)"
  LIDAR_TUNNEL_LOG="$SESSION/tunnel.log" "$WEB_PY3" webapp/app.py "${args[@]}" \
    >>"$SESSION/web.log" 2>&1 &
  WEB_PID=$!
  disown "$WEB_PID" 2>/dev/null || true
  local ready=0 i
  for i in $(seq 1 40); do
    if curl -s --max-time 1 "$WEB_API/api/status" >/dev/null 2>&1; then
      ready=1
      break
    fi
    if ! kill -0 "$WEB_PID" 2>/dev/null; then
      break
    fi
    sleep 0.5
  done
  if [ "$ready" != "1" ]; then
    tail -n 20 "$SESSION/web.log" 2>/dev/null | sed 's/^/[record]   /' >&2 || true
    die "the web UI did not start on $WEB_API; see $SESSION/web.log"
  fi
  log "web UI (local): http://127.0.0.1:${WEB_PORT}/"
  WEB_LOCAL_URL="http://127.0.0.1:${WEB_PORT}/"
  WEB_LAN_URL=""
  if [ "$WEB_HOST" = "0.0.0.0" ]; then
    local lan_ip
    lan_ip="$("$WEB_PY3" - <<'PY' 2>/dev/null
import socket
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.connect(("8.8.8.8", 80))
    print(s.getsockname()[0])
except Exception:
    pass
finally:
    s.close()
PY
)"
    [ -n "$lan_ip" ] || lan_ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
    if [ -n "$lan_ip" ]; then
      WEB_LAN_URL="http://${lan_ip}:${WEB_PORT}/"
      log "web UI (same LAN): ${WEB_LAN_URL}"
    fi
  else
    log "web UI: bound to ${WEB_HOST}:${WEB_PORT} (loopback only)"
  fi
  if [ "${NO_TUNNEL:-0}" = "1" ]; then
    log "web UI (Cloudflare): disabled (NO_TUNNEL=1)"
  else
    log "web UI (Cloudflare): starting; the public URL will be printed when ready"
    watch_tunnel_url &
    WEB_WATCH_PID=$!
    disown "$WEB_WATCH_PID" 2>/dev/null || true
  fi
}

shutdown_all() {
  local signal_name="$1" exit_code="${2:-0}"
  [ "$SHUTTING_DOWN" = "1" ] && return 0
  SHUTTING_DOWN=1
  trap - INT TERM EXIT

  log "stopping ($signal_name)"

  # 1. Raw bag first: SIGINT makes rosbag finalize a readable .bag file.
  if [ -n "$BAG_PID" ] && kill -0 "$BAG_PID" 2>/dev/null; then
    kill -INT "$BAG_PID" 2>/dev/null || true
    for _ in $(seq 1 40); do
      kill -0 "$BAG_PID" 2>/dev/null || break
      sleep 0.5
    done
    kill -TERM "$BAG_PID" 2>/dev/null || true
    wait "$BAG_PID" 2>/dev/null || true
    log "rosbag stopped"
  fi

  # 2. Recorder: SIGINT finalizes the active chunk (header rewritten, .tmp
  #    renamed) and writes index/session.json.  Only then is FAST-LIO2 killed,
  #    so no message is written into a half-dead stack.
  if [ -n "$REC_PID" ]; then
    if kill -0 "$REC_PID" 2>/dev/null; then
      kill -INT "$REC_PID" 2>/dev/null || true
      local waited=0
      while kill -0 "$REC_PID" 2>/dev/null; do
        if [ "$waited" -ge "$RECORD_STOP_TIMEOUT" ]; then
          log "WARNING recorder did not stop within ${RECORD_STOP_TIMEOUT}s; sending SIGTERM"
          kill -TERM "$REC_PID" 2>/dev/null || true
          sleep 5
          kill -0 "$REC_PID" 2>/dev/null && kill -KILL "$REC_PID" 2>/dev/null || true
          RECORD_FAILED=1
          break
        fi
        sleep 1
        waited=$((waited + 1))
      done
      if wait "$REC_PID" 2>/dev/null; then
        log "recorder stopped cleanly"
      else
        RECORD_FAILED=1
        log "ERROR: recorder exited non-zero (see $SESSION/recording.log)"
      fi
    else
      wait "$REC_PID" 2>/dev/null || RECORD_FAILED=1
    fi
  fi

  # 2b. GPS logger: flush and close the whole-session NMEA/CSV files.
  if [ -n "$GPS_PID" ]; then
    if kill -0 "$GPS_PID" 2>/dev/null; then
      kill -TERM "$GPS_PID" 2>/dev/null || true
      local gwait=0
      while kill -0 "$GPS_PID" 2>/dev/null; do
        if [ "$gwait" -ge 10 ]; then
          kill -KILL "$GPS_PID" 2>/dev/null || true
          break
        fi
        sleep 0.5
        gwait=$((gwait + 1))
      done
    fi
    wait "$GPS_PID" 2>/dev/null || true
    log "gps stopped"
  fi

  # 3. Web UI, live bridge and tunnel watcher.
  for pid in "$WEB_WATCH_PID" "$BRIDGE_PID" "$WEB_PID"; do
    [ -n "$pid" ] || continue
    kill -0 "$pid" 2>/dev/null || continue
    kill_tree "$pid" TERM
  done

  # 4. FAST-LIO2 + converter, then the driver and any roscore we started.
  for pid in "$ROSLAUNCH_PID" "$LIVE_PID" "$ROSCORE_PID"; do
    [ -n "$pid" ] || continue
    kill -0 "$pid" 2>/dev/null || continue
    kill_tree "$pid" TERM
  done
  sleep 1
  for pid in "$WEB_WATCH_PID" "$BRIDGE_PID" "$WEB_PID" "$ROSLAUNCH_PID" "$LIVE_PID" "$ROSCORE_PID"; do
    [ -n "$pid" ] || continue
    kill -0 "$pid" 2>/dev/null || continue
    kill_tree "$pid" KILL
  done
  for pid in "$WEB_WATCH_PID" "$BRIDGE_PID" "$WEB_PID"; do
    [ -n "$pid" ] || continue
    wait "$pid" 2>/dev/null || true
  done

  # 5. Post-record georeferenced DSM, after recording/GPS files are closed
  #    and before summary/permissions so the outputs are listed and readable.
  #    Incremental state (if worker was started) finalizes first; the existing
  #    batch tools/post_record_dsm.py is the intact fallback on any failure.
  if [ "$POST_DSM" = "1" ] && [ -z "$REPLAY_BAG" ] && [ "$NO_GPS" != "1" ] \
     && { [ -n "$WORKER_PID" ] || [ -n "$WORKER_STATE_DIR" ] \
          || [ -f "$SESSION/.dsm_incremental/state.npz" ]; }; then
    if run_incremental_dsm; then
      :
    else
      log "WARNING: dsm-incremental: falling back to batch post_record_dsm.py (state kept in $SESSION/.dsm_incremental)"
      run_post_dsm
    fi
  else
    run_post_dsm
  fi

  summary
  finalize_permissions
  if [ "$RECORD_FAILED" = "1" ]; then
    exit 1
  fi
  # Preserve a non-zero status from the code path that triggered the EXIT trap
  # (startup failures must not look like a clean recording).
  if [ "$exit_code" != "0" ]; then
    exit "$exit_code"
  fi
  exit 0
}

trap 'shutdown_all INT 130' INT
trap 'shutdown_all TERM 143' TERM
# A failure anywhere (set -e) still runs the cleanup, and the EXIT status is
# preserved by shutdown_all's explicit exit.
trap 'shutdown_all EXIT $?' EXIT

# ---------------------------------------------------------------------------
# GPS logger (whole-session files, live mode): read gpsd on localhost:2947,
# write every raw NMEA sentence to gps_raw.nmea and one row per GGA fix to
# gps.csv.  Independent of ROS and of the chunked LiDAR files: one pair for
# the entire session.  If gpsd is unavailable the logger logs why and the
# LiDAR recording continues unaffected.
# ---------------------------------------------------------------------------
if [ "$NO_GPS" = "1" ]; then
  log "gps: disabled (--no-gps)"
elif [ -n "$REPLAY_BAG" ]; then
  log "gps: skipped (validation replay, no sensor)"
elif [ ! -f "$GPS_RECORDER" ]; then
  log "WARNING: gps: $GPS_RECORDER missing; GPS is not recorded"
else
  _gps_py=""
  if type lidar_python3 >/dev/null 2>&1; then
    _gps_py="$(lidar_python3 2>/dev/null || true)"
  fi
  if [ -z "$_gps_py" ] && command -v python3 >/dev/null 2>&1; then
    _gps_py="$(command -v python3)"
  fi
  if [ -z "$_gps_py" ]; then
    log "WARNING: gps: no Python 3 interpreter found; GPS is not recorded"
  else
    "$_gps_py" "$GPS_RECORDER" --session-dir "$SESSION" \
      >>"$SESSION/gps.log" 2>&1 &
    GPS_PID=$!
    log "gps: logging to $SESSION/gps_raw.nmea and $SESSION/gps.csv (gpsd ${GPSD_HOST:-localhost}:${GPSD_PORT:-2947}, log: gps.log)"
    # Wait briefly for the first fix so startup prints a clear GPS confirmation
    # alongside the LiDAR lines.  Non-fatal: no GPS never stops the recording.
    _gps_rows=0
    for _i in $(seq 1 10); do
      if [ -f "$SESSION/gps.csv" ]; then
        _gps_rows=$(awk 'END{print (NR > 1 ? NR - 1 : 0)}' "$SESSION/gps.csv" 2>/dev/null || echo 0)
        [ "${_gps_rows:-0}" -ge 1 ] && break
      fi
      kill -0 "$GPS_PID" 2>/dev/null || break
      sleep 0.5
    done
    if ! kill -0 "$GPS_PID" 2>/dev/null; then
      log "WARNING: gps: logger exited (see $SESSION/gps.log); LiDAR recording continues"
      wait "$GPS_PID" 2>/dev/null || true
      GPS_PID=""
    elif [ "${_gps_rows:-0}" -ge 1 ]; then
      _gps_summary="$(awk -F, '
        NR == 1 { for (i = 1; i <= NF; i++) c[$i] = i; next }
        NF > 1 {
          q = $c["fix_quality"]; t = $c["gps_utc_time"]
          m = $c["fix_mode"]; n = $c["satellites_used"]
          prn = $c["sbas_prn"]; sys = $c["sbas_system"]
          snr = $c["sbas_snr_dbhz"]; used = $c["sbas_used"]
        }
        END {
          if (q == "2") qt = "quality 2 (SBAS/DGPS corrections APPLIED)";
          else if (q == "1") qt = "quality 1 (GPS only, corrections NOT applied)";
          else if (q == "0" || q == "") qt = "quality 0 (NO FIX)";
          else qt = "quality " q;
          det = "";
          if (prn != "") {
            det = (sys == "" ? "SBAS" : sys) " detected PRN " prn;
            if (snr != "") det = det " (" snr " dB-Hz" (used == "yes" ? ", used" : "") ")";
            else if (used == "yes") det = det " (used)";
          }
          if (q == "2") sb = (det != "" ? "SBAS corrections APPLIED: " det : "SBAS corrections APPLIED (no SBAS satellite reported)");
          else if (q == "1") sb = (det != "" ? "corrections NOT applied (GPS only): " det : "corrections NOT applied (GPS only; no SBAS satellite detected)");
          else sb = (det != "" ? "NO FIX; corrections not applied; " det : "NO FIX; no SBAS satellite detected; corrections not applied");
          printf "UTC %s, %s, %s, sats %s, %s\n", t, qt, (m == "" ? "no fix mode" : m), n, sb;
        }' "$SESSION/gps.csv" 2>/dev/null)"
      _gps_qual="$(awk -F, 'NR == 1 { for (i = 1; i <= NF; i++) if ($i == "fix_quality") q = i; next } NF > 1 { last = $q } END { print last }' "$SESSION/gps.csv" 2>/dev/null)"
      case "$_gps_qual" in
        1|2)
          log "gps: GPS is UP - gpsd connected, ${_gps_rows} fix(es) recorded; latest fix: $_gps_summary"
          ;;
        *)
          log "gps: GPS logger is up (gpsd connected, ${_gps_rows} row(s)) but NO FIX yet: $_gps_summary"
          log "gps: check antenna sky view; GPS will keep recording (see $SESSION/gps.log)"
          ;;
      esac
      unset _gps_summary _gps_qual
    elif grep -q "connected to gpsd" "$SESSION/gps.log" 2>/dev/null; then
      log "WARNING: gps: gpsd connected but no fix yet; GPS will keep recording (see $SESSION/gps.log)"
    elif grep -q "gpsd unavailable" "$SESSION/gps.log" 2>/dev/null; then
      _gps_err="$(grep 'gpsd unavailable' "$SESSION/gps.log" | tail -n 1 | sed 's/^\[gps\] //')"
      log "WARNING: gps: gpsd unavailable ($_gps_err); LiDAR recording continues, GPS will retry"
      unset _gps_err
    else
      log "WARNING: gps: gpsd has not sent data yet; will keep trying (see $SESSION/gps.log)"
    fi
    unset _gps_rows _i _gps_py
  fi
fi

# Start the low-priority incremental DSM worker once GPS is confirmed present
# (live mode only; needs the GPS logger's whole-session gps.csv).  It reads
# closed chunks independently while the pipeline continues.
start_incremental_dsm

# ---------------------------------------------------------------------------
# ROS master (reuse one that is already running)
# ---------------------------------------------------------------------------
if rosnode list >/dev/null 2>&1; then
  log "ROS master: reusing ${ROS_MASTER_URI:-http://localhost:11311}"
else
  log "ROS master: starting roscore"
  roscore >"$SESSION/roscore.log" 2>&1 &
  ROSCORE_PID=$!
  PIDS+=("$ROSCORE_PID")
  _ready=0
  for _ in $(seq 1 60); do
    if rosnode list >/dev/null 2>&1; then _ready=1; break; fi
    kill -0 "$ROSCORE_PID" 2>/dev/null || break
    sleep 0.25
  done
  [ "$_ready" = "1" ] || die "roscore did not come up; see $SESSION/roscore.log"
  unset _ready
fi

# ---------------------------------------------------------------------------
# Web UI (live view only): start before the sensor stack so the links are
# visible while the driver/LiDAR come up.  No map exporter or DSM is started.
# ---------------------------------------------------------------------------
start_web_ui

# ---------------------------------------------------------------------------
# 1. Input source: the Livox driver (live), or a bag (validation only)
# ---------------------------------------------------------------------------
if [ -n "$REPLAY_BAG" ]; then
  PLAY_SECONDS="${RECORD_REPLAY_SECONDS:-0}"
  log "VALIDATION MODE: replaying a bag instead of the live sensor"
  log "input bag: $REPLAY_BAG${PLAY_SECONDS:+ (first ${PLAY_SECONDS}s)}"
  # Only the two sensor topics are published, so the bag can never fight with
  # FAST-LIO2 over /Odometry or /cloud_registered.  --topics takes the rest of
  # the command line, so it must come last.
  _rosbag_opts=(--quiet "--bags=$REPLAY_BAG")
  [ "$PLAY_SECONDS" != "0" ] && _rosbag_opts+=(--duration "$PLAY_SECONDS")
  rosbag play "${_rosbag_opts[@]}" \
    --topics "$LIDAR_TOPIC" "$IMU_TOPIC" >>"$SESSION/driver.log" 2>&1 &
  LIVE_PID=$!
  PIDS+=("$LIVE_PID")
  unset _rosbag_opts
else
  # Cache sudo credentials once so start_live.sh can configure the sensor port
  # non-interactively (same behaviour as start_all.sh --live).
  if [ "${LIVOX_SETUP_NET:-1}" != "0" ] && [ "$(id -u)" != "0" ] \
     && ! sudo -n true 2>/dev/null && [ -t 0 ]; then
    log "network setup needs sudo (assigns ${LIVOX_HOST_CIDR:-10.77.77.5/24} to the sensor port)"
    sudo -v || true
  fi
  log "Livox driver: starting/reusing (log: $SESSION/driver.log)"
  "$HERE/scripts/start_live.sh" --profile="${LIDAR_PROFILE:-auto}" \
    >>"$SESSION/driver.log" 2>&1 &
  LIVE_PID=$!
  PIDS+=("$LIVE_PID")
fi

log "waiting for $LIDAR_TOPIC (up to ${RECORD_DRIVER_TIMEOUT}s)"
_driver_ok=0
for _i in $(seq 1 "$RECORD_DRIVER_TIMEOUT"); do
  if timeout 2 rostopic echo -n1 --noarr "$LIDAR_TOPIC" >/dev/null 2>&1; then
    _driver_ok=1
    break
  fi
  if ! kill -0 "$LIVE_PID" 2>/dev/null; then
    _live_rc=0
    wait "$LIVE_PID" || _live_rc=$?
    if [ "$_live_rc" != "0" ]; then
      log "ERROR: the input source failed to start (rc $_live_rc):"
      tail -n 20 "$SESSION/driver.log" 2>/dev/null | sed 's/^/[record]   /'
      die "no LiDAR data; fix the driver/sensor and rerun"
    fi
    # rc 0: driver already publishing (start_live.sh reuses it), or the bag is
    # shorter than the timeout and has finished.
    _driver_ok=1
    break
  fi
  if [ $((_i % 10)) = 0 ]; then
    log "still waiting for $LIDAR_TOPIC (${_i}s); last input lines:"
    tail -n 3 "$SESSION/driver.log" 2>/dev/null | sed 's/^/[record]   /'
  fi
  sleep 1
done
[ "$_driver_ok" = "1" ] || {
  tail -n 30 "$SESSION/driver.log" 2>/dev/null | sed 's/^/[record]   /'
  die "no LiDAR data on $LIDAR_TOPIC after ${RECORD_DRIVER_TIMEOUT}s"
}
unset _driver_ok _live_rc _i
log "$LIDAR_TOPIC is publishing"

# ---------------------------------------------------------------------------
# Input format, part 2 (measured): read the real type of the running topic and
# pick converter vs direct CustomMsg.  An explicit request that does not match
# what the publisher is actually sending is refused, never silently converted.
# ---------------------------------------------------------------------------
CUSTOM_TOPIC="/livox/lidar_custom"
INPUT_TYPE="$(rostopic type "$LIDAR_TOPIC" 2>/dev/null || true)"
log "input type: ${INPUT_TYPE:-<unknown>} on $LIDAR_TOPIC"

USE_CONVERTER=1
SLAM_LIDAR_TOPIC="$CUSTOM_TOPIC"
case "$INPUT_TYPE" in
  sensor_msgs/PointCloud2)
    if [ "$INPUT_FORMAT" = "custommsg" ]; then
      die "--custommsg was requested but $LIDAR_TOPIC publishes sensor_msgs/PointCloud2. Stop the driver and rerun (a fresh --live driver is started with LIVOX_XFER_FORMAT=1), or use --pointcloud2."
    fi
    USE_CONVERTER=1
    SLAM_LIDAR_TOPIC="$CUSTOM_TOPIC"
    RECORD_INPUT_FORMAT="pointcloud2+converter"
    ;;
  livox_ros_driver2/CustomMsg)
    if [ "$FASTLIO_MSG_PKG" != "livox_ros_driver2" ]; then
      die "$LIDAR_TOPIC publishes livox_ros_driver2/CustomMsg but this FAST-LIO2 build expects $FASTLIO_MSG_PKG/CustomMsg. Start the driver with LIVOX_XFER_FORMAT=0 and use --pointcloud2 (converter), or rebuild FAST-LIO2 against livox_ros_driver2."
    fi
    if [ "$INPUT_FORMAT" = "pointcloud2" ]; then
      die "--pointcloud2 was requested but $LIDAR_TOPIC publishes livox_ros_driver2/CustomMsg. Stop the driver and rerun so it starts with LIVOX_XFER_FORMAT=0, or use --custommsg."
    fi
    USE_CONVERTER=0
    SLAM_LIDAR_TOPIC="$LIDAR_TOPIC"
    RECORD_INPUT_FORMAT="custommsg"
    ;;
  livox_ros_driver/CustomMsg)
    if [ "$FASTLIO_MSG_PKG" != "livox_ros_driver" ]; then
      die "$LIDAR_TOPIC publishes livox_ros_driver/CustomMsg but this FAST-LIO2 build expects $FASTLIO_MSG_PKG/CustomMsg."
    fi
    if [ "$INPUT_FORMAT" = "pointcloud2" ]; then
      die "--pointcloud2 was requested but $LIDAR_TOPIC publishes livox_ros_driver/CustomMsg."
    fi
    USE_CONVERTER=0
    SLAM_LIDAR_TOPIC="$LIDAR_TOPIC"
    RECORD_INPUT_FORMAT="custommsg"
    ;;
  livox_ros_driver2/PointCloud2)
    die "$LIDAR_TOPIC publishes livox_ros_driver2/PointCloud2 (xfer_format=2), which neither the converter nor FAST-LIO2 accepts. Use LIVOX_XFER_FORMAT=0 (converter) or 1 (--custommsg)."
    ;;
  "")
    die "could not read the type of $LIDAR_TOPIC (rostopic type returned nothing)"
    ;;
  *)
    die "unsupported input type '$INPUT_TYPE' on $LIDAR_TOPIC (expected sensor_msgs/PointCloud2 or a Livox CustomMsg)"
    ;;
esac
if [ "$USE_CONVERTER" = "1" ]; then
  log "input path: PointCloud2 -> converter -> $CUSTOM_TOPIC (use_converter=true)"
else
  log "input path: direct $INPUT_TYPE -> FAST-LIO2 (use_converter=false)"
fi
export RECORD_INPUT_FORMAT
export RECORD_LAUNCH_ARGS="input_topic=$LIDAR_TOPIC imu_topic=$IMU_TOPIC custom_topic=$CUSTOM_TOPIC custom_msg_pkg=$FASTLIO_MSG_PKG use_converter=$([ "$USE_CONVERTER" = "1" ] && echo true || echo false) slam_lidar_topic=$SLAM_LIDAR_TOPIC lidar_queue_size=$LIDAR_QUEUE_SIZE imu_queue_size=$IMU_QUEUE_SIZE lidar_buffer_size=$LIDAR_BUFFER_SIZE"

# ---------------------------------------------------------------------------
# Live point-cloud bridge for the web UI.  It forwards the raw PointCloud2
# topic to the Flask backend (tcp 127.0.0.1:$INGEST_PORT).  It is read-only
# and independent of FAST-LIO2.  --custommsg input is CustomMsg, not
# PointCloud2, so the bridge cannot read it.
# ---------------------------------------------------------------------------
if [ "$NO_WEB" != "1" ]; then
  if [ "$INPUT_TYPE" = "sensor_msgs/PointCloud2" ]; then
    log "web live bridge: forwarding $LIDAR_TOPIC to tcp://127.0.0.1:$INGEST_PORT"
    rosrun lidar_web_bridge ros_bridge.py \
      _topic:="$LIDAR_TOPIC" \
      _imu_topic:="$IMU_TOPIC" \
      _server_port:="$INGEST_PORT" \
      _point_stride:="${POINT_STRIDE:-1}" \
      >>"$SESSION/bridge.log" 2>&1 &
    BRIDGE_PID=$!
    disown "$BRIDGE_PID" 2>/dev/null || true
    sleep 1
    if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
      tail -n 20 "$SESSION/bridge.log" 2>/dev/null | sed 's/^/[record]   /' >&2 || true
      die "the web live bridge did not start (see $SESSION/bridge.log)"
    fi
  else
    log "WARNING: $LIDAR_TOPIC publishes $INPUT_TYPE, not sensor_msgs/PointCloud2;"
    log "WARNING: the web live view cannot read CustomMsg input. Use the default"
    log "WARNING: PointCloud2 driver (LIVOX_XFER_FORMAT=0) for the live web view."
  fi
fi

# ---------------------------------------------------------------------------
# 2. FAST-LIO2 (converter + laserMapping only; no exporter)
# ---------------------------------------------------------------------------
log "FAST-LIO2: launching $LAUNCH_FILE"
# shellcheck disable=SC1090
source "$FASTLIO_WS_RESOLVED/devel/setup.bash"
# A catkin setup.bash rebuilds ROS_PACKAGE_PATH from its own workspace, so put
# this checkout back: the launch file, converter and bridge package always
# come from here. Let the bridge process keep running with its environment.
export ROS_PACKAGE_PATH="$HERE/slam_ws/src:$HERE/ros_pkg:${ROS_PACKAGE_PATH:-}"

roslaunch lidar_slam_bridge "$LAUNCH_FILE" \
  input_topic:="$LIDAR_TOPIC" \
  imu_topic:="$IMU_TOPIC" \
  custom_topic:="$CUSTOM_TOPIC" \
  custom_msg_pkg:="$FASTLIO_MSG_PKG" \
  use_converter:="$([ "$USE_CONVERTER" = "1" ] && echo true || echo false)" \
  slam_lidar_topic:="$SLAM_LIDAR_TOPIC" \
  lidar_queue_size:="$LIDAR_QUEUE_SIZE" \
  imu_queue_size:="$IMU_QUEUE_SIZE" \
  lidar_buffer_size:="$LIDAR_BUFFER_SIZE" \
  >>"$SESSION/slam.log" 2>&1 &
ROSLAUNCH_PID=$!
PIDS+=("$ROSLAUNCH_PID")

if ! wait_for_node /laserMapping "$SLAM_LIDAR_TIMEOUT"; then
  tail -n 30 "$SESSION/slam.log" 2>/dev/null | sed 's/^/[record]   /'
  die "/laserMapping never appeared within ${SLAM_LIDAR_TIMEOUT}s"
fi
log "/laserMapping is up"

if ! kill -0 "$ROSLAUNCH_PID" 2>/dev/null; then
  tail -n 30 "$SESSION/slam.log" 2>/dev/null | sed 's/^/[record]   /'
  die "FAST-LIO2 exited during startup"
fi

# Which binary is actually running?  A stale devel space or another workspace
# in PATH would show up here, and recording that would falsify the metadata.
_proc="$(pgrep -af 'fastlio_mapping' 2>/dev/null | grep -v 'pgrep' | head -n 1 || true)"
_proc_count="$(pgrep -af 'fastlio_mapping' 2>/dev/null | grep -v 'pgrep' | wc -l | tr -d ' ')"
if [ -z "$_proc" ]; then
  die "no fastlio_mapping process found after launch"
fi
if [ "$_proc_count" != "1" ]; then
  log "ERROR: $_proc_count fastlio_mapping processes are running; exactly one is required"
  die "refusing to record with duplicate SLAM processes"
fi
case "$_proc" in
  *"$FASTLIO_BIN"*) ;;
  *)
    log "ERROR: running FAST-LIO2 is not the validated binary"
    log "       expected: $FASTLIO_BIN"
    log "       running : $_proc"
    die "backend verification failed"
    ;;
esac
log "backend verified: $(echo "$_proc" | cut -d' ' -f2-)"
unset _proc _proc_count

if ! wait_for_topic_message /Odometry 30; then
  die "/Odometry did not publish within 30s of /laserMapping"
fi
if ! wait_for_topic_message /cloud_registered 30; then
  die "/cloud_registered did not publish within 30s of /laserMapping"
fi

topic_type_is /cloud_registered sensor_msgs/PointCloud2 || die "wrong /cloud_registered type"
topic_type_is "$IMU_TOPIC" sensor_msgs/Imu || die "wrong $IMU_TOPIC type"
topic_type_is /Odometry nav_msgs/Odometry || die "wrong /Odometry type"
log "topics verified: /cloud_registered PointCloud2, $IMU_TOPIC Imu, /Odometry Odometry"

export RECORD_MSG_TYPES="/cloud_registered=$(rostopic type /cloud_registered);$IMU_TOPIC=$(rostopic type "$IMU_TOPIC");/Odometry=$(rostopic type /Odometry)"

# ---------------------------------------------------------------------------
# 3. Recorder
# ---------------------------------------------------------------------------
log "recorder: starting (session $SESSION)"
python2 "$RECORDER" \
  _session_dir:="$SESSION" \
  _chunk_seconds:="$CHUNK_SECONDS" \
  _queue_size:="$QUEUE_SIZE" \
  _queue_cloud:="$QUEUE_CLOUD" \
  _queue_imu:="$QUEUE_IMU" \
  _queue_odom:="$QUEUE_ODOM" \
  _reorder_seconds:="$REORDER_SECONDS" \
  _min_free_gb:="$MIN_FREE_GB" \
  _cloud_topic:=/cloud_registered \
  _imu_topic:="$IMU_TOPIC" \
  _odom_topic:=/Odometry \
  _input_topic:="$LIDAR_TOPIC" \
  _input_counter:=true \
  >>"$SESSION/recorder.stdout.log" 2>&1 &
REC_PID=$!
PIDS+=("$REC_PID")

_ready=0
for _i in $(seq 1 30); do
  if [ -f "$SESSION/session.json" ] && [ -f "$SESSION/recording.log" ]; then
    _ready=1
    break
  fi
  if ! kill -0 "$REC_PID" 2>/dev/null; then break; fi
  sleep 0.5
done
[ "$_ready" = "1" ] || {
  tail -n 30 "$SESSION/recorder.stdout.log" 2>/dev/null | sed 's/^/[record]   /'
  die "recorder did not initialise; see $SESSION/recorder.stdout.log"
}
unset _ready _i
log "recorder: running; waiting for the first registered scan"

# ---------------------------------------------------------------------------
# 4. Optional raw rosbag (validation runs)
# ---------------------------------------------------------------------------
if [ "$BAG" = "1" ]; then
  # Raw Livox data is what a replay needs; /Odometry is tiny and lets the
  # recorded PCD/odometry be compared with the bag later.  /cloud_registered is
  # the same data as the PCD and would triple the disk use, so it is not
  # recorded by default (set RECORD_BAG_TOPICS to add it).
  BAG_TOPICS="${RECORD_BAG_TOPICS:-$LIDAR_TOPIC $IMU_TOPIC /Odometry}"
  log "rosbag: recording $BAG_TOPICS -> $RECORD_BAG_PATH"
  # shellcheck disable=SC2086
  rosbag record -O "$RECORD_BAG_PATH" $BAG_TOPICS \
    >>"$SESSION/rosbag.log" 2>&1 &
  BAG_PID=$!
  PIDS+=("$BAG_PID")
  sleep 1
  if ! kill -0 "$BAG_PID" 2>/dev/null; then
    tail -n 20 "$SESSION/rosbag.log" 2>/dev/null | sed 's/^/[record]   /'
    die "rosbag record failed to start"
  fi
fi

# Wait for the recorder to open the first chunk, so the "you can move" banner
# only appears when data is really being written to disk.
_first_chunk=0
for _i in $(seq 1 60); do
  if compgen -G "$SESSION/chunk_*.pcd.tmp" >/dev/null 2>&1 \
     || compgen -G "$SESSION/chunk_*.pcd" >/dev/null 2>&1; then
    _first_chunk=1
    break
  fi
  kill -0 "$REC_PID" 2>/dev/null || break
  sleep 0.5
done
if [ "$_first_chunk" = "1" ]; then
  log "=================================================="
  log " RECORDING STARTED - data is going to disk."
  log " You can move the sensor now."
  log " Walk at a steady pace. Do not shake the sensor."
  log " Press Ctrl+C to stop and finalize the last chunk."
  log "=================================================="
else
  log "WARNING: no chunk file appeared within 30 s; data may not be arriving."
fi
unset _i _first_chunk

MIN_FREE_KB="$(awk -v g="$MIN_FREE_GB" 'BEGIN{printf "%d", g*1024*1024}')"
log "disk watchdog: stop below ${MIN_FREE_GB} GB free"

# Last value of one health.csv column (empty when unavailable).
health_field() {
  awk -F, -v name="$1" '
    NR == 1 { for (i = 1; i <= NF; i++) if ($i == name) col = i; next }
    col && NF >= col { last = $col }
    END { if (last != "") print last }' "$SESSION/health.csv" 2>/dev/null
}

# GPS quality summary from the session gps.csv.
#   gps_summary START END  -> rows inside that chunk's host-time window
#   gps_summary            -> latest available row
gps_summary() {
  local start="${1:-}" end="${2:-}" py=""
  [ -f "$SESSION/gps.csv" ] || { printf 'no gps.csv'; return 0; }
  if type lidar_python3 >/dev/null 2>&1; then
    py="$(lidar_python3 2>/dev/null || true)"
  fi
  if [ -z "$py" ] && command -v python3 >/dev/null 2>&1; then
    py="$(command -v python3)"
  fi
  if [ -z "$py" ]; then printf 'python3 unavailable'; return 0; fi
  "$py" - "$SESSION/gps.csv" "$start" "$end" <<'PY'
import csv, sys
path, start_s, end_s = sys.argv[1], sys.argv[2], sys.argv[3]
window = bool(start_s)
try:
    start = float(start_s) if start_s else None
except ValueError:
    start = None
try:
    end = float(end_s) if end_s else None
except ValueError:
    end = None
rows = []
try:
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            try:
                t = float(r.get("host_receive_s") or "")
                q = int(r.get("fix_quality") or 0)
            except (TypeError, ValueError):
                continue
            if start is not None and t < start:
                continue
            if end is not None and t > end:
                continue
            rows.append((t, q, r))
except OSError as exc:
    print("gps.csv unreadable: %s" % exc)
    sys.exit(0)
if not rows:
    print("no GPS fixes in chunk window" if window else "no GPS fixes yet")
    sys.exit(0)
if window:
    # Best quality seen in the chunk window, latest row among equally good.
    t, q, r = max(rows, key=lambda item: (item[1], item[0]))
else:
    # Latest available row for the live progress line.
    _t, q, r = max(rows, key=lambda item: item[0])
fixes = sum(1 for _t, _q, _r in rows if _q > 0)
mode = r.get("fix_mode") or "no fix mode"
sats = r.get("satellites_used") or "?"
prn = (r.get("sbas_prn") or "").strip()
sysname = (r.get("sbas_system") or "").strip()
snr = (r.get("sbas_snr_dbhz") or "").strip()
used = (r.get("sbas_used") or "").strip()
if prn:
    detected = "%s detected PRN %s" % (sysname or "SBAS", prn)
    if snr:
        detected += " (%s dB-Hz%s)" % (snr, ", used" if used == "yes" else "")
    elif used == "yes":
        detected += " (used)"
else:
    detected = ""
if q == 2:
    qual = "quality 2 (SBAS/DGPS corrections APPLIED)" + (
        ": " + detected if detected else " (no SBAS satellite reported)")
elif q == 1:
    qual = "quality 1 (GPS only, corrections NOT applied)" + (
        "; " + detected if detected else "; no SBAS satellite detected")
elif q == 0:
    qual = "quality 0 (NO FIX)" + (
        "; " + detected + "; corrections not applied" if detected
        else "; no SBAS satellite detected; corrections not applied")
elif q in (4, 5):
    qual = "quality %d (RTK corrections APPLIED)" % q + (
        "; " + detected if detected else "")
else:
    qual = "quality %d" % q + (
        "; " + detected if detected else "; no SBAS satellite detected")
if window:
    print("%d fixes, %s, %s, sats %s" % (fixes, mode, qual, sats))
else:
    print("%s, %s, sats %s" % (mode, qual, sats))
PY
}

_warn_drops=""
_warn_lag="0"
_warn_disk="0"
_warn_temp="0"
_warn_resets=""
_warn_skip=""
_warn_buf=""
_zero_in=0
_zero_cloud=0
_zero_imu=0
_link_down=0
_last_report=0
_last_idx_rows=0
while :; do
  if ! kill -0 "$REC_PID" 2>/dev/null; then
    log "ERROR: the recorder exited unexpectedly"
    RECORD_FAILED=1
    break
  fi
  if ! kill -0 "$ROSLAUNCH_PID" 2>/dev/null; then
    log "ERROR: FAST-LIO2 stopped while recording"
    RECORD_FAILED=1
    break
  fi
  if [ -n "$REPLAY_BAG" ] && ! kill -0 "$LIVE_PID" 2>/dev/null; then
    # A validation run ends by itself when the bag (or --replay-seconds) ends.
    log "input bag finished; finalizing the recording"
    break
  fi
  _free_kb="$(df -Pk "$SESSION" 2>/dev/null | awk 'NR==2 {print $4}')"
  if [ -n "$_free_kb" ] && [ "$_free_kb" -lt "$MIN_FREE_KB" ]; then
    log "ERROR: free space ${_free_kb} KB is below the ${MIN_FREE_KB} KB watchdog;"
    log "       stopping so the recording is finalized instead of corrupted"
    RECORD_FAILED=1
    break
  fi
  if [ -n "$_free_kb" ] && [ "$_free_kb" -lt $((MIN_FREE_KB * 2)) ]; then
    if [ "$_warn_disk" != "1" ]; then
      _warn_disk=1
      log "WARNING: low disk space: $((_free_kb / 1024 / 1024)) GB free; recording stops below ${MIN_FREE_GB} GB."
    fi
  elif [ "$_warn_disk" = "1" ]; then
    _warn_disk=0
  fi

  # Health-based warnings (edge-triggered: one line when a problem starts).
  if [ -f "$SESSION/health.csv" ]; then
    _h_ov="$(health_field queue_overflow_total)"
    if [ -n "$_h_ov" ] && [ "$_h_ov" -gt 0 ] 2>/dev/null && [ "$_h_ov" != "$_warn_drops" ]; then
      _warn_drops="$_h_ov"
      log "WARNING: recorder queue overflow: $_h_ov message(s) dropped so far (cloud $(health_field dropped_cloud), imu $(health_field dropped_imu), odom $(health_field dropped_odom))."
      log "WARNING: data is missing from the session; raise --queue-size or reduce the load."
    fi

    _h_in="$(health_field input_hz)"
    if [ "${_h_in:-}" = "0" ]; then
      _zero_in=$((_zero_in + 1))
      if [ "$_zero_in" = "3" ]; then
        _link_down=1
        log "WARNING: no LiDAR frames are arriving (input 0 Hz for ~15 s). Check sensor power, cable and the driver ($SESSION/driver.log)."
      fi
    else
      _zero_in=0
    fi

    _h_cl="$(health_field cloud_hz)"
    if [ "${_h_cl:-}" = "0" ]; then
      _zero_cloud=$((_zero_cloud + 1))
      if [ "$_zero_cloud" = "3" ]; then
        _link_down=1
        log "WARNING: FAST-LIO2 is not publishing registered scans (0 Hz for ~15 s). See $SESSION/slam.log."
      fi
    else
      _zero_cloud=0
    fi

    _h_im="$(health_field imu_hz)"
    if [ "${_h_im:-}" = "0" ]; then
      _zero_imu=$((_zero_imu + 1))
      if [ "$_zero_imu" = "3" ]; then
        _link_down=1
        log "WARNING: no IMU data is arriving (0 Hz for ~15 s). FAST-LIO2 needs the IMU."
      fi
    else
      _zero_imu=0
    fi

    if [ "$_link_down" = "1" ] \
       && [ -n "${_h_in:-}" ] && [ "$_h_in" != "0" ] \
       && [ -n "${_h_cl:-}" ] && [ "$_h_cl" != "0" ] \
       && [ -n "${_h_im:-}" ] && [ "$_h_im" != "0" ]; then
      _link_down=0
      log "NOTICE: LiDAR link restored - input ${_h_in} Hz, FAST-LIO2 registered scans ${_h_cl} Hz, IMU ${_h_im} Hz. Everything is up and working; recording continues normally."
    fi

    _h_lag="$(health_field fastlio_lag_s)"
    _h_lagv="$(health_field lag_valid)"
    if [ "${_h_lagv:-}" = "1" ] && [ -n "${_h_lag:-}" ]; then
      if awk -v v="$_h_lag" 'BEGIN{exit !(v > 0.5)}'; then
        if [ "$_warn_lag" != "1" ]; then
          _warn_lag=1
          log "WARNING: FAST-LIO2 is falling behind the input by ${_h_lag} s."
          log "WARNING: the scan backlog is growing; the map will lag behind real time."
        fi
      elif awk -v v="$_h_lag" 'BEGIN{exit !(v < 0.2)}'; then
        if [ "$_warn_lag" = "1" ]; then
          _warn_lag=0
          log "NOTICE: FAST-LIO2 is keeping up with the input again (lag ${_h_lag} s)."
        fi
      fi
    fi

    _h_res="$(health_field lag_resets)"
    if [ -n "$_h_res" ] && [ "$_h_res" != "$_warn_resets" ]; then
      if [ -n "$_warn_resets" ]; then
        log "WARNING: LiDAR timestamps jumped (lag resets now $_h_res); the data may have a time discontinuity."
      fi
      _warn_resets="$_h_res"
    fi

    _h_skip="$(health_field fastlio_skip_events)"
    _h_buf="$(health_field fastlio_buffer_drops)"
    if [ -n "$_h_skip" ] && [ "$_h_skip" != "$_warn_skip" ] && [ -n "$_warn_skip" ]; then
      if [ "$_h_skip" -gt "$_warn_skip" ] && [ "$_h_skip" -gt 1 ]; then
        log "WARNING: FAST-LIO2 skipped $_h_skip scan(s) ('No point, skip this scan'); the PCD is missing those scans."
      fi
    fi
    if [ -n "$_h_buf" ] && [ "$_h_buf" != "$_warn_buf" ] && [ -n "$_warn_buf" ]; then
      if [ "$_h_buf" -gt "$_warn_buf" ]; then
        log "WARNING: FAST-LIO2 input buffer overflowed: $_h_buf scan(s) dropped."
      fi
    fi
    if [ -n "$_h_skip" ]; then _warn_skip="$_h_skip"; fi
    if [ -n "$_h_buf" ]; then _warn_buf="$_h_buf"; fi

    _h_temp="$(health_field cpu_temp_c)"
    if [ -n "$_h_temp" ] && awk -v v="$_h_temp" 'BEGIN{exit !(v > 80)}'; then
      if [ "$_warn_temp" != "1" ]; then
        _warn_temp=1
        log "WARNING: CPU temperature is ${_h_temp} C (over 80 C). The board may throttle and drop frames."
      fi
    elif [ "$_warn_temp" = "1" ] && [ -n "$_h_temp" ]; then
      _warn_temp=0
      log "NOTICE: CPU temperature is back to ${_h_temp} C."
    fi
    unset _h_ov _h_in _h_cl _h_im _h_lag _h_lagv _h_res _h_skip _h_buf _h_temp
  fi

  # Per-chunk confirmation as soon as a chunk appears in index.csv, with the
  # GPS quality/SBAS PRN for that chunk's time window.
  if [ -f "$SESSION/index.csv" ]; then
    _nidx="$(awk 'END{print (NR > 1 ? NR - 1 : 0)}' "$SESSION/index.csv" 2>/dev/null)"
    if [ "${_nidx:-0}" -gt "$_last_idx_rows" ] 2>/dev/null; then
      while [ "$_last_idx_rows" -lt "$_nidx" ]; do
        _row="$(awk -F, -v n="$_last_idx_rows" '
          NR == 1 { for (i = 1; i <= NF; i++) c[$i] = i; next }
          (NR - 2) == n {
            print $c["chunk"] "," $c["host_start_s"] "," $c["host_end_s"] "," \
                  $c["points"] "," $c["registered_scans"] "," $c["input_scans"] "," \
                  $c["registered_pct"] "," $c["status"]
          }' "$SESSION/index.csv" 2>/dev/null)"
        _last_idx_rows=$((_last_idx_rows + 1))
        [ -n "$_row" ] || continue
        IFS=, read -r _cnum _cstart _cend _cpts _creg _cinp _cpct _cstatus <<< "$_row"
        _pfile="$SESSION/chunk_$(printf '%04d' "$_cnum").pcd"
        _csize=""
        [ -f "$_pfile" ] && _csize="$(du -h "$_pfile" 2>/dev/null | awk '{print $1}')"
        _cline="chunk $(printf '%04d' "$_cnum") complete (${_cstatus:-?}): ${_cpts:-?} pts, ${_creg:-?}/${_cinp:-?} scans (${_cpct:-?}%), ${_csize:-size ?}"
        if [ -f "$SESSION/gps.csv" ]; then
          _cline="$_cline | GPS: $(gps_summary "$_cstart" "$_cend")"
        fi
        log "$_cline"
        unset _row _cnum _cstart _cend _cpts _creg _cinp _cpct _cstatus _pfile _csize _cline
      done
    fi
    unset _nidx
  fi

  _now="$(date +%s)"
  if [ $((_now - _last_report)) -ge 30 ]; then
    _last_report="$_now"
    _chunks="$(find "$SESSION" -maxdepth 1 -name 'chunk_*.pcd' 2>/dev/null | wc -l | tr -d ' ')"
    _closed="$(find "$SESSION" -maxdepth 1 -name 'chunk_*.pcd.tmp' 2>/dev/null | wc -l | tr -d ' ')"
    _reg="$(health_field registered_scans_total)"
    _inp="$(health_field input_scans_total)"
    _lag="$(health_field fastlio_lag_s)"
    _gps_now=""
    if [ -f "$SESSION/gps.csv" ]; then
      _gps_now=", GPS: $(gps_summary)"
    fi
    log "progress: ${_chunks} completed chunk(s), ${_closed} open, $((_free_kb / 1024 / 1024)) GB free, scans ${_reg:-0}/${_inp:-0}, lag ${_lag:-?} s${_gps_now}"
    unset _gps_now
  fi
  unset _free_kb _now _chunks _closed _reg _inp _lag
  sleep 5
done

shutdown_all MONITOR
