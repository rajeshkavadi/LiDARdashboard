#!/usr/bin/env bash
# Read-only preflight / health check for a LIVE FAST-LIO2 -> DSM dashboard.
#
# It inspects an already-running stack: it never starts SLAM, Flask, the Livox
# driver or a ROS master, and it never terminates anything. The only optional
# side effect is `--record`, which writes one bag of the live topics.
#
# Usage:
#   tools/live_check.sh                  # checks only
#   tools/live_check.sh --record DIR     # checks, then records live topics
#   tools/live_check.sh --help
#
# Environment (all optional):
#   ROS_MASTER_URI   ROS master of the running stack (default: the shell's)
#   FASTLIO_WS       FAST-LIO2 workspace to validate (default: the one pinned
#                    in ~/.config/lidar_dashboard.env, else autodiscovery)
#   LIDAR_ENV_FILE   alternative machine-local settings file
#   LIDAR_TOPIC      raw LiDAR topic         (default /livox/lidar)
#   IMU_TOPIC        IMU topic               (default /livox/imu)
#   CUSTOM_TOPIC     converted CustomMsg     (default /livox/lidar_custom)
#   ODOM_TOPIC       SLAM odometry           (default /Odometry)
#   CLOUD_TOPIC      registered cloud        (default /cloud_registered)
#   IMU_WINDOW_S     IMU preflight window    (default 1.0 s)
#   RATE_WINDOW_S    rate measurement window (default 6 s)
#   RECORD_SECONDS   stop recording after N s (default 0 = until Ctrl+C)
#
# Exit status: 0 = every required check passed, 1 = at least one failed,
# 2 = usage / environment problem (nothing was checked).
#
# What each check means:
#   * live_check only tells you the *plumbing* is right. FAST-LIO2's own
#     initialisation ("IMU Initial Done" in the laserMapping output) is what
#     says the estimator is ready; the IMU numbers below are a preflight, not a
#     substitute.
#   * /livox/lidar, /livox/imu: exactly one publisher each. Two publishers
#     (driver + rosbag, or two drivers) feed duplicate scans and the map jumps.
#   * /laserMapping present and /lidar_odometry absent: the validated mapping
#     backend is FAST-LIO2; the bundled ICP odometry drifts.
#   * FASTLIO_WS Release build: validates the binary the running node is
#     actually using, from its /proc/<pid>/exe path.
#   * Topics publishing: /Odometry and the registered cloud must be live; the
#     sensor must be stationary during initialisation, so a scan-to-scan jump
#     here means "wait / restart", not "walk".
set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE" || exit 2

LIDAR_TOPIC="${LIDAR_TOPIC:-/livox/lidar}"
IMU_TOPIC="${IMU_TOPIC:-/livox/imu}"
CUSTOM_TOPIC="${CUSTOM_TOPIC:-/livox/lidar_custom}"
ODOM_TOPIC="${ODOM_TOPIC:-/Odometry}"
CLOUD_TOPIC="${CLOUD_TOPIC:-/cloud_registered}"
IMU_WINDOW_S="${IMU_WINDOW_S:-1.0}"
RATE_WINDOW_S="${RATE_WINDOW_S:-6}"
RECORD_SECONDS="${RECORD_SECONDS:-0}"

RECORD_DIR=""
while [ $# -gt 0 ]; do
  case "$1" in
    --record) RECORD_DIR="${2:-}"; shift 2 ;;
    --record=*) RECORD_DIR="${1#*=}"; shift ;;
    --record-seconds) RECORD_SECONDS="${2:-0}"; shift 2 ;;
    -h|--help) sed -n '2,45p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "live_check: unknown option: $1 (try --help)" >&2; exit 2 ;;
  esac
done

FAILED=0
WARNED=0
pass() { printf '  [PASS] %s\n' "$*"; }
fail() { printf '  [FAIL] %s\n' "$*"; FAILED=$((FAILED + 1)); }
warn() { printf '  [WARN] %s\n' "$*"; WARNED=$((WARNED + 1)); }
info() { printf '  [INFO] %s\n' "$*"; }

# ROS Melodic is Python 2; a Python 3 PYTHONPATH breaks every ros* tool.
# shellcheck source=scripts/ros_py2_env.sh
[ -f "$HERE/scripts/ros_py2_env.sh" ] && source "$HERE/scripts/ros_py2_env.sh" && ros_py2_sanitize
# Machine-local pins (FASTLIO_WS, ...), shell environment wins.
# shellcheck source=scripts/lidar_env.sh
[ -f "$HERE/scripts/lidar_env.sh" ] && source "$HERE/scripts/lidar_env.sh" && lidar_env_load
# shellcheck source=scripts/fastlio2_ws.sh
[ -f "$HERE/scripts/fastlio2_ws.sh" ] && source "$HERE/scripts/fastlio2_ws.sh"

if ! command -v rosnode >/dev/null 2>&1; then
  echo "live_check: ROS tools not found; source /opt/ros/melodic/setup.bash" >&2
  exit 2
fi
if ! rosnode list >/dev/null 2>&1; then
  echo "live_check: no ROS master reachable at ${ROS_MASTER_URI:-http://localhost:11311}." >&2
  echo "live_check: start the stack first (sudo ./scripts/start_all.sh --live)." >&2
  exit 2
fi

echo "== live stack =="
info "ROS master: ${ROS_MASTER_URI:-default}"

# ---------------------------------------------------------------------------
# 1. Nodes: FAST-LIO2 present, bundled ICP absent
# ---------------------------------------------------------------------------
NODES="$(rosnode list 2>/dev/null || true)"
MAPPING_COUNT=$(printf '%s\n' "$NODES" | grep -cx '/laserMapping' || true)
if [ "$MAPPING_COUNT" = "1" ]; then
  pass "exactly one FAST-LIO2 mapping node (/laserMapping)"
elif [ "$MAPPING_COUNT" = "0" ]; then
  fail "no FAST-LIO2 mapping node (/laserMapping) is running"
else
  fail "$MAPPING_COUNT /laserMapping nodes are running (duplicate FAST-LIO2)"
fi
if printf '%s\n' "$NODES" | grep -qx '/lidar_odometry'; then
  fail "the bundled ICP backend (/lidar_odometry) is running; live mapping must use FAST-LIO2 only"
else
  pass "no built-in ICP odometry node (/lidar_odometry)"
fi

BACKEND=""
if [ "$MAPPING_COUNT" -ge 1 ] 2>/dev/null; then
  BACKEND="fastlio2"
  pass "backend is FAST-LIO2 (not the ICP fallback)"
else
  fail "backend is not FAST-LIO2 (no /laserMapping)"
fi

# ---------------------------------------------------------------------------
# 2. Workspace + Release build of the binary that is actually running
# ---------------------------------------------------------------------------
RUNNING_BIN=""
for pid in $(pgrep -f 'fastlio_mapping' 2>/dev/null); do
  exe="$(readlink -f "/proc/$pid/exe" 2>/dev/null || true)"
  [ -n "$exe" ] && RUNNING_BIN="$exe" && break
done

EXPECTED_WS=""
if command -v fastlio2_resolve >/dev/null 2>&1; then
  if fastlio2_resolve "$HERE"; then
    EXPECTED_WS="$FASTLIO_RESOLVED_WS"
  else
    warn "FAST-LIO2 workspace could not be resolved: $FASTLIO_RESOLVE_ERROR"
  fi
fi

if [ -z "$RUNNING_BIN" ]; then
  fail "no fastlio_mapping process found, so the backend binary cannot be validated"
else
  info "running binary: $RUNNING_BIN"
  if [ -n "$EXPECTED_WS" ]; then
    case "$RUNNING_BIN" in
      "$EXPECTED_WS"/devel/lib/fast_lio/fastlio_mapping)
        pass "running binary is from the configured workspace ($EXPECTED_WS)"
        ;;
      *)
        fail "running binary is NOT from the configured workspace"
        info "  expected workspace: $EXPECTED_WS"
        ;;
    esac
  fi
  WS_OF_BIN="$(printf '%s' "$RUNNING_BIN" | sed 's#/devel/lib/fast_lio/fastlio_mapping$##')"
  if command -v fastlio2_build_type >/dev/null 2>&1; then
    BUILD_TYPE="$(fastlio2_build_type "$WS_OF_BIN")"
    if [ "$BUILD_TYPE" = "release" ]; then
      pass "FAST-LIO2 build is Release (effective flags: -DNDEBUG)"
    else
      fail "FAST-LIO2 build is '$BUILD_TYPE', not Release (throughput numbers do not apply)"
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 3. Publishers: exactly one LiDAR, exactly one IMU
# ---------------------------------------------------------------------------
count_publishers() {
  # rostopic info prints "Publishers:" then one indented line per publisher.
  rostopic info "$1" 2>/dev/null | awk '
    /^Publishers:/ { inpub = 1; next }
    inpub && /^[^ ]/ { inpub = 0 }
    inpub && NF { n++ }
    END { print n + 0 }'
}

check_publishers() {
  local topic="$1" what="$2" n
  n="$(count_publishers "$topic")"
  if [ "$n" = "1" ]; then
    pass "exactly one publisher on $topic ($what)"
  elif [ "$n" = "0" ]; then
    fail "no publisher on $topic ($what is not being published)"
  else
    fail "$n publishers on $topic ($what): duplicate sources feed duplicate scans"
    rostopic info "$topic" 2>/dev/null | sed -n '/Publishers:/,$p' | sed 's/^/         /'
  fi
}
echo
echo "== data sources =="
check_publishers "$LIDAR_TOPIC" "raw LiDAR"
check_publishers "$IMU_TOPIC" "IMU"

# ---------------------------------------------------------------------------
# 4. Expected SLAM topics are alive
# ---------------------------------------------------------------------------
topic_type() { rostopic type "$1" 2>/dev/null || true; }

check_topic_type() {
  local topic="$1" expected="$2" got
  got="$(topic_type "$topic")"
  if [ "$got" = "$expected" ]; then
    pass "$topic is $expected"
  elif [ -z "$got" ]; then
    fail "$topic does not exist (is the SLAM exporter up?)"
  else
    fail "$topic is $got, expected $expected"
  fi
}
echo
echo "== SLAM topics =="
check_topic_type "$ODOM_TOPIC" "nav_msgs/Odometry"
check_topic_type "$CLOUD_TOPIC" "sensor_msgs/PointCloud2"

rate_of() {
  # Last "average rate:" of rostopic hz, or empty.
  timeout "$((RATE_WINDOW_S + 2))" rostopic hz --window=20 "$1" 2>/dev/null \
    | sed -n 's/.*average rate: \([0-9.]*\).*/\1/p' | tail -n 1
}

for topic in "$LIDAR_TOPIC:$RATE_WINDOW_S" "$ODOM_TOPIC:$RATE_WINDOW_S" \
             "$CUSTOM_TOPIC:$RATE_WINDOW_S" "$IMU_TOPIC:$RATE_WINDOW_S"; do
  name="${topic%%:*}"
  rate="$(rate_of "$name")"
  if [ -z "$rate" ]; then
    if [ "$name" = "$CUSTOM_TOPIC" ]; then
      warn "$name is not publishing (converter down? FAST-LIO2 would get no input)"
    else
      fail "$name is not publishing"
    fi
  else
    printf '  [INFO] %s rate: %s Hz\n' "$name" "$rate"
  fi
done

# ---------------------------------------------------------------------------
# 5. IMU preflight: is the sensor still enough to initialise?
# ---------------------------------------------------------------------------
echo
echo "== IMU preflight (${IMU_WINDOW_S}s window) =="
echo "  Move nothing until FAST-LIO2 logs 'IMU Initial Done'."
IMU_OUT="$(python2 - "$IMU_TOPIC" "$IMU_WINDOW_S" <<'PY' 2>/dev/null
import math, sys, time
import rospy
from sensor_msgs.msg import Imu
topic, window = sys.argv[1], float(sys.argv[2])
rospy.init_node("live_check_imu", anonymous=True, disable_signals=True)
samples = []
def cb(msg):
    a = msg.linear_acceleration
    g = msg.angular_velocity
    samples.append((math.sqrt(a.x*a.x + a.y*a.y + a.z*a.z),
                    math.sqrt(g.x*g.x + g.y*g.y + g.z*g.z)))
sub = rospy.Subscriber(topic, Imu, cb, queue_size=200)
deadline = time.time() + window
while time.time() < deadline and not rospy.is_shutdown():
    time.sleep(0.02)
sub.unregister()
if not samples:
    print("nosamples")
else:
    acc = [s[0] for s in samples]
    gyr = [s[1] for s in samples]
    print("acc_mean=%.4f acc_min=%.4f acc_max=%.4f gyro_max=%.4f n=%d"
          % (sum(acc)/len(acc), min(acc), max(acc), max(gyr), len(samples)))
PY
)"
case "$IMU_OUT" in
  ""|"nosamples")
    warn "no IMU samples received in ${IMU_WINDOW_S}s; cannot run the preflight"
    ;;
  *)
    info "$IMU_OUT"
    acc_mean="$(printf '%s\n' "$IMU_OUT" | sed -n 's/.*acc_mean=\([0-9.]*\).*/\1/p')"
    gyro_max="$(printf '%s\n' "$IMU_OUT" | sed -n 's/.*gyro_max=\([0-9.]*\).*/\1/p')"
    if awk -v v="$gyro_max" 'BEGIN { exit !(v < 0.05) }'; then
      pass "gyroscope magnitude ${gyro_max} rad/s < 0.05 rad/s (sensor is still)"
    else
      fail "gyroscope magnitude ${gyro_max} rad/s >= 0.05 rad/s (sensor is moving)"
    fi
    if awk -v v="$acc_mean" 'BEGIN { exit !(v >= 0.98 && v <= 1.02) }'; then
      pass "acceleration magnitude ${acc_mean} g within 1.00 +/- 0.02 g"
    else
      fail "acceleration magnitude ${acc_mean} g outside 1.00 +/- 0.02 g"
    fi
    ;;
esac

# ---------------------------------------------------------------------------
# 6. Optional recording for later offline evaluation
# ---------------------------------------------------------------------------
if [ -n "$RECORD_DIR" ]; then
  mkdir -p "$RECORD_DIR" || { echo "live_check: cannot create $RECORD_DIR" >&2; exit 2; }
  STAMP="$(date '+%Y%m%d_%H%M%S')"
  BAG="$RECORD_DIR/live_${STAMP}.bag"
  echo
  echo "== recording =="
  info "writing $BAG"
  info "topics: $LIDAR_TOPIC $IMU_TOPIC $CUSTOM_TOPIC $ODOM_TOPIC"
  REC_ARGS=(-O "$BAG")
  if [ "$RECORD_SECONDS" != "0" ]; then
    REC_ARGS+=(--duration="$RECORD_SECONDS")
    info "stops automatically after ${RECORD_SECONDS}s"
  else
    info "press Ctrl+C once to stop; rosbag finalises the .bag before exiting"
  fi
  # ROS's setup.sh forwards "$@" to _setup_util.py, so keep rosbag's own
  # arguments away from any sourced setup script.
  set -- "${REC_ARGS[@]}"
  rosbag record "$@" "$LIDAR_TOPIC" "$IMU_TOPIC" "$CUSTOM_TOPIC" "$ODOM_TOPIC"
  RC=$?
  if [ -f "$BAG" ]; then
    pass "recorded $BAG ($(du -h "$BAG" | awk '{print $1}'))"
    info "evaluate it with tools/eval_dsm.py once you have a map + trajectory"
  else
    warn "no bag was written (recording was interrupted before the first message)"
  fi
  [ "$RC" = "0" ] || warn "rosbag record exited with status $RC"
fi

echo
if [ "$FAILED" -eq 0 ]; then
  echo "live_check: OK ($WARNED warning(s))"
  exit 0
fi
echo "live_check: $FAILED check(s) failed ($WARNED warning(s))"
exit 1
