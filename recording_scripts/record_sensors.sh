#!/usr/bin/env bash
#
# record_sensors.sh
# -----------------------------------------------------------------------------
# Record the Livox MID-360S (LiDAR + IMU) and, optionally, a u-blox GPS into a
# single, continuous session directory.
#
#   * Rosbag          -> <session>/lidar_data/livox_<stamp>.bag
#                        topics: /livox/lidar (PointCloud2, ~10 Hz)
#                                /livox/imu   (Imu,       ~200 Hz)
#   * u-blox raw NMEA -> <session>/gps_data/gps_<stamp>.txt   (optional)
#
# ONE bag per session: rosbag is started once and stopped once.  Nothing is
# split, so there are no seams and the original ROS message timestamps are
# preserved exactly.  Ctrl+C sends SIGINT to rosbag, which finalises
# (<name>.bag.active -> <name>.bag) before the script exits.
#
# Every run gets its own session directory, so a directory never holds files
# from a previous recording:
#
#   ~/sensor_recording/2026-12-08/recording_174501/
#       lidar_data/livox_2026-12-08-17-45-01.bag
#       gps_data/gps_20261208_174501.txt        (GPS mode only)
#       recording_174501.log
#       recording_174501.csv
#
# `--lidar` records LiDAR + IMU only: the u-blox receiver is not probed,
# gpsd is not started, and no GPS topics are recorded.  Both /livox/lidar and
# /livox/imu still go into the bag, because FAST-LIO2 needs both.
#
# Tested target: Ubuntu 18.04 + ROS Melodic + livox_ros_driver2 + u-blox 7.
#
# Usage:
#   sudo bash record_sensors.sh --lidar                 # live until Ctrl+C
#   sudo bash record_sensors.sh --lidar --duration 600  # exactly 10 minutes
#   sudo bash record_sensors.sh                          # LiDAR + GPS
#   sudo bash record_sensors.sh --no-gps                 # LiDAR/IMU only
#   sudo bash record_sensors.sh --no-lidar               # GPS only
#   sudo bash record_sensors.sh --lidar --dry-run        # print config only
#   sudo bash record_sensors.sh --help
#
# Environment overrides (upper-case names mirror the long options):
#   DURATION, GPS_DEV, NET_IFACE, LIDAR_IP, LOCAL_IP, ROS_SETUP,
#   LIVOX_WS_SETUP, LIVOX_PKG, LIVOX_LAUNCH, CONFIG_TEMPLATE, TOPICS,
#   OUTPUT_DIR, SESSION_DATE
#
# NOTE: run with sudo for the IP/GPSD setup.  The output directory is always
# resolved against the *invoking* user's home, even when sudo changes ~ to /root.
# -----------------------------------------------------------------------------

set -o pipefail

# ------------------------------- defaults -----------------------------------
DURATION="${DURATION:-0}"                      # 0 = record until Ctrl+C
GPS_DEV="${GPS_DEV:-/dev/ttyACM0}"
NET_IFACE="${NET_IFACE:-enp0s31f6}"
LIDAR_IP="${LIDAR_IP:-10.77.77.193}"           # live-mode MID-360S address
LOCAL_IP="${LOCAL_IP:-10.77.77.5/24}"          # host address on that LAN
ROS_SETUP="${ROS_SETUP:-/opt/ros/melodic/setup.bash}"
LIVOX_PKG="${LIVOX_PKG:-lidar_web_bridge}"
LIVOX_LAUNCH="${LIVOX_LAUNCH:-livox_mid360s_live.launch}"
LIVOX_WS_SETUP="${LIVOX_WS_SETUP:-}"
TOPICS="${TOPICS:-/livox/lidar /livox/imu}"
GPS_ENABLED=1
LIDAR_ENABLED=1
LIDAR_ONLY=0
NO_LIDAR=0
FORCE=0
DRY_RUN=0
OUTPUT_DIR="${OUTPUT_DIR:-}"

RUNNING=1
GPS_PID=""
BAG_PID=""
DRIVER_PID=""
GPSD_PID=""
START_EPOCH=0

die()  { echo "[ERROR] $*" >&2; exit 1; }
warn() { echo "[WARN]  $*" >&2; }
log()  { printf '[%s] %s\n' "$(date '+%Y-%m-%d %H:%M:%S')" "$*" | tee -a "$LOG_FILE"; }

# Directory this script lives in, and the repo root above it.  Resolved before
# sudo/home questions so ROS_PACKAGE_PATH can point at <repo>/ros_pkg.
SCRIPT_PATH="$(readlink -f "${BASH_SOURCE[0]}" 2>/dev/null || echo "$0")"
REPO_ROOT="$(cd "$(dirname "$SCRIPT_PATH")/.." 2>/dev/null && pwd || true)"

usage() {
    cat <<'EOF'
record_sensors.sh -- continuous Livox MID-360S (+ optional u-blox GPS) recorder

  -d, --duration SEC   total recording length in seconds (default: 0 = until Ctrl+C)
      --lidar          Livox-only: record /livox/lidar AND /livox/imu, no GPS
      --no-gps         same sensor set as --lidar (kept for compatibility)
      --no-lidar       record only GPS
      --gps-dev DEV    GPS serial device (default: /dev/ttyACM0)
      --iface IF       ethernet interface to the LiDAR (default: enp0s31f6)
      --lidar-ip IP    LiDAR IP (default: 10.77.77.193)
      --local-ip CIDR  laptop IP on that interface (default: 10.77.77.5/24)
      --output-dir DIR session folder (default: ~/sensor_recording/<date>/recording_<HHMMSS>)
      --pkg NAME       ROS package that holds the LiDAR launch file
                       (default: lidar_web_bridge)
      --launch NAME    launch file (default: livox_mid360s_live.launch)
      --topics "..."   topics to bag (default: "/livox/lidar /livox/imu")
      --force          allow writing into an --output-dir that is not empty
      --dry-run        print the resolved configuration and exit
  -h, --help           this help

Everything recorded by one run lands in a single folder and one .bag file.
Press Ctrl+C to stop; rosbag is closed and finalised cleanly.
EOF
}

# --------------------------- argument parsing -------------------------------
while (( $# > 0 )); do
    case "$1" in
        -d|--duration)
            (( $# >= 2 )) || die "missing value for $1"; DURATION="$2"; shift 2 ;;
        --gps-dev)
            (( $# >= 2 )) || die "missing value for $1"; GPS_DEV="$2"; shift 2 ;;
        --iface)
            (( $# >= 2 )) || die "missing value for $1"; NET_IFACE="$2"; shift 2 ;;
        --lidar-ip)
            (( $# >= 2 )) || die "missing value for $1"; LIDAR_IP="$2"; shift 2 ;;
        --local-ip)
            (( $# >= 2 )) || die "missing value for $1"; LOCAL_IP="$2"; shift 2 ;;
        --output-dir)
            (( $# >= 2 )) || die "missing value for $1"; OUTPUT_DIR="$2"; shift 2 ;;
        --pkg)
            (( $# >= 2 )) || die "missing value for $1"; LIVOX_PKG="$2"; shift 2 ;;
        --launch)
            (( $# >= 2 )) || die "missing value for $1"; LIVOX_LAUNCH="$2"; shift 2 ;;
        --topics)
            (( $# >= 2 )) || die "missing value for $1"; TOPICS="$2"; shift 2 ;;
        --lidar)     LIDAR_ONLY=1; LIDAR_ENABLED=1; GPS_ENABLED=0; shift ;;
        --no-gps)    GPS_ENABLED=0; shift ;;
        --no-lidar)  LIDAR_ENABLED=0; NO_LIDAR=1; shift ;;
        --force)     FORCE=1; shift ;;
        --dry-run)   DRY_RUN=1; shift ;;
        -h|--help)   usage; exit 0 ;;
        *) die "unknown option '$1' (try --help)" ;;
    esac
done

# --lidar always wins over a later --no-gps: it is a single, explicit mode.
if (( LIDAR_ONLY )); then
    GPS_ENABLED=0
    LIDAR_ENABLED=1
fi
if (( LIDAR_ONLY && NO_LIDAR )); then
    die "--lidar and --no-lidar cannot be combined"
fi

[[ "$DURATION" =~ ^[0-9]+$ ]] || die "--duration must be a non-negative integer (got: '$DURATION')"
(( GPS_ENABLED == 1 || LIDAR_ENABLED == 1 )) || die "nothing to do: both --no-gps and --no-lidar were given"

# ---------------------- resolve the REAL user's home ------------------------
if [[ -n "${SUDO_USER:-}" && "${SUDO_USER}" != "root" ]]; then
    REAL_USER="$SUDO_USER"
    REAL_HOME="$(getent passwd "$SUDO_USER" | cut -d: -f6)"
else
    REAL_USER="${USER:-$(id -un)}"
    REAL_HOME="${HOME:-$(getent passwd "$REAL_USER" | cut -d: -f6)}"
fi
[[ -n "$REAL_HOME" && -d "$REAL_HOME" ]] || die "could not determine the target home directory"

# expand a leading ~ in --output-dir against the real home
OUTPUT_DIR="${OUTPUT_DIR/#\~/$REAL_HOME}"
SESSION_DATE="${SESSION_DATE:-$(date +%F)}"
# One folder per recording session (not per day), so a run never mixes with a
# previous run's bags or GPS files.
SESSION_STAMP="$(date +%Y%m%d_%H%M%S)"
SESSION_ID="$(date +%H%M%S)"
if [[ -n "$OUTPUT_DIR" ]]; then
    SESSION_DIR="$OUTPUT_DIR"
else
    SESSION_DIR="${REAL_HOME}/sensor_recording/${SESSION_DATE}/recording_${SESSION_ID}"
fi
GPS_DIR="${SESSION_DIR}/gps_data"
BAG_DIR="${SESSION_DIR}/lidar_data"
LOG_FILE="${SESSION_DIR}/recording_${SESSION_ID}.log"
MANIFEST="${SESSION_DIR}/recording_${SESSION_ID}.csv"
BAG_FILE="${BAG_DIR}/livox_${SESSION_STAMP}.bag"
GPS_FILE="${GPS_DIR}/gps_${SESSION_STAMP}.txt"
RUNTIME_CONFIG="${SESSION_DIR}/MID360s_config.json"

# The live launch reads its network config from this template; start_live.sh
# uses the same one, so the recorder and the live pipeline always agree.
CONFIG_TEMPLATE="${CONFIG_TEMPLATE:-${REPO_ROOT}/ros_pkg/lidar_web_bridge/config/livox_MID360s_live.json}"
[[ -n "$REPO_ROOT" ]] || die "cannot determine the repository root from $SCRIPT_PATH"

if [[ -z "$LIVOX_WS_SETUP" ]]; then
    for _ws in "$REAL_HOME/ws_livox" "$REAL_HOME/livox_ws" "$REAL_HOME/catkin_ws" "$REAL_HOME/ws_livox_backup"; do
        if [[ -f "$_ws/devel/setup.bash" ]]; then
            LIVOX_WS_SETUP="$_ws/devel/setup.bash"
            break
        fi
    done
    unset _ws
fi

read -r -a TOPIC_ARR <<< "$TOPICS"
(( ${#TOPIC_ARR[@]} > 0 )) || die "--topics must contain at least one topic"

DURATION_DESC="until Ctrl+C"
(( DURATION > 0 )) && DURATION_DESC="${DURATION} s"
GPS_DESC="enabled (${GPS_DEV})"
(( GPS_ENABLED )) || GPS_DESC="disabled (LiDAR/IMU only)"

if (( DRY_RUN == 1 )); then
    cat <<EOF
DRY RUN -- no hardware or ROS commands will be executed.

  mode             : $([ "$LIDAR_ONLY" = 1 ] && echo '--lidar (Livox LiDAR + IMU only)' || echo 'configured sensors')
  GPS              : ${GPS_DESC}
  LiDAR / IMU      : $( ((LIDAR_ENABLED)) && echo "enabled -> ${TOPICS}" || echo 'disabled')
  duration         : ${DURATION_DESC}
  interface        : ${NET_IFACE}
  laptop IP        : ${LOCAL_IP}
  LiDAR IP         : ${LIDAR_IP}          (live-mode MID-360S)
  ROS setup        : ${ROS_SETUP}
  Livox setup      : ${LIVOX_WS_SETUP:-<auto-detect>}
  Livox launch     : ${LIVOX_PKG}/${LIVOX_LAUNCH}
  config template  : ${CONFIG_TEMPLATE}
  runtime config   : ${RUNTIME_CONFIG}
  output folder    : ${SESSION_DIR}
    bag file       : ${BAG_FILE}   (one file, no splitting)
    gps file       : ${GPS_FILE}   (only if GPS enabled)
    log            : ${LOG_FILE}
    manifest       : ${MANIFEST}

$( ((LIDAR_ENABLED)) && echo "  bag command      : rosbag record -O ${BAG_FILE} ${TOPICS}" )
$( ((GPS_ENABLED)) && echo "  gps command      : gpspipe -r > ${GPS_FILE}" )
EOF
    exit 0
fi

# --------------------------- signal handling --------------------------------
# Ctrl+C only raises a flag; the main loop then runs the single shutdown path,
# which sends SIGINT to rosbag and waits for it to finalise the bag.
on_signal() {
    RUNNING=0
    echo
    echo "[INFO]  Stop requested -- closing the bag..." >&2
    true
}
trap on_signal INT TERM

stop_pid() {
    local pid="$1" label="$2" i
    [[ -n "$pid" ]] || return 0
    kill -0 "$pid" 2>/dev/null || return 0
    kill -INT "$pid" 2>/dev/null || true
    for i in $(seq 1 20); do
        kill -0 "$pid" 2>/dev/null || { log "$label stopped."; return 0; }
        sleep 0.5
    done
    kill -KILL "$pid" 2>/dev/null || true
    log "$label did not exit cleanly -- force-stopped."
}

STEP=0
TOTAL_STEPS=1                                   # environment / tools / storage
(( GPS_ENABLED   )) && TOTAL_STEPS=$((TOTAL_STEPS + 2))   # GPS device + gpsd/NMEA
(( LIDAR_ENABLED )) && TOTAL_STEPS=$((TOTAL_STEPS + 5))   # ROS env + net + ping + driver + topics

step() {
    STEP=$(( STEP + 1 ))
    printf '\n' | tee -a "$LOG_FILE" >/dev/null
    printf '[%s] ===== STEP %d/%d: %s =====\n' \
        "$(date '+%H:%M:%S')" "$STEP" "$TOTAL_STEPS" "$*" | tee -a "$LOG_FILE"
}
ok()   { log "    [OK]   $*"; }
info() { log "    [....] $*"; }

# ------------------------------ preflight -----------------------------------
(( EUID == 0 )) || die "please run with sudo (IP/GPSD setup needs root): sudo bash $0"

if [[ -e "$SESSION_DIR" ]] && [[ -n "$(find "$SESSION_DIR" -mindepth 1 -maxdepth 1 -print -quit 2>/dev/null)" ]]; then
    (( FORCE )) || die "output folder already exists and is not empty: $SESSION_DIR
       use a different --output-dir, or --force to add this recording to it"
fi

mkdir -p "$GPS_DIR" "$BAG_DIR" || die "cannot create $SESSION_DIR"
printf 'started,ended,duration_s,gps_file,gps_bytes,gps_lines,bag_file,bag_bytes\n' > "$MANIFEST"
: > "$LOG_FILE"

log "=== recording session started (user: $REAL_USER, duration: ${DURATION_DESC}) ==="
log "sensors: LiDAR/IMU=$([ "$LIDAR_ENABLED" = 1 ] && echo "$TOPICS" || echo off)  GPS=${GPS_DESC}"

# --- STEP: environment / required tools ---
step "Checking environment and required tools"
for cmd in date ip ping timeout stdbuf awk stat wc find df tee du; do
    command -v "$cmd" >/dev/null 2>&1 || die "required command not found: $cmd"
done
ok "running as root (sudo) for IP/GPSD setup"
ok "session folder ready: $SESSION_DIR"
ok "target user: $REAL_USER (home: $REAL_HOME)"

free_bytes="$(df -PB1 "$SESSION_DIR" | awk 'NR==2{print $4}')"
info "free storage: $(( free_bytes / 1024 / 1024 )) MB"
(( free_bytes > 600 * 1024 * 1024 )) || warn "less than 600 MB free -- a 10-minute LiDAR session used ~1.7 GB previously"

# --- STEP: ROS environment MUST be sourced before looking for roslaunch ---
# sudo replaces PATH with secure_path, which does not contain /opt/ros/melodic/bin.
if (( LIDAR_ENABLED )); then
    step "Loading ROS Melodic + Livox workspace environment"
    [[ -f "$ROS_SETUP" ]]     || die "ROS setup not found: $ROS_SETUP"
    [[ -f "$LIVOX_WS_SETUP" ]] || die "Livox workspace setup not found: ${LIVOX_WS_SETUP:-<none>} (set LIVOX_WS_SETUP)"

    # shellcheck disable=SC1090
    source "$ROS_SETUP"
    # shellcheck disable=SC1090
    source "$LIVOX_WS_SETUP"

    # The ROS/workspace setup scripts rebuild ROS_PACKAGE_PATH, so add our
    # repo's ros_pkg (which holds lidar_web_bridge/launch) *after* sourcing.
    export ROS_PACKAGE_PATH="${REPO_ROOT}/ros_pkg:${ROS_PACKAGE_PATH:-}"

    for cmd in roslaunch rosbag rostopic rospack; do
        command -v "$cmd" >/dev/null 2>&1 || die "$cmd not found after sourcing $ROS_SETUP"
        ok "$cmd found at $(command -v "$cmd")"
    done
    rospack find "$LIVOX_PKG" >/dev/null 2>&1 || die "package '$LIVOX_PKG' not found (ROS_PACKAGE_PATH=${ROS_PACKAGE_PATH})"
    ok "ROS workspace: $LIVOX_WS_SETUP"
    ok "launch: $LIVOX_PKG/$LIVOX_LAUNCH"

    # Rviz/X11 when launched through sudo from a desktop session.
    export DISPLAY="${DISPLAY:-:0}"
    export XAUTHORITY="${XAUTHORITY:-${REAL_HOME}/.Xauthority}"

    # Resolve __LIDAR_IP__ / __HOST_IP__ like start_live.sh, so the driver
    # connects on the live-mode network instead of the placeholder template.
    if [[ -f "$CONFIG_TEMPLATE" ]]; then
        sed -e "s/__LIDAR_IP__/${LIDAR_IP}/g" \
            -e "s/__HOST_IP__/${LOCAL_IP%/*}/g" \
            "$CONFIG_TEMPLATE" > "$RUNTIME_CONFIG" \
            || die "cannot write runtime Livox config: $RUNTIME_CONFIG"
        ok "wrote runtime Livox config: $RUNTIME_CONFIG (lidar ${LIDAR_IP}, host ${LOCAL_IP%/*})"
    else
        warn "config template not found: $CONFIG_TEMPLATE"
        warn "using the launch file's own defaults for the driver network config"
        RUNTIME_CONFIG=""
    fi
fi

# --- STEP: GPS device (skipped entirely in --lidar / --no-gps mode) ---
if (( GPS_ENABLED )); then
    step "Looking for u-blox GPS receiver"
    for cmd in gpsd gpspipe systemctl; do
        command -v "$cmd" >/dev/null 2>&1 || die "required command not found: $cmd"
    done
    info "waiting for $GPS_DEV ..."
    for i in $(seq 1 10); do
        (( RUNNING )) || break
        [[ -e "$GPS_DEV" ]] && break
        sleep 1
    done
    [[ -e "$GPS_DEV" ]] || die "GPS device $GPS_DEV not found (check the USB cable, or use --lidar)"
    ok "GPS device found: $GPS_DEV"
fi

# --- STEP: network ---
if (( LIDAR_ENABLED )); then
    step "Configuring ethernet for the Livox MID-360S"

    # NetworkManager manages this port with its default DHCP profile.  It can
    # deactivate the link or flush a manually added address while the driver is
    # starting, and the SDK's broadcast discovery then fails with ENETUNREACH
    # ("Detection lidars failed, Send to lidar failed") even though ping worked
    # a moment earlier.  Same guard as scripts/start_live.sh.
    if command -v nmcli >/dev/null 2>&1; then
        if nmcli device set "$NET_IFACE" managed no >/dev/null 2>&1; then
            ok "NetworkManager no longer manages $NET_IFACE (undo: sudo nmcli device set $NET_IFACE managed yes)"
        else
            info "could not unmanage $NET_IFACE via nmcli (continuing)"
        fi
    fi

    ip link set "$NET_IFACE" up             || die "cannot bring up $NET_IFACE"
    # replace, not flush/add: keep the link usable and make NM re-adding a
    # DHCP address harmless.
    ip addr replace "$LOCAL_IP" dev "$NET_IFACE" || die "cannot set $LOCAL_IP on $NET_IFACE"

    host_is_set() {
        ip -o -4 addr show dev "$NET_IFACE" 2>/dev/null \
            | awk '{print $4}' | grep -qx "${LOCAL_IP%/*}/.*"
    }
    host_is_set || die "IP $LOCAL_IP is not on $NET_IFACE"
    sleep 1
    host_is_set || die "$NET_IFACE lost ${LOCAL_IP%/*} right after configuration (NetworkManager still managing it?)"
    addr_line="$(ip -br addr show dev "$NET_IFACE" 2>/dev/null)"
    ok "interface UP: $addr_line"
    ok "laptop IP set to $LOCAL_IP on $NET_IFACE (still present after 1s)"

    step "Checking LiDAR link ($LIDAR_IP)"
    ping_ok=0
    for i in $(seq 1 5); do
        (( RUNNING )) || break
        info "ping attempt $i/5 ..."
        if ping -c 1 -W 1 -I "$NET_IFACE" "$LIDAR_IP" >/dev/null 2>&1; then ping_ok=1; break; fi
        sleep 1
    done
    (( ping_ok == 1 )) || die "cannot ping LiDAR at $LIDAR_IP on $NET_IFACE (check Ethernet/cable/IP)"
    ping_detail="$(ping -c 4 -W 1 -I "$NET_IFACE" "$LIDAR_IP" 2>&1)"
    ok "LiDAR CONNECTED at $LIDAR_IP -- $(echo "$ping_detail" | grep -o 'time=[0-9.]* ms' | tail -1)"
    ok "ping summary: $(echo "$ping_detail" | grep 'packet loss')"

    # Reproduce the SDK discovery broadcast so a broken route is reported here
    # with the real errno instead of showing up as an empty bag later.
    if command -v python3 >/dev/null 2>&1; then
        if ! python3 - "${LOCAL_IP%/*}" <<'PY'
import errno, socket, sys
host = sys.argv[1]
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
try:
    sock.bind((host, 0))
    sock.sendto(b"livox-discovery-test", ("255.255.255.255", 56000))
except OSError as exc:
    sys.stderr.write("discovery broadcast from %s failed: %s (%s)\n"
                     % (host, errno.errorcode.get(exc.errno, exc.errno), exc))
    sys.exit(1)
PY
        then
            die "cannot send the LiDAR discovery broadcast; the driver would never see the sensor"
        fi
        ok "discovery broadcast from ${LOCAL_IP%/*} works"
    fi
fi

# --- STEP: gpsd + live NMEA check ---
if (( GPS_ENABLED )); then
    step "Starting gpsd and checking live GPS data"
    systemctl stop gpsd gpsd.socket >/dev/null 2>&1 || true
    gpsd -N -n "$GPS_DEV" &
    GPSD_PID=$!
    sleep 1
    kill -0 "$GPSD_PID" 2>/dev/null || die "gpsd failed to start on $GPS_DEV"
    ok "gpsd started on $GPS_DEV (pid $GPSD_PID)"
    nmea="$(timeout 5 gpspipe -r -n 1 2>/dev/null | head -n 1)"
    if [[ -n "$nmea" ]]; then
        ok "GPS CONNECTED -- receiving NMEA: ${nmea:0:64}"
    else
        warn "no NMEA sentence in 5 s -- keep the antenna outdoors; recording will continue"
    fi
fi

# --- STEP: Livox driver ---
if (( LIDAR_ENABLED )); then
    step "Launching Livox driver (${LIVOX_PKG}/${LIVOX_LAUNCH})"
    if [[ -n "$RUNTIME_CONFIG" ]]; then
        roslaunch "$LIVOX_PKG" "$LIVOX_LAUNCH" \
            user_config_path:="$RUNTIME_CONFIG" >>"$LOG_FILE" 2>&1 &
    else
        roslaunch "$LIVOX_PKG" "$LIVOX_LAUNCH" >>"$LOG_FILE" 2>&1 &
    fi
    DRIVER_PID=$!
    info "waiting for the driver to come up ..."
    sleep 3
    if kill -0 "$DRIVER_PID" 2>/dev/null; then
        ok "Livox driver running (roslaunch pid $DRIVER_PID)"
    else
        warn "roslaunch exited early -- check $LOG_FILE; will still try to record"
    fi

    step "Verifying LiDAR / IMU topics and message rates"
    topics_ok=0
    for i in $(seq 1 30); do
        (( RUNNING )) || break
        topic_list="$(rostopic list 2>/dev/null)"
        missing=0
        for t in "${TOPIC_ARR[@]}"; do
            echo "$topic_list" | grep -qx "$t" || missing=1
        done
        if (( missing == 0 )); then topics_ok=1; break; fi
        (( i % 5 == 0 )) && info "still waiting for topics ... (${i}s)"
        sleep 1
    done
    if (( topics_ok == 0 )); then
        warn "no /livox/lidar or /livox/imu after 30 s -- the driver did not connect"
        warn "check $LOG_FILE for 'Detection lidars failed' / 'Send to lidar failed'"
        stop_pid "$DRIVER_PID" "roslaunch (Livox driver)"
        die "refusing to record an empty bag (sensor not publishing)"
    else
        ok "topics available: ${TOPICS}"
    fi
    for t in "${TOPIC_ARR[@]}"; do
        # Topic registration is not proof of data: wait for one real message.
        if timeout 6 rostopic echo -n 1 "$t" >/dev/null 2>&1; then
            ok "receiving data on $t"
        else
            warn "no message received on $t within 6 s"
            stop_pid "$DRIVER_PID" "roslaunch (Livox driver)"
            die "refusing to record an empty bag ($t is silent)"
        fi
    done
    for t in "${TOPIC_ARR[@]}"; do
        rate=""
        if command -v script >/dev/null 2>&1; then
            rate="$(timeout 6 script -qec "rostopic hz $t" /dev/null 2>/dev/null \
                    | tr '\r' '\n' | grep -o 'average rate: [0-9.]*' | tail -1)"
        fi
        if [[ -n "$rate" ]]; then
            ok "$t -> $rate Hz"
        else
            info "rate check inconclusive for $t (verify with: rostopic hz $t)"
        fi
    done
fi

(( RUNNING )) || { log "Stopped during setup."; exit 0; }

log "Recording one continuous session into $SESSION_DIR"
log "Duration: ${DURATION_DESC}. Press Ctrl+C to stop."

# --------------------------- start the recorders ----------------------------
# ONE rosbag process, ONE output file.  No --split anywhere.
if (( LIDAR_ENABLED )); then
    log "Starting rosbag (single file, no splitting): $BAG_FILE"
    info "topics: ${TOPICS}"
    rosbag record -O "$BAG_FILE" "${TOPIC_ARR[@]}" >>"$LOG_FILE" 2>&1 &
    BAG_PID=$!
    sleep 2
    if kill -0 "$BAG_PID" 2>/dev/null; then
        ok "rosbag recording (pid $BAG_PID)"
    else
        warn "rosbag record exited immediately -- see $LOG_FILE"
        BAG_PID=""
        RUNNING=0
    fi
fi

# GPS: one gpspipe process for the whole session, one file.
if (( GPS_ENABLED )); then
    log "Starting GPS recording: $GPS_FILE"
    stdbuf -oL -eL gpspipe -r >"$GPS_FILE" 2>>"$LOG_FILE" &
    GPS_PID=$!
    sleep 1
    if kill -0 "$GPS_PID" 2>/dev/null; then
        ok "gpspipe recording (pid $GPS_PID)"
    else
        warn "gpspipe exited immediately -- see $LOG_FILE"
        GPS_PID=""
    fi
fi

# --------------------------- recording loop ---------------------------------
# Sleep in short slices so a finite --duration and Ctrl+C are both responsive.
START_EPOCH=$(date +%s)
while (( RUNNING )); do
    now="$(date +%s)"
    elapsed=$(( now - START_EPOCH ))

    if (( DURATION > 0 && elapsed >= DURATION )); then
        log "Requested duration (${DURATION}s) reached."
        break
    fi

    if (( LIDAR_ENABLED )) && [[ -n "$BAG_PID" ]] && ! kill -0 "$BAG_PID" 2>/dev/null; then
        warn "rosbag record stopped unexpectedly -- see $LOG_FILE"
        BAG_PID=""
        RUNNING=0
        break
    fi
    if (( GPS_ENABLED )) && [[ -n "$GPS_PID" ]] && ! kill -0 "$GPS_PID" 2>/dev/null; then
        warn "gpspipe stopped unexpectedly -- see $LOG_FILE"
        GPS_PID=""
    fi

    if (( DURATION > 0 )); then
        remaining=$(( DURATION - elapsed ))
        (( remaining > 5 )) && remaining=5
        sleep "$remaining"
    else
        sleep 1
    fi
done

(( RUNNING )) || log "Stop requested."

# ------------------------------- shutdown -----------------------------------
trap - INT TERM
log "Stopping recorders and finalising the bag..."

# SIGINT lets rosbag close the current chunk and rename <name>.bag.active.
stop_pid "$BAG_PID" "rosbag"
stop_pid "$GPS_PID" "gpspipe"

# Should rosbag have been force-killed, recover the .active file so it is still
# a usable bag at the expected path.
if (( LIDAR_ENABLED )) && [[ ! -f "$BAG_FILE" && -f "${BAG_FILE}.active" ]]; then
    mv "${BAG_FILE}.active" "$BAG_FILE"
    warn "recovered ${BAG_FILE} from a .active file (rosbag was force-stopped)"
fi

stop_pid "$DRIVER_PID" "roslaunch (Livox driver)"
stop_pid "$GPSD_PID"   "gpsd"

END_EPOCH="$(date +%s)"
SESSION_SECONDS=$(( END_EPOCH - START_EPOCH ))

bag_bytes=0; bag_path="-"
if (( LIDAR_ENABLED )) && [[ -f "$BAG_FILE" ]]; then
    bag_path="$BAG_FILE"
    bag_bytes="$(stat -c %s "$BAG_FILE" 2>/dev/null || echo 0)"
    (( bag_bytes > 0 )) || warn "bag file is empty -- check ${TOPICS} and $LOG_FILE"
fi
gps_bytes=0; gps_lines=0; gps_path="-"
if (( GPS_ENABLED )) && [[ -f "$GPS_FILE" ]]; then
    gps_path="$GPS_FILE"
    gps_bytes="$(stat -c %s "$GPS_FILE" 2>/dev/null || echo 0)"
    gps_lines="$(wc -l < "$GPS_FILE" 2>/dev/null || echo 0)"
fi

printf '%s,%s,%s,%s,%s,%s,%s,%s\n' \
    "$START_EPOCH" "$END_EPOCH" "$SESSION_SECONDS" \
    "$gps_path" "$gps_bytes" "$gps_lines" "$bag_path" "$bag_bytes" >> "$MANIFEST"

leftovers="$(find "$SESSION_DIR" -type f -name '*.active' | wc -l)"

echo
echo "==================== recording summary ===================="
echo " sensors     : LiDAR/IMU=$([ "$LIDAR_ENABLED" = 1 ] && echo "$TOPICS" || echo off)  GPS=${GPS_DESC}"
echo " duration    : ${SESSION_SECONDS}s"
echo " output      : $SESSION_DIR"
if (( LIDAR_ENABLED )); then
    echo " bag file    : $BAG_FILE  (${bag_bytes} B, single file, no split)"
fi
if (( GPS_ENABLED )); then
    echo " gps file    : $GPS_FILE  (${gps_lines} lines / ${gps_bytes} B)"
fi
echo " manifest    : $MANIFEST"
echo " log         : $LOG_FILE"
(( leftovers > 0 )) && echo " NOTE: ${leftovers} unfinished .bag.active file(s) found"
echo "==========================================================="
log "=== session finished: ${SESSION_SECONDS}s, bag=${bag_bytes} B, gps=${gps_lines} lines ==="
exit 0
