#!/usr/bin/env bash
# Read-only health check for the LiDAR / GPS / SLAM / recording pipeline.
#
# Performs the checks documented in commands.md and prints a summary:
#   - LiDAR network link, driver/node, IP reachability
#   - GPS receiver, gpsd, fix quality, SBAS PRN/system and whether
#     SBAS/DGPS corrections are applied (fix_quality == 2)
#   - ROS master, topics, message types and publishing rates
#   - UTC sanity of the /livox/lidar and /livox/imu header timestamps
#   - FAST-LIO2 workspace, node, mat_pre.txt state rate, /api/status
#   - newest or active recording session (chunks, drops, lag, GPS files)
#   - system health: disk, memory, temperature, Nano power mode
#
# Nothing is started, stopped or modified.  It is fully standalone: run it in
# any terminal, with or without start_record.sh / start_all.sh in parallel.
# Live ROS topics and their header UTC timestamps are queried directly via
# rostopic; GPS/SBAS is read directly from gpsd.  When a recording is active
# its session folder is inspected too.
#
# Usage:
#   ./scripts/check_health.sh
#   ./scripts/check_health.sh --session DIR
#   ./scripts/check_health.sh --rate-seconds 6
#
# Exit status: 0 = no failures (warnings allowed), 1 = at least one failure.
set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE" || exit 2

SESSION_ARG=""
RATE_SECONDS=6
while [ $# -gt 0 ]; do
  case "$1" in
    --session) SESSION_ARG="${2:-}"; shift 2 ;;
    --session=*) SESSION_ARG="${1#*=}"; shift ;;
    --rate-seconds) RATE_SECONDS="${2:-6}"; shift 2 ;;
    --rate-seconds=*) RATE_SECONDS="${1#*=}"; shift ;;
    -h|--help) sed -n '2,23p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "check_health: unknown option: $1 (try --help)" >&2; exit 2 ;;
  esac
done
case "$RATE_SECONDS" in
  ''|*[!0-9]*) echo "check_health: --rate-seconds must be an integer" >&2; exit 2 ;;
esac
[ "$RATE_SECONDS" -ge 2 ] || RATE_SECONDS=2
[ "$RATE_SECONDS" -le 15 ] || RATE_SECONDS=15

TMP="$(mktemp -d "${TMPDIR:-/tmp}/check_health.XXXXXX")" || exit 2
trap 'rm -rf "$TMP"' EXIT

FAILS=0
WARNS=0
SUMMARY=()

pass() { FAILS=$((FAILS + 0)); SUMMARY+=("PASS|$*"); printf '  [PASS] %s\n' "$*"; }
warn() { WARNS=$((WARNS + 1)); SUMMARY+=("WARN|$*"); printf '  [WARN] %s\n' "$*"; }
fail() { FAILS=$((FAILS + 1)); SUMMARY+=("FAIL|$*"); printf '  [FAIL] %s\n' "$*"; }
info() { SUMMARY+=("INFO|$*"); printf '  [INFO] %s\n' "$*"; }
section() { printf '\n== %s ==\n' "$*"; }

# Python 3 helper (stdlib only; used for gpsd/CSV/JSON parsing).
PY3=""
for cand in "$(type lidar_python3 >/dev/null 2>&1 && lidar_python3 2>/dev/null || true)" \
            /usr/bin/python3 "$(command -v python3 2>/dev/null || true)"; do
  [ -n "$cand" ] && command -v "$cand" >/dev/null 2>&1 && { PY3="$cand"; break; }
done
[ -n "$PY3" ] || PY3="python3"

# ROS Melodic is Python 2: strip Python 3 site-packages from PYTHONPATH.
# shellcheck source=scripts/ros_py2_env.sh
[ -f "$HERE/scripts/ros_py2_env.sh" ] && source "$HERE/scripts/ros_py2_env.sh" && ros_py2_sanitize
case "$(uname -m 2>/dev/null)" in
  aarch64|arm64) export OPENBLAS_CORETYPE="${OPENBLAS_CORETYPE:-ARMV8}" ;;
esac
# Machine profile / environment (sets FASTLIO_WS, LIVOX_* on the Nano).
if [ -f "$HERE/scripts/machine_profile.sh" ]; then
  # shellcheck source=scripts/machine_profile.sh
  source "$HERE/scripts/machine_profile.sh"
  machine_profile_apply "$HERE" "${LIDAR_PROFILE:-auto}" >/dev/null 2>&1 || true
fi
if [ -f "$HERE/scripts/lidar_env.sh" ]; then
  # shellcheck source=scripts/lidar_env.sh
  source "$HERE/scripts/lidar_env.sh"
  lidar_env_load >/dev/null 2>&1 || true
fi
if [ -f /opt/ros/melodic/setup.bash ]; then
  _CH_ARGS=("$@")
  set --
  # ROS's setup scripts read unset variables; they are not nounset-safe.
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/melodic/setup.bash
  set -u
  set -- "${_CH_ARGS[@]}"
  unset _CH_ARGS
fi
# shellcheck source=scripts/fastlio2_ws.sh
[ -f "$HERE/scripts/fastlio2_ws.sh" ] && source "$HERE/scripts/fastlio2_ws.sh"

printf 'check_health: %s  (%s)\n' "$(date -u '+%Y-%m-%dT%H:%M:%SZ')" "$(hostname 2>/dev/null || echo host)"

# ---------------------------------------------------------------------------
section "1. LiDAR connection"
# ---------------------------------------------------------------------------
LIDAR_IP="${LIVOX_IP:-10.77.77.193}"
HOST_CIDR="${LIVOX_HOST_CIDR:-10.77.77.5/24}"
HOST_IP="${HOST_CIDR%/*}"
IFACE="${LIVOX_IFACE:-}"

if [ -z "$IFACE" ]; then
  IFACE="$(ip -o -4 addr show 2>/dev/null | awk -v ip="$HOST_IP" '$4 ~ "^"ip"/" {print $2; exit}')"
fi
if [ -z "$IFACE" ]; then
  for _cand in eth0 enp0s31f6; do
    if ip link show "$_cand" >/dev/null 2>&1; then IFACE="$_cand"; break; fi
  done
  unset _cand
fi
if [ -z "$IFACE" ]; then
  IFACE="$(ip -o route get "$LIDAR_IP" 2>/dev/null | sed -n 's/.* dev \([^ ]*\).*/\1/p' | head -n1)"
fi
info "LiDAR $LIDAR_IP, host $HOST_CIDR, interface ${IFACE:-<none found>}"

if [ -n "$IFACE" ] && ip link show "$IFACE" >/dev/null 2>&1; then
  _state="$(ip -br link show "$IFACE" 2>/dev/null | awk '{print toupper($2)}')"
  _addrs="$(ip -4 -o addr show dev "$IFACE" 2>/dev/null | awk '{print $4}' | tr '\n' ' ')"
  if printf '%s' "$_addrs" | grep -qF "$HOST_IP/"; then
    pass "interface $IFACE is ${_state} with $HOST_CIDR (addresses: ${_addrs% })"
  else
    fail "interface $IFACE lacks host address $HOST_CIDR (addresses: ${_addrs:-none}, state ${_state:-?})"
  fi
  if timeout 3 ping -I "$IFACE" -c 2 -W 1 "$LIDAR_IP" >"$TMP/ping.txt" 2>&1; then
    _rtt="$(sed -n 's/.*time=\([0-9.]*\) ms.*/\1/p' "$TMP/ping.txt" | tail -n1)"
    pass "ping $LIDAR_IP via $IFACE succeeded${_rtt:+ (${_rtt} ms)}"
  else
    fail "ping $LIDAR_IP via $IFACE failed (sensor off, cable, wrong IP, or interface down)"
  fi
  _nm="$(command -v nmcli >/dev/null 2>&1 && nmcli -t -f DEVICE,STATE,CONNECTION device 2>/dev/null | awk -F: -v d="$IFACE" '$1 == d {print $2 "/" $3}' || true)"
  [ -n "$_nm" ] && info "NetworkManager: $IFACE $_nm"
  unset _state _addrs _rtt _nm
else
  fail "LiDAR interface not found (expected ${LIVOX_IFACE:-eth0 on Nano / enp0s31f6 on laptop})"
fi

_drv_procs="$(pgrep -af 'livox_ros_driver|livox_lidar|roslaunch.*livox|start_live\.sh' 2>/dev/null | grep -v 'check_health' || true)"
if [ -n "$_drv_procs" ]; then
  info "Livox driver/roslaunch process: $(printf '%s' "$_drv_procs" | head -n1)"
fi
unset _drv_procs

# ---------------------------------------------------------------------------
section "2. GPS (gpsd, fix, SBAS)"
# ---------------------------------------------------------------------------
GPS_DEV="$(ls -1 /dev/ttyACM* /dev/ttyUSB* /dev/ttyTHS* 2>/dev/null | tr '\n' ' ')"
if [ -n "$GPS_DEV" ]; then
  pass "GPS serial device present: ${GPS_DEV% }"
elif pgrep -x gpsd >/dev/null 2>&1; then
  info "no /dev/ttyACM*, /dev/ttyUSB* or /dev/ttyTHS* node visible (gpsd is already running)"
else
  warn "no GPS receiver serial device found"
fi
if pgrep -x gpsd >/dev/null 2>&1; then
  pass "gpsd process running"
else
  fail "gpsd is not running (start: sudo gpsd -N -n /dev/ttyACM0)"
fi
if timeout 1 bash -c 'cat < /dev/null > /dev/tcp/127.0.0.1/2947' >/dev/null 2>&1; then
  pass "gpsd is listening on 127.0.0.1:2947"
  GPSD_UP=1
else
  fail "gpsd port 2947 is not listening"
  GPSD_UP=0
fi

if [ "$GPSD_UP" = "1" ]; then
  "$PY3" - 127.0.0.1 2947 >"$TMP/gpsd.txt" 2>"$TMP/gpsd.err" <<'PY'
import json, socket, sys, time
host, port = sys.argv[1], int(sys.argv[2])
sky = tpv = None
gga_quality = None
devices = []
try:
    s = socket.create_connection((host, port), timeout=3)
except OSError as exc:
    print("CONNECTED=0"); print("ERROR=%s" % exc); sys.exit(0)
s.sendall(b'?WATCH={"enable":true,"json":true,"nmea":true};\n?DEVICES;\n')
s.settimeout(0.4)
buf = b""
end = time.time() + 3.0
while time.time() < end:
    try:
        chunk = s.recv(65536)
        if not chunk:
            break
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            line = line.decode("utf-8", "replace").strip()
            if not line:
                continue
            nmea = None
            if line.startswith("{"):
                try:
                    d = json.loads(line)
                except ValueError:
                    continue
                cls = d.get("class")
                if cls == "SKY" and d.get("satellites") is not None:
                    sky = d
                elif cls == "TPV":
                    tpv = d
                elif cls == "DEVICES":
                    devices = [x.get("path") for x in (d.get("devices") or []) if x.get("path")]
                elif cls == "NMEA":
                    nmea = d.get("nmea")
            elif line.startswith("$"):
                nmea = line
            if nmea and "GGA" in nmea:
                p = nmea.split(",")
                if len(p) > 6:
                    gga_quality = p[6].strip()
    except socket.timeout:
        continue
s.close()
if gga_quality is None and tpv is not None:
    m = tpv.get("mode")
    gga_quality = {2: "1", 3: "2"}.get(m) if m in (2, 3) else "0"
sats = (sky or {}).get("satellites") or []
sbas = []
for sat in sats:
    prn = sat.get("PRN")
    if prn is None:
        continue
    if (sat.get("gnssid") == 1) or (120 <= int(prn) <= 158):
        try:
            ss = float(sat.get("ss") or 0)
        except (TypeError, ValueError):
            ss = 0.0
        if ss > 0:
            sbas.append((int(prn), sat))
NAMES = {127: "GAGAN", 128: "GAGAN", 132: "GAGAN", 129: "MSAS", 137: "MSAS",
         120: "EGNOS", 123: "EGNOS", 124: "EGNOS", 126: "EGNOS", 136: "EGNOS",
         131: "WAAS", 133: "WAAS", 135: "WAAS", 138: "WAAS",
         125: "SDCM", 140: "SDCM", 141: "SDCM"}
def p(k, v):
    print("%s=%s" % (k, "" if v is None else v))

p("CONNECTED", 1)
p("DEVICES", ",".join(devices) or "none")
p("MODE", (tpv or {}).get("mode"))
p("LAT", (tpv or {}).get("lat"))
p("LON", (tpv or {}).get("lon"))
p("ALT", (tpv or {}).get("alt"))
p("QUALITY", gga_quality)
p("SATS_VIEW", len(sats))
p("SATS_USED", sum(1 for x in sats if x.get("used")))
p("HDOP", (sky or {}).get("hdop"))
p("VDOP", (sky or {}).get("vdop"))
sbas_sorted = sorted(sbas, key=lambda x: float(x[1].get("ss") or 0), reverse=True)
p("SBAS_DETECTED", "; ".join(
    "%s detected PRN %d (%d dB-Hz%s)" % (
        NAMES.get(prn, "SBAS"), prn, int(float(sat.get("ss") or 0)),
        ", used" if sat.get("used") else "")
    for prn, sat in sbas_sorted) or "none")
PY
  gv() { sed -n "s/^$1=//p" "$TMP/gpsd.txt" | head -n1; }
  if [ "$(gv CONNECTED)" != "1" ]; then
    fail "cannot read gpsd stream: $(gv ERROR)"
  else
    _mode="$(gv MODE)"; _qual="$(gv QUALITY)"; _lat="$(gv LAT)"; _lon="$(gv LON)"; _alt="$(gv ALT)"
    _sused="$(gv SATS_USED)"; _sview="$(gv SATS_VIEW)"; _hdop="$(gv HDOP)"; _vdop="$(gv VDOP)"
    _sbas="$(gv SBAS_DETECTED)"
    case "$_mode" in 3) _modet="3D";; 2) _modet="2D";; 0|1) _modet="no fix";; *) _modet="${_mode:-?}";; esac
    case "$_qual" in
      2) _qualt="quality 2"; _qok=2 ;;
      1) _qualt="quality 1"; _qok=1 ;;
      0) _qualt="quality 0"; _qok=0 ;;
      4|5) _qualt="quality $_qual"; _qok=2 ;;
      '') _qualt="no GGA quality"; _qok=-1 ;;
      *) _qualt="quality $_qual"; _qok=-1 ;;
    esac
    if [ -n "$_sbas" ] && [ "$_sbas" != "none" ]; then _hasbas=1; else _hasbas=0; fi
    case "$_qok" in
      2) if [ "$_hasbas" = "1" ]; then _sbtxt="SBAS corrections APPLIED: $_sbas"
         else _sbtxt="SBAS corrections APPLIED (no SBAS satellite reported)"; fi ;;
      1) if [ "$_hasbas" = "1" ]; then _sbtxt="corrections NOT applied (GPS only): $_sbas"
         else _sbtxt="corrections NOT applied (GPS only; no SBAS satellite detected)"; fi ;;
      0) if [ "$_hasbas" = "1" ]; then _sbtxt="NO FIX; corrections not applied; $_sbas"
         else _sbtxt="NO FIX; no SBAS satellite detected; corrections not applied"; fi ;;
      *) if [ "$_hasbas" = "1" ]; then _sbtxt="corrections NOT verified: $_sbas"
         else _sbtxt="corrections NOT verified; no SBAS satellite detected"; fi ;;
    esac
    _gtxt="fix $_modet, $_qualt, sats $_sused/$_sview used, HDOP $_hdop VDOP $_vdop, $_sbtxt"
    if [ -n "$_lat" ] && [ -n "$_lon" ]; then _gtxt="$_gtxt, lat $_lat lon $_lon alt ${_alt}m"; fi
    if [ -z "$_mode" ] && [ -z "$_qual" ]; then
      fail "GPS: gpsd connected but no TPV/GGA data yet (receiver silent, antenna/cold start or wrong serial port)"
    elif [ "$_qok" = "2" ] && [ "$_mode" = "3" ]; then
      pass "GPS: $_gtxt"
    elif [ "$_qok" = "1" ] && [ "$_mode" = "3" ]; then
      warn "GPS: $_gtxt"
    elif [ "$_qok" = "0" ] || [ "$_mode" = "0" ] || [ "$_mode" = "1" ] || [ -z "$_mode" ]; then
      fail "GPS: $_gtxt (no usable fix yet; check antenna / sky view / cold start)"
      info "GPS: latest receiver stream: $_gtxt"
    else
      warn "GPS: $_gtxt"
    fi
    unset _mode _qual _lat _lon _alt _sused _sview _hdop _vdop _sbas _modet _qualt _qok _gtxt _hasbas _sbtxt
  fi
  unset -f gv 2>/dev/null || true
fi

# Session GPS files (latest/active recording)
SESS_ROOT="${RECORD_SESSION_ROOT:-$HOME/sayooj/sensor_recording}"
if [ -n "$SESSION_ARG" ]; then
  SESSION_DIR="$SESSION_ARG"
elif [ -d "$SESS_ROOT" ]; then
  SESSION_DIR="$(ls -dt "$SESS_ROOT"/*/* 2>/dev/null | head -n1 || true)"
else
  SESSION_DIR=""
fi
ACTIVE_SESSION="$(pgrep -af 'record_session\.py' 2>/dev/null | sed -n 's/.*_session_dir:=\([^ ]*\).*/\1/p' | head -n1 || true)"
if [ -n "$ACTIVE_SESSION" ]; then SESSION_DIR="$ACTIVE_SESSION"; fi
[ -n "${SESSION_DIR:-}" ] && [ ! -d "$SESSION_DIR" ] && SESSION_DIR=""

if [ -n "${SESSION_DIR:-}" ] && [ -f "$SESSION_DIR/gps.csv" ]; then
  _gps_rows="$(awk 'END{print (NR > 1 ? NR - 1 : 0)}' "$SESSION_DIR/gps.csv" 2>/dev/null)"
  if [ "${_gps_rows:-0}" -gt 0 ]; then
    "$PY3" - "$SESSION_DIR/gps.csv" >"$TMP/sessgps.txt" <<'PY'
import csv, sys
rows = []
try:
    with open(sys.argv[1], newline="") as f:
        for r in csv.DictReader(f):
            try:
                q = int(r.get("fix_quality") or 0)
            except (TypeError, ValueError):
                continue
            rows.append((q, r))
except OSError:
    sys.exit(0)
if rows:
    q, r = rows[-1]
    mode = r.get("fix_mode") or "no mode"
    sats = r.get("satellites_used") or "?"
    prn = (r.get("sbas_prn") or "").strip()
    sysn = (r.get("sbas_system") or "").strip()
    snr = (r.get("sbas_snr_dbhz") or "").strip()
    used = (r.get("sbas_used") or "").strip()
    if prn:
        detected = "%s detected PRN %s%s%s" % (
            sysn or "SBAS", prn, " (%s dB-Hz)" % snr if snr else "",
            ", used" if used == "yes" else "")
    else:
        detected = "no SBAS satellite detected"
    if q == 2:
        qt = "quality 2: SBAS corrections APPLIED" + (
            (": " + detected) if prn else " (no SBAS satellite reported)")
    elif q == 1:
        qt = "quality 1: corrections NOT applied (GPS only); " + detected
    elif q == 0:
        qt = "quality 0: NO FIX; " + detected + "; corrections not applied"
    else:
        qt = "quality %d; %s; corrections not verified" % (q, detected)
    print("%d rows; latest: UTC %s, %s, %s, sats %s" % (
        len(rows), r.get("gps_utc_time") or "?", mode, qt, sats))
PY
    _sg="$(cat "$TMP/sessgps.txt" 2>/dev/null || true)"
    info "session GPS ($(basename "$(dirname "$SESSION_DIR")")/$(basename "$SESSION_DIR")): ${_sg:-unreadable}"
    case "$_sg" in
      *"quality 2: SBAS corrections APPLIED"*) pass "session gps.csv has SBAS/DGPS corrections applied" ;;
      *"quality 1: corrections NOT applied"*) warn "session gps.csv has a GPS-only fix (no SBAS/DGPS corrections applied)" ;;
      *"quality 0: NO FIX"*) warn "session gps.csv latest row has NO FIX (quality 0)" ;;
    esac
    unset _sg
  else
    warn "session gps.csv has no fixes yet ($SESSION_DIR)"
  fi
  unset _gps_rows
fi

# ---------------------------------------------------------------------------
section "3. ROS topics, rates and UTC timestamps"
# ---------------------------------------------------------------------------
info "host timezone: $(date '+%Z %z' 2>/dev/null) (/etc/timezone: $(cat /etc/timezone 2>/dev/null || echo '?')); UTC now $(date -u '+%Y-%m-%dT%H:%M:%SZ'), local now $(date '+%Y-%m-%dT%H:%M:%S%z' 2>/dev/null || echo '?')"
info "epoch / header.stamp values are UTC instants independent of the display timezone"
ROS_OK=0
NODES_FILE="$TMP/nodes.txt"
TOPICS_FILE="$TMP/topics.txt"
if command -v rostopic >/dev/null 2>&1 \
   && timeout 5 rosnode list >"$NODES_FILE" 2>"$TMP/rosnode.err"; then
  ROS_OK=1
  pass "ROS master reachable (${ROS_MASTER_URI:-default}); $(grep -c . "$NODES_FILE" 2>/dev/null || echo 0) node(s)"
  timeout 5 rostopic list >"$TOPICS_FILE" 2>/dev/null || true
  _nodes="$(tr '\n' ' ' < "$NODES_FILE")"
  info "nodes: $_nodes"
  for _need in /laserMapping; do
    if grep -qxF "$_need" "$NODES_FILE"; then pass "ROS node $_need running"; else fail "ROS node $_need not running"; fi
  done
  if grep -qxF '/lidar_odometry' "$NODES_FILE"; then
    fail "built-in ICP node /lidar_odometry is running (expected FAST-LIO2 only)"
  fi
  unset _nodes _need
fi

if [ "$ROS_OK" = "1" ]; then
  declare -A RATE_FILES=()
  declare -a RATE_TOPICS=(/livox/lidar /livox/imu /livox/lidar_custom /Odometry /cloud_registered)
  for _t in "${RATE_TOPICS[@]}"; do
    _safe="$(printf '%s' "$_t" | tr '/' '_')"
    RATE_FILES["$_t"]="$TMP/rate${_safe}.txt"
    if grep -qxF "$_t" "$TOPICS_FILE"; then
      PYTHONUNBUFFERED=1 timeout $((RATE_SECONDS + 1)) rostopic hz "$_t" >"${RATE_FILES["$_t"]}" 2>&1 &
    else
      : > "${RATE_FILES["$_t"]}"
    fi
  done
  wait || true
  for _t in "${RATE_TOPICS[@]}"; do
    _f="${RATE_FILES["$_t"]}"
    if ! grep -qxF "$_t" "$TOPICS_FILE"; then
      case "$_t" in
        /livox/lidar|/livox/imu) fail "topic $_t is NOT advertised" ;;
        /Odometry|/cloud_registered) fail "topic $_t is NOT advertised (SLAM not publishing)" ;;
        /livox/lidar_custom) info "topic $_t not present (direct CustomMsg or driver/converter not running)" ;;
      esac
      continue
    fi
    _rate="$(sed -n 's/^average rate: *\([0-9.]*\).*/\1/p' "$_f" | tail -n1)"
    _type="$(timeout 3 rostopic type "$_t" 2>/dev/null | head -n1 || true)"
    if [ -z "$_rate" ]; then
      case "$_t" in
        /livox/lidar_custom) warn "topic $_t advertised but no messages in ${RATE_SECONDS}s" ;;
        *) fail "topic $_t advertised but no messages in ${RATE_SECONDS}s" ;;
      esac
      continue
    fi
    case "$_t" in
      /livox/lidar)
        if awk -v r="$_rate" 'BEGIN{exit !(r >= 9.0 && r <= 11.5)}'; then pass "topic $_t $_rate Hz, type ${_type:-?}"
        elif awk -v r="$_rate" 'BEGIN{exit !(r >= 7.0 && r <= 13.0)}'; then warn "topic $_t $_rate Hz (expected ~10 Hz), type ${_type:-?}"
        else fail "topic $_t $_rate Hz (expected ~10 Hz), type ${_type:-?}"; fi ;;
      /livox/imu)
        if awk -v r="$_rate" 'BEGIN{exit !(r >= 180 && r <= 220)}'; then pass "topic $_t $_rate Hz, type ${_type:-?}"
        else warn "topic $_t $_rate Hz (expected ~200 Hz), type ${_type:-?}"; fi ;;
      /livox/lidar_custom)
        if awk -v r="$_rate" 'BEGIN{exit !(r >= 9.0 && r <= 11.5)}'; then pass "topic $_t $_rate Hz, type ${_type:-?}"
        else warn "topic $_t $_rate Hz (expected ~10 Hz), type ${_type:-?}"; fi ;;
      *)
        if awk -v r="$_rate" 'BEGIN{exit !(r >= 9.0 && r <= 11.5)}'; then pass "topic $_t $_rate Hz, type ${_type:-?}"
        elif awk -v r="$_rate" 'BEGIN{exit !(r >= 6.0 && r <= 13.0)}'; then warn "topic $_t $_rate Hz (expected ~10 Hz; CPU/power limit?), type ${_type:-?}"
        else fail "topic $_t $_rate Hz (expected ~10 Hz), type ${_type:-?}"; fi ;;
    esac
  done

  # Header timestamp UTC sanity: compare the newest header stamp with host UTC.
  _now="$(date +%s.%N 2>/dev/null || date +%s)"
  for _t in /livox/lidar /livox/imu; do
    if ! grep -qxF "$_t" "$TOPICS_FILE"; then continue; fi
    timeout 4 rostopic echo -n1 --noarr "$_t/header/stamp" >"$TMP/stamp.txt" 2>/dev/null || true
    _sec="$(sed -n 's/^ *secs: *\(-\{0,1\}[0-9][0-9]*\).*/\1/p' "$TMP/stamp.txt" | head -n1)"
    _nsec="$(sed -n 's/^ *nsecs: *\([0-9][0-9]*\).*/\1/p' "$TMP/stamp.txt" | head -n1)"
    if [ -z "$_sec" ]; then
      warn "timestamp $_t: no header stamp received"
      continue
    fi
    _stamp="$(awk -v s="$_sec" -v n="${_nsec:-0}" 'BEGIN{printf "%.6f", s + n/1e9}')"
    _utc="$(date -u -d @"${_stamp%.*}" '+%Y-%m-%dT%H:%M:%SZ' 2>/dev/null || echo '?')"
    _local="$(date -d @"${_stamp%.*}" '+%Y-%m-%dT%H:%M:%S%z' 2>/dev/null || echo '?')"
    _delta="$(awk -v a="$_now" -v b="$_stamp" 'BEGIN{d=a-b; printf "%.2f", d}')"
    if awk -v d="$_delta" 'BEGIN{exit !(d >= -5 && d <= 5)}'; then
      pass "timestamp $_t header = $_utc UTC (local $_local, epoch ${_stamp}s) matches host UTC clock (delta ${_delta}s) -> UTC epoch"
    else
      warn "timestamp $_t header = $_utc UTC (local $_local, epoch ${_stamp}s) differs from host UTC by ${_delta}s -> not current system UTC (stale/bag time?)"
    fi
  done
  unset _now _t _sec _nsec _stamp _utc _local _delta
fi

# ---------------------------------------------------------------------------
section "4. SLAM following"
# ---------------------------------------------------------------------------
WS=""
if type fastlio2_find_workspace >/dev/null 2>&1; then
  WS="$(fastlio2_find_workspace "$PWD" 2>/dev/null || true)"
fi
if [ -n "$WS" ] && [ -x "$WS/devel/lib/fast_lio/fastlio_mapping" ]; then
  _pkg="$(type fastlio2_msg_package >/dev/null 2>&1 && fastlio2_msg_package "$WS" 2>/dev/null || echo '?')"
  pass "FAST-LIO2 workspace: $WS (message package $_pkg)"
  unset _pkg
else
  fail "no built FAST-LIO2 workspace found (set FASTLIO_WS=/path/to/ws)"
fi

if [ "$ROS_OK" = "1" ] && grep -qxF /laserMapping "$NODES_FILE"; then
  if [ -n "$WS" ] && [ -f "$WS/src/FAST_LIO/Log/mat_pre.txt" ]; then
    _m0="$(wc -l < "$WS/src/FAST_LIO/Log/mat_pre.txt" 2>/dev/null | tr -d ' ')"
    sleep 2
    _m1="$(wc -l < "$WS/src/FAST_LIO/Log/mat_pre.txt" 2>/dev/null | tr -d ' ')"
    _mhz="$(awk -v a="${_m1:-0}" -v b="${_m0:-0}" 'BEGIN{printf "%.2f", (a-b)/2.0}')"
    if awk -v r="$_mhz" 'BEGIN{exit !(r >= 8.5)}'; then
      pass "FAST-LIO2 mat_pre.txt advancing at $_mhz states/s (following the sensor)"
    elif awk -v r="$_mhz" 'BEGIN{exit !(r >= 6.0)}'; then
      warn "FAST-LIO2 mat_pre.txt advancing at $_mhz states/s (< 10 Hz: falling behind; 5 W mode?)"
    else
      fail "FAST-LIO2 mat_pre.txt advancing at $_mhz states/s (not following the sensor)"
    fi
    unset _m0 _m1 _mhz
  else
    warn "FAST-LIO2 mat_pre.txt not found at $WS/src/FAST_LIO/Log/mat_pre.txt"
  fi
else
  info "FAST-LIO2 not running, so mat_pre.txt rate was not measured"
fi

if timeout 2 bash -c 'cat < /dev/null > /dev/tcp/127.0.0.1/5000' >/dev/null 2>&1; then
  if curl -fsS --max-time 3 http://127.0.0.1:5000/api/status >"$TMP/status.json" 2>/dev/null; then
    "$PY3" - "$TMP/status.json" >"$TMP/status.kv" <<'PY'
import json, sys
try:
    d = json.load(open(sys.argv[1]))
except Exception as exc:
    print("API_PARSE_ERROR=%s" % exc); sys.exit(0)
def p(k, v): print("%s=%s" % (k, v))
c = d.get("cloud") or {}; r = d.get("ros") or {}; s = d.get("slam") or {}
m = d.get("map") or {}; dem = d.get("dem") or {}
p("CLOUD_FPS", c.get("fps")); p("CLOUD_PTS", c.get("points"))
p("CLOUD_AGE", c.get("last_frame_age_s")); p("BRIDGE", r.get("bridge_connected"))
p("LIDAR_ACTIVE", r.get("lidar_active")); p("LIDAR_TOPIC", r.get("topic"))
p("SLAM_STATUS", s.get("status")); p("SLAM_CONNECTED", s.get("connected"))
p("SLAM_BACKEND", (s.get("meta") or {}).get("backend"))
p("POSE_AGE", s.get("pose_age_s")); p("LAG_S", s.get("lag_s")); p("LAG_STATE", s.get("lag_state"))
p("MAP_POINTS", m.get("points")); p("MAP_TILES", m.get("tiles"))
p("MAP_TRAJ", m.get("trajectory_points")); p("MAP_DROPPED", m.get("dropped_points"))
p("DEM_STATUS", dem.get("status")); p("DEM_CELLS", dem.get("dsm_cells")); p("DEM_ERR", dem.get("error"))
dl = d.get("dem_live") or {}
p("DEM_LIVE_AVAILABLE", dl.get("available")); p("DEM_LIVE_CELLS", dl.get("cells"))
PY
    kv() { sed -n "s/^$1=//p" "$TMP/status.kv" 2>/dev/null | head -n1; }
    _cfps="$(kv CLOUD_FPS)"; _cpts="$(kv CLOUD_PTS)"; _cage="$(kv CLOUD_AGE)"
    _bcon="$(kv BRIDGE)"; _lact="$(kv LIDAR_ACTIVE)"; _ltopic="$(kv LIDAR_TOPIC)"
    _sstat="$(kv SLAM_STATUS)"; _scon="$(kv SLAM_CONNECTED)"; _sbe="$(kv SLAM_BACKEND)"
    _page="$(kv POSE_AGE)"; _lag="$(kv LAG_S)"; _lagst="$(kv LAG_STATE)"
    _mp="$(kv MAP_POINTS)"; _mt="$(kv MAP_TILES)"; _mtraj="$(kv MAP_TRAJ)"; _mdrop="$(kv MAP_DROPPED)"
    _demst="$(kv DEM_STATUS)"; _demc="$(kv DEM_CELLS)"; _demerr="$(kv DEM_ERR)"
    _api="cloud ${_cfps:-?} fps / ${_cpts:-?} pts (age ${_cage:-?} s), bridge ${_bcon:-?}, lidar_active ${_lact:-?} (${_ltopic:-?}); slam ${_sstat:-?} backend ${_sbe:-?} pose_age ${_page:-?} s lag ${_lag:-?} ${_lagst:-?}; map ${_mp:-?} pts/${_mt:-?} tiles/traj ${_mtraj:-?} dropped ${_mdrop:-?}; dem ${_demst:-?} cells ${_demc:-?} err ${_demerr:-null}"
    info "dashboard /api/status: $_api"
    if [ -n "$_cfps" ] && awk -v v="$_cfps" 'BEGIN{exit !(v >= 8)}' 2>/dev/null; then
      pass "dashboard live cloud: $_cfps fps, ${_cpts:-?} pts"
    elif [ -n "$_cfps" ]; then
      warn "dashboard live cloud below 8 fps (${_cfps} fps)"
    fi
    if [ "$_sstat" = "mapping" ] && [ -n "$_lag" ]; then
      if awk -v l="$_lag" 'BEGIN{exit !(l > 0.5)}'; then warn "dashboard SLAM lag ${_lag} s (FAST-LIO2 falling behind)"
      else pass "dashboard SLAM mapping, pose_age ${_page:-?} s, lag ${_lag} s (${_lagst:-ok})"; fi
    elif [ -n "$_sstat" ]; then
      info "dashboard SLAM status: $_sstat (recording-only mode has no map exporter)"
    fi
    unset -f kv 2>/dev/null || true
    unset _cfps _cpts _cage _bcon _lact _ltopic _sstat _scon _sbe _page _lag _lagst _mp _mt _mtraj _mdrop _demst _demc _demerr _api
  else
    warn "port 5000 listening but /api/status did not answer"
  fi
else
  info "web dashboard not listening on port 5000 (use --web or --live with web enabled)"
fi

# ---------------------------------------------------------------------------
section "5. Recording session"
# ---------------------------------------------------------------------------
if [ -z "${SESSION_DIR:-}" ] || [ ! -d "${SESSION_DIR:-}" ]; then
  info "no recording session found under $SESS_ROOT"
else
  if [ -n "$ACTIVE_SESSION" ]; then
    pass "recording ACTIVE: $SESSION_DIR"
  else
    info "latest session: $SESSION_DIR (no record_session.py process running)"
  fi
  _chunks="$(find "$SESSION_DIR" -maxdepth 1 -name 'chunk_*.pcd' 2>/dev/null | wc -l | tr -d ' ')"
  _open="$(find "$SESSION_DIR" -maxdepth 1 -name 'chunk_*.pcd.tmp' 2>/dev/null | wc -l | tr -d ' ')"
  if [ "$_chunks" -gt 0 ]; then
    _last="$(ls -1t "$SESSION_DIR"/chunk_*.pcd 2>/dev/null | head -n1)"
    _lastsz="$(du -h "$_last" 2>/dev/null | awk '{print $1}')"
    _lastage="$(awk -v f="$(stat -c %Y "$_last" 2>/dev/null || echo 0)" -v n="$(date +%s)" 'BEGIN{d=n-f; if (d<0) d=0; printf "%d", d}')"
    if [ -n "$ACTIVE_SESSION" ] && [ "$_lastage" -gt 90 ]; then
      warn "recording chunks: $_chunks complete, $_open open; newest chunk $(basename "$_last") is ${_lastage}s old"
    else
      pass "recording chunks: $_chunks complete, $_open open; newest $(basename "$_last") ${_lastsz:-?} (${_lastage}s old)"
    fi
  elif [ -n "$ACTIVE_SESSION" ]; then
    warn "recording active but no completed chunk_*.pcd yet ($_open open, first chunk still filling)"
  else
    warn "session has no chunk_*.pcd files ($SESSION_DIR)"
  fi
  if [ -f "$SESSION_DIR/index.csv" ]; then
    _nidx="$(awk 'END{print (NR > 1 ? NR - 1 : 0)}' "$SESSION_DIR/index.csv" 2>/dev/null)"
    _lastidx="$(awk -F, 'NR == 1 { for (i=1;i<=NF;i++) c[$i]=i; next } NF>1 { s = sprintf("chunk %s: %s pts, %s/%s scans (%s%%) %s", $c["chunk"], $c["points"], $c["registered_scans"], $c["input_scans"], $c["registered_pct"], $c["status"]) } END { if (s != "") print s }' "$SESSION_DIR/index.csv" 2>/dev/null)"
    [ -n "$_lastidx" ] && info "index.csv: ${_nidx:-0} row(s); latest $_lastidx"
    unset _nidx _lastidx
  fi
  if [ -f "$SESSION_DIR/health.csv" ]; then
    _hv() { awk -F, -v name="$1" 'NR==1{for(i=1;i<=NF;i++) if($i==name)c=i; next} c&&NF>=c{v=$c} END{print v}' "$SESSION_DIR/health.csv" 2>/dev/null; }
    _hov="$(_hv queue_overflow_total)"; _hcl="$(_hv cloud_hz)"; _him="$(_hv imu_hz)"; _hod="$(_hv odom_hz)"
    _hlag="$(_hv fastlio_lag_s)"; _hres="$(_hv lag_resets)"; _hact="$(_hv recording_active)"
    _hinfo="cloud ${_hcl:-?} Hz, imu ${_him:-?} Hz, odom ${_hod:-?} Hz, queue drops ${_hov:-?}, lag ${_hlag:-?} s, lag_resets ${_hres:-?}"
    if [ -n "$_hov" ] && [ "$_hov" -gt 0 ] 2>/dev/null; then
      fail "session health: $_hinfo"
    elif [ -n "$_hcl" ] && [ "$_hcl" != "0" ] && [ -n "$_hlag" ] && awk -v l="$_hlag" 'BEGIN{exit !(l > 0.5)}'; then
      warn "session health: $_hinfo (FAST-LIO2 lag > 0.5 s)"
    elif [ -n "$_hcl" ] && [ "$_hcl" != "0" ]; then
      pass "session health: $_hinfo"
    elif [ -n "$ACTIVE_SESSION" ]; then
      info "session health: $_hinfo"
    else
      info "session health (last row): $_hinfo"
    fi
    unset _hl _hov _hcl _him _hod _hlag _hres _hact _hinfo
    unset -f _hv 2>/dev/null || true
  fi
  if [ -f "$SESSION_DIR/gps.csv" ]; then
    _grows="$(awk 'END{print (NR > 1 ? NR - 1 : 0)}' "$SESSION_DIR/gps.csv" 2>/dev/null)"
    if [ -f "$SESSION_DIR/gps_raw.nmea" ]; then
      _grawn="$(wc -l < "$SESSION_DIR/gps_raw.nmea" 2>/dev/null | tr -d ' ')"
    else
      _grawn="0"
    fi
    info "session GPS files: gps.csv ${_grows:-0} rows, gps_raw.nmea ${_grawn:-0} lines"
    unset _grows _grawn
  fi
  if [ -f "$SESSION_DIR/final_report.txt" ]; then
    _verdict="$(sed -n 's/^result     : *//p' "$SESSION_DIR/final_report.txt" 2>/dev/null | head -n1)"
    case "$_verdict" in
      PASS) pass "final_report.txt verdict PASS" ;;
      WARN) warn "final_report.txt verdict WARN (see $SESSION_DIR/final_report.txt)" ;;
      FAIL) fail "final_report.txt verdict FAIL (see $SESSION_DIR/final_report.txt)" ;;
      *) info "final_report.txt present (verdict ${_verdict:-unknown})" ;;
    esac
    unset _verdict
  fi
  if [ -f "$SESSION_DIR/session.json" ] && [ -z "$ACTIVE_SESSION" ]; then
    _sjson="$(grep -o '"status": *"[^"]*"' "$SESSION_DIR/session.json" 2>/dev/null | head -n1)"
    [ -n "$_sjson" ] && info "session.json $_sjson"
    unset _sjson
  fi
  if [ -d "$SESSION_DIR/.dsm_incremental" ]; then
    _live="$(ls -l "$SESSION_DIR/.dsm_incremental"/dsm_live.bin 2>/dev/null | awk '{print $5}')"
    [ -n "$_live" ] && info "live DSM preview: .dsm_incremental/dsm_live.bin (${_live} bytes)"
    unset _live
  fi
  if [ -n "$ACTIVE_SESSION" ] && [ -f "$SESSION_DIR/dsm_incremental.log" ]; then
    tail -n 2 "$SESSION_DIR/dsm_incremental.log" 2>/dev/null | sed 's/^/  [INFO] dsm_incremental: /' | while IFS= read -r _l; do printf '%s\n' "$_l"; done
  fi
  unset _chunks _open _last _lastsz _lastage
fi

# ---------------------------------------------------------------------------
section "6. System health"
# ---------------------------------------------------------------------------
_free_gb="$(df -Pk "$HOME" 2>/dev/null | awk 'NR==2 {printf "%.1f", $4/1024/1024}')"
if [ -n "$_free_gb" ]; then
  if awk -v g="$_free_gb" 'BEGIN{exit !(g >= 3.0)}'; then
    pass "disk free on \$HOME: ${_free_gb} GB"
  elif awk -v g="$_free_gb" 'BEGIN{exit !(g >= 1.0)}'; then
    warn "disk free on \$HOME: ${_free_gb} GB (recordings fill the SD card at ~19 GB/h)"
  else
    fail "disk free on \$HOME: ${_free_gb} GB (below 1 GB watchdog)"
  fi
else
  warn "could not read disk free space for \$HOME"
fi

_mem="$(awk '/MemTotal:/{t=$2} /MemAvailable:/{a=$2} END{if(t>0) printf "%.0f %.1f", (t-a)*100/t, (t-a)/1024}' /proc/meminfo 2>/dev/null)"
if [ -n "$_mem" ]; then
  _mpct="${_mem%% *}"; _mused="${_mem#* }"
  if awk -v p="$_mpct" 'BEGIN{exit !(p >= 92)}'; then
    fail "memory used ${_mpct}% (${_mused} MB); swap/instability likely"
  elif awk -v p="$_mpct" 'BEGIN{exit !(p >= 80)}'; then
    warn "memory used ${_mpct}% (${_mused} MB)"
  else
    pass "memory used ${_mpct}% (${_mused} MB)"
  fi
else
  warn "could not read /proc/meminfo"
fi

_tmax=""
for _z in /sys/devices/virtual/thermal/thermal_zone*/temp; do
  [ -r "$_z" ] || continue
  _v="$(cat "$_z" 2>/dev/null || true)"
  case "$_v" in ''|*[!0-9-]*) continue ;; esac
  _c="$((_v / 1000))"
  if [ -z "$_tmax" ] || [ "$_c" -gt "$_tmax" ]; then _tmax="$_c"; fi
done
if [ -n "$_tmax" ]; then
  if [ "$_tmax" -ge 90 ]; then fail "CPU temperature ${_tmax} C (throttling risk)"
  elif [ "$_tmax" -ge 80 ]; then warn "CPU temperature ${_tmax} C (high)"
  else pass "CPU temperature ${_tmax} C"; fi
else
  info "CPU temperature not exposed by thermal zones"
fi
unset _z _v _c _tmax

_load="$(awk '{print $1}' /proc/loadavg 2>/dev/null)"
_cpus_on="$(grep -c . /sys/devices/system/cpu/online 2>/dev/null || true)"
_cpus_on="$(cat /sys/devices/system/cpu/online 2>/dev/null || echo '?')"
_nproc="$(nproc 2>/dev/null || echo '?')"
info "CPU: $(nproc 2>/dev/null || echo '?') cores online (${_cpus_on}), load ${_load:-?}, uptime $(uptime -p 2>/dev/null || uptime 2>/dev/null | sed 's/.* up //; s/,.*load.*//')"
if command -v nvpmodel >/dev/null 2>&1; then
  _pwr="$(nvpmodel -q 2>/dev/null | sed -n 's/^[[:space:]]*NV Power Mode:[[:space:]]*/NV Power Mode: /p' | head -n1)"
  if printf '%s' "$_pwr" | grep -q '5 W'; then
    warn "Nano power mode: $_pwr -> 5 W uses 2 cores (~7.7-8.5 Hz); use 'sudo nvpmodel -m 0' for MAXN"
  elif printf '%s' "$_pwr" | grep -qi 'MAXN'; then
    pass "Nano power mode: $_pwr (4 cores, full 10 Hz)"
  else
    info "Nano power mode: ${_pwr:-unknown}"
  fi
  unset _pwr
fi

_ports=""
for _p in 5000 8765 8766 11311 2947; do
  if timeout 1 bash -c "cat < /dev/null > /dev/tcp/127.0.0.1/$_p" >/dev/null 2>&1; then
    _ports="${_ports}${_ports:+ }${_p}=up"
  else
    _ports="${_ports}${_ports:+ }${_p}=down"
  fi
done
info "ports: $_ports"
unset _p _ports _mem _mpct _mused _free_gb _load _cpus_on _nproc

# ---------------------------------------------------------------------------
printf '\n================ HEALTH SUMMARY ================\n'
for _entry in "${SUMMARY[@]}"; do
  _tag="${_entry%%|*}"; _txt="${_entry#*|}"
  # Skip INFO lines in the compact summary (they were shown inline).
  [ "$_tag" = "INFO" ] && continue
  printf '%-4s  %s\n' "$_tag" "$_txt"
done
printf '%s\n' '------------------------------------------------'
if [ "$FAILS" -gt 0 ]; then
  printf 'RESULT: UNHEALTHY / DEGRADED - %d failure(s), %d warning(s)\n' "$FAILS" "$WARNS"
  exit 1
elif [ "$WARNS" -gt 0 ]; then
  printf 'RESULT: OK WITH WARNINGS - 0 failures, %d warning(s)\n' "$WARNS"
  exit 0
else
  printf 'RESULT: HEALTHY - 0 failures, 0 warnings\n'
  exit 0
fi
