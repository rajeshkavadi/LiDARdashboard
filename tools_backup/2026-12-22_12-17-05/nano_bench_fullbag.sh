#!/usr/bin/env bash
# Jetson Nano FULL-BAG benchmark (prepared, NOT executed on the Nano yet).
#
# Runs the exact user path for one whole bag and records the data needed to
# separate *estimator throughput* from *sensor timestamp progression*:
#
#   - nvpmodel / nproc / online CPUs / governor / jetson_clocks state at start
#   - /api/status every 10 s: cloud fps+stamp, slam status/pose_age_s/lag_s,
#     map points/tiles/trajectory, DSM cells/error
#   - FAST-LIO2 RSS and swap from /proc, system available RAM and swap
#   - delivered LiDAR frames (converter log) and registered scans (mat_pre.txt)
#   - registered scans per 10 s WALL interval  (not mat_pre dt spacing)
#   - final: total delivered, total registered, wall time, mean throughput,
#     maximum lag_s, peak RSS, minimum available RAM, final backlog
#
# It does NOT change the power mode.  It verifies MAXN and refuses to start
# (set ALLOW_ANY_POWER=1 to run in another mode, e.g. 5W, and record it)
# otherwise.  `jetson_clocks` is applied only with APPLY_CLOCKS=1 (needs sudo).
#
# Usage (on the Nano, from the repo root):
#   bash tools/nano_bench_fullbag.sh
#   APPLY_CLOCKS=1 bash tools/nano_bench_fullbag.sh
#   REPO=$HOME/sayooj/LiDARdashboard BAG=/path/to/one.bag bash tools/nano_bench_fullbag.sh
#
# Output: $REPO/logs/run_<timestamp>/{env.txt,samples.txt,summary.txt,run.log}
# The script stops the stack it started when it finishes.
set -u

REPO=${REPO:-$HOME/sayooj/LiDARdashboard}
BAG=${BAG:-$HOME/sayooj/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag}
APPLY_CLOCKS=${APPLY_CLOCKS:-0}
MAX_WALL_S=${MAX_WALL_S:-2400}      # 967 s bag + backlog drain + headroom
STABLE_SAMPLES=${STABLE_SAMPLES:-3} # 3 x 10 s with no new registered scans

cd "$REPO" || { echo "bench: no repo at $REPO" >&2; exit 2; }
[ -f "$BAG" ] || { echo "bench: bag not found: $BAG" >&2; exit 2; }
command -v curl >/dev/null || { echo "bench: curl missing" >&2; exit 2; }

if curl -sf --max-time 1 http://127.0.0.1:5000/api/status >/dev/null 2>&1; then
  echo "bench: a dashboard is already listening on :5000." >&2
  echo "bench: stop the running stack first (start_all.sh / start_web.sh)." >&2
  exit 2
fi

STAMP=$(date +%Y%m%d_%H%M%S)
OUT="$REPO/logs/run_$STAMP"
mkdir -p "$OUT" || exit 2
RES="$OUT/samples.txt"
: > "$RES"

say() { echo "$@" | tee -a "$OUT/summary.txt"; }

# -- environment -----------------------------------------------------------
{
  echo "date=$(date -Is)"
  echo "host=$(hostname)"
  echo "arch=$(uname -m) nproc=$(nproc)"
  echo "cpu_online=$(cat /sys/devices/system/cpu/online 2>/dev/null)"
  echo "nvpmodel:"; nvpmodel -q 2>&1 | sed 's/^/  /'
  echo "governor=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null)"
  echo "max_freq_khz=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq 2>/dev/null)"
  echo "bag=$BAG"
  echo "bag_bytes=$(stat -c %s "$BAG")"
  echo "git=$(git rev-parse --short HEAD 2>/dev/null) branch=$(git rev-parse --abbrev-ref HEAD 2>/dev/null)"
  free -m
} > "$OUT/env.txt" 2>&1

if ! grep -q "NV Power Mode: *MAXN" "$OUT/env.txt"; then
  if [ "${ALLOW_ANY_POWER:-0}" = "1" ]; then
    say "bench: WARNING power mode is NOT MAXN (ALLOW_ANY_POWER=1); continuing"
  else
    say "bench: ERROR not in MAXN mode. Run 'sudo nvpmodel -m 0' and retry."
    exit 2
  fi
fi
if [ "$APPLY_CLOCKS" = "1" ]; then
  sudo -n jetson_clocks 2>/dev/null || { echo "bench: jetson_clocks needs sudo" >&2; exit 2; }
  say "bench: jetson_clocks applied"
else
  say "bench: jetson_clocks NOT applied (set APPLY_CLOCKS=1 to apply)"
fi

# Resolve the FAST-LIO2 workspace exactly like the runtime does.
# shellcheck source=scripts/fastlio2_ws.sh
. scripts/fastlio2_ws.sh
WS=$(fastlio2_find_workspace "$REPO" 2>/dev/null)
MATPRE="$WS/src/FAST_LIO/Log/mat_pre.txt"
[ -n "$WS" ] || { echo "bench: FAST-LIO2 workspace not resolved" >&2; exit 2; }
say "bench: workspace=$WS"
say "bench: mat_pre=$MATPRE"

# Fresh mat_pre so the row count belongs to this run only.
: > "$MATPRE" 2>/dev/null || true
START_REG=$(wc -l < "$MATPRE" 2>/dev/null || echo 0)

# -- start the stack -------------------------------------------------------
export NO_TUNNEL=1
export SLAM_BACKEND=fastlio2
export OPENBLAS_CORETYPE=ARMV8
unset PYTHONPATH
say "bench: starting full stack (NO_TUNNEL=1, no browser)"
setsid ./scripts/start_all.sh "$BAG" > "$OUT/run.log" 2>&1 < /dev/null &
SPID=$!

for _ in $(seq 1 60); do
  curl -sf --max-time 2 http://127.0.0.1:5000/api/status -o "$OUT/probe.json" && break
  sleep 2
done
if [ ! -s "$OUT/probe.json" ]; then
  say "bench: ERROR /api/status never answered; see $OUT/run.log"
  kill -TERM -"$SPID" 2>/dev/null
  exit 1
fi

# -- sampling --------------------------------------------------------------
T0=$(date +%s)
PREV_T=$T0
PREV_REG=$START_REG
STABLE=0
MAX_LAG=0
MAX_RSS=0
MIN_AVAIL=999999
MAX_SWAP=0
MAX_DELIVERED=0
LAST_STATUS_JSON=""

while :; do
  sleep 10
  NOW=$(date +%s)
  if [ $((NOW - T0)) -gt "$MAX_WALL_S" ]; then
    say "bench: MAX_WALL_S reached"
    break
  fi

  curl -sf --max-time 4 http://127.0.0.1:5000/api/status -o "$OUT/status_last.json" || true
  [ -s "$OUT/status_last.json" ] && LAST_STATUS_JSON="$OUT/status_last.json"

  REG=$(wc -l < "$MATPRE" 2>/dev/null || echo 0)
  PID=$(pgrep -f 'fastlio_mapping' 2>/dev/null | head -1)
  if [ -n "$PID" ]; then
    RSS_KB=$(awk '/^VmRSS:/{print $2}' "/proc/$PID/status" 2>/dev/null)
    SWAP_KB=$(awk '/^VmSwap:/{print $2}' "/proc/$PID/status" 2>/dev/null)
  else
    RSS_KB=0; SWAP_KB=0
  fi
  DELIVERED=$(tr '\r' '\n' < "$OUT/run.log" 2>/dev/null \
              | sed -n 's/.*\[livox_pc2_to_custom\] \([0-9][0-9]*\) frames.*/\1/p' \
              | sort -n | tail -1)
  [ -n "$DELIVERED" ] || DELIVERED=0
  [ -n "$DELIVERED" ] || DELIVERED=0
  AVAIL_MB=$(awk '/^MemAvailable:/{print int($2/1024)}' /proc/meminfo 2>/dev/null)
  SWAP_USED_MB=$(free -m 2>/dev/null | awk '/^Swap:/{print $3}')
  [ -n "$AVAIL_MB" ] || AVAIL_MB=0
  [ -n "$SWAP_USED_MB" ] || SWAP_USED_MB=0

  DT=$((NOW - PREV_T))
  DREG=$((REG - PREV_REG))
  [ "$DT" -gt 0 ] || DT=1
  RATE=$(awk -v d="$DREG" -v t="$DT" 'BEGIN{printf "%.2f", d/t}')

  # status fields (python3 is the dashboard runtime, always present)
  STATUS=$(python3 - "$OUT/status_last.json" 2>/dev/null <<'PY'
import json, sys
try:
    d = json.load(open(sys.argv[1]))
except Exception:
    print("nan nan nan nan nan nan nan nan"); raise SystemExit
c = d.get("cloud") or {}; s = d.get("slam") or {}; m = d.get("map") or {}
dm = d.get("dem") or {}
lag = s.get("lag_s")
print("%s %s %s %s %s %s %s %s" % (
    c.get("fps", "nan"), c.get("stamp", "nan"),
    s.get("status", "nan"), "nan" if lag is None else lag,
    s.get("pose_age_s", "nan"),
    m.get("points", "nan"), m.get("trajectory_points", "nan"),
    dm.get("dsm_cells", "nan")))
PY
)
  # shellcheck disable=SC2086
  set -- $STATUS
  FPS=${1:-nan}; LSTAMP=${2:-nan}; SAMPLESTATUS=${3:-nan}; LAG=${4:-nan}
  AGE=${5:-nan}; MPTS=${6:-nan}; MTRJ=${7:-nan}; DSM=${8:-nan}

  if [ "$LAG" != "nan" ] && [ "$LAG" != "None" ]; then
    IS_MAX=$(awk -v a="$LAG" -v b="$MAX_LAG" 'BEGIN{print (a>b)?1:0}')
    [ "$IS_MAX" = "1" ] && MAX_LAG=$LAG
  fi
  [ "$(awk -v a="$RSS_KB" -v b="$MAX_RSS" 'BEGIN{print (a>b)?1:0}')" = "1" ] && MAX_RSS=$RSS_KB
  [ "$AVAIL_MB" -lt "$MIN_AVAIL" ] && MIN_AVAIL=$AVAIL_MB
  [ "$SWAP_USED_MB" -gt "$MAX_SWAP" ] && MAX_SWAP=$SWAP_USED_MB
  [ "$DELIVERED" -gt "$MAX_DELIVERED" ] && MAX_DELIVERED=$DELIVERED

  printf '%s t=%4ds delivered=%6s registered=%6s dreg=%4s rate=%6sHz lag_s=%s cloud_fps=%s map_pts=%s traj_pts=%s dsm=%s rss_mb=%s fastlio_swap_mb=%s sys_swap_mb=%s avail_mb=%s slam=%s\n' \
    "$(date +%H:%M:%S)" $((NOW - T0)) "$DELIVERED" "$REG" "$DREG" "$RATE" \
    "$LAG" "$FPS" "$MPTS" "$MTRJ" "$DSM" \
    $(( ${RSS_KB:-0} / 1024 )) $(( ${SWAP_KB:-0} / 1024 )) "$SWAP_USED_MB" "$AVAIL_MB" "$SAMPLESTATUS" \
    >> "$RES"

  if [ "$DREG" -le 0 ]; then
    STABLE=$((STABLE + 1))
  else
    STABLE=0
  fi
  PREV_T=$NOW
  PREV_REG=$REG

  if [ "$STABLE" -ge "$STABLE_SAMPLES" ] && ! pgrep -f 'rosbag play' >/dev/null 2>&1; then
    say "bench: bag finished and registered scans stopped rising"
    break
  fi
done

WALL=$(( $(date +%s) - T0 ))
FINAL_REG=$(( $(wc -l < "$MATPRE" 2>/dev/null || echo 0) - START_REG ))
FINAL_DELIVERED=$(tr '\r' '\n' < "$OUT/run.log" 2>/dev/null \
                  | sed -n 's/.*\[livox_pc2_to_custom\] \([0-9][0-9]*\) frames.*/\1/p' \
                  | sort -n | tail -1)
[ -n "$FINAL_DELIVERED" ] || FINAL_DELIVERED=0

say ""
say "=== RESULT ================================================="
say "wall_time_s            $WALL"
say "delivered_scans        ${FINAL_DELIVERED:-0}"
say "registered_scans       $FINAL_REG"
say "throughput_hz          $(awk -v r="$FINAL_REG" -v w="$WALL" 'BEGIN{printf "%.3f", (w>0)?r/w:0}')   (registered / wall)"
say "mean_scan_cost_ms      $(awk -v r="$FINAL_REG" -v w="$WALL" 'BEGIN{printf "%.1f", (r>0)?(1000*w/r):0}')"
say "backlog_scans          $(( ${FINAL_DELIVERED:-0} - FINAL_REG ))"
say "max_lag_s              $MAX_LAG"
say "max_fastlio_rss_mb     $(( MAX_RSS / 1024 ))"
say "min_available_ram_mb   $MIN_AVAIL"
say "max_swap_used_mb       $MAX_SWAP"
say "samples                $OUT/samples.txt"
say "============================================================"

# -- stop the stack this script started ------------------------------------
kill -TERM -"$SPID" 2>/dev/null
sleep 5
kill -KILL -"$SPID" 2>/dev/null
pkill -f fastlio_mapping 2>/dev/null
pkill -f livox_pc2_to_custom 2>/dev/null
pkill -f slam_web_bridge 2>/dev/null
pkill -f 'rosbag play' 2>/dev/null
pkill -f 'rosmaster --core' 2>/dev/null
pkill -f 'webapp/app.py' 2>/dev/null
pkill -f dem_service 2>/dev/null
say "bench: stack stopped; artifacts in $OUT"
