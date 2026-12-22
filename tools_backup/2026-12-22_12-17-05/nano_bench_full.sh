#!/usr/bin/env bash
# Nano FULL-STACK benchmark: the exact user path
#   Flask + roscore + live bridge + FAST-LIO2 + exporter + DSM, bag replay.
# Samples /api/status for ~90 s and writes everything to
# /tmp/nano_bench/full_result.txt incrementally.
#
#   ./tools/nano_bench_full.sh [seconds-to-observe]
set +u

OBS=${1:-90}
REPO="$HOME/sayooj/LiDARdashboard"
BAG="$HOME/sayooj/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag"
OUT=/tmp/nano_bench
RES="$OUT/full_result.txt"
mkdir -p "$OUT"
: > "$RES"
say() { echo "$@" | tee -a "$RES"; }

pkill -f fastlio_mapping 2>/dev/null
pkill -f livox_pc2_to_custom 2>/dev/null
pkill -f slam_web_bridge 2>/dev/null
pkill -f 'rosbag play' 2>/dev/null
pkill -f 'rosmaster --core' 2>/dev/null
pkill -f 'webapp/app.py' 2>/dev/null
pkill -f dem_service 2>/dev/null
sleep 3

cd "$REPO" || exit 1
export NO_TUNNEL=1
export SLAM_BACKEND=fastlio2
export OPENBLAS_CORETYPE=ARMV8
unset PYTHONPATH

say "[full] host: $(uname -m) nproc=$(nproc) online=$(cat /sys/devices/system/cpu/online)"
say "[full] launching start_all.sh (NO_TUNNEL=1, fastlio2, DSM on)"
setsid ./scripts/start_all.sh "$BAG" >"$OUT/full.log" 2>&1 < /dev/null &
SPID=$!
say "[full] start_all pid=$SPID; waiting for /api/status"

ok=0
for i in $(seq 1 40); do
  if curl -sf --max-time 2 http://127.0.0.1:5000/api/status -o "$OUT/status_probe.json"; then ok=1; break; fi
  sleep 2
done
if [ "$ok" != 1 ]; then
  say "[full] ERROR: /api/status never answered"
  tail -30 "$OUT/full.log" | tee -a "$RES"
  kill -TERM -$SPID 2>/dev/null
  exit 1
fi

say "[full] /api/status up after $((i*2)) s; sampling for ${OBS}s"
for i in $(seq 1 $((OBS/10))); do
  sleep 10
  curl -sf --max-time 3 http://127.0.0.1:5000/api/status -o "$OUT/status_$i.json" 2>/dev/null
  python3 - "$OUT/status_$i.json" "$i" <<'PY' 2>/dev/null | tee -a "$RES"
import json,sys
try:
    d=json.load(open(sys.argv[1]))
except Exception as e:
    print("  sample %s: parse error %s"%(sys.argv[2],e)); raise SystemExit
c=d.get("cloud",{}); s=d.get("slam",{}); m=d.get("map",{}); dm=d.get("dem",{}) or {}
print("t+%3ds cloud=%4.2f fps pts=%6d | slam=%s conn=%s pose_age=%s | map pts=%8d tiles=%5d traj=%5d dropped=%s | dsm cells=%6s batches=%4s err=%s" % (
  int(sys.argv[2])*10,
  c.get("fps",0) or 0, c.get("points",0) or 0,
  s.get("status"), s.get("connected"), s.get("pose_age_s"),
  m.get("points",0) or 0, m.get("tiles",0) or 0, m.get("trajectory_points",0) or 0, m.get("dropped"),
  dm.get("dsm_cells"), dm.get("batches"), dm.get("error")))
PY
done

say ""
say "--- top (2 samples, 3s apart)"
top -b -n 2 -d 3 | awk '/^ *PID/{n++} n==2' | head -14 | tee -a "$RES"
say ""
say "--- full.log tail"
tail -20 "$OUT/full.log" | tee -a "$RES"

say "[full] stopping process group $SPID"
kill -TERM -$SPID 2>/dev/null
sleep 5
kill -KILL -$SPID 2>/dev/null
pkill -f fastlio_mapping 2>/dev/null
pkill -f livox_pc2_to_custom 2>/dev/null
pkill -f slam_web_bridge 2>/dev/null
pkill -f 'rosbag play' 2>/dev/null
pkill -f 'rosmaster --core' 2>/dev/null
pkill -f 'webapp/app.py' 2>/dev/null
pkill -f dem_service 2>/dev/null
say "[full] done"
