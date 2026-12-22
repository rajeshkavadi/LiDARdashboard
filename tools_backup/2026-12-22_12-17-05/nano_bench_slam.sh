#!/usr/bin/env bash
# Nano FAST-LIO2 SLAM-half benchmark (converter + FAST-LIO2 + exporter only).
# Replays N seconds of the recorded bag and reports delivered/registered rates
# and per-process CPU. Writes every result line to /tmp/nano_bench/result.txt
# as it goes, so nothing is lost if the network drops.
#
#   ./tools/nano_bench_slam.sh [seconds-to-play]
set +u

SECS=${1:-120}
REPO="$HOME/sayooj/LiDARdashboard"
WS="$HOME/mx_ws"
BAG="$HOME/sayooj/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag"
MAT="$WS/src/FAST_LIO/Log/mat_pre.txt"
OUT=/tmp/nano_bench
mkdir -p "$OUT"
RES="$OUT/result.txt"
: > "$RES"
say() { echo "$@" | tee -a "$RES"; }

unset PYTHONPATH
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_LOG_DIR="$OUT/roslog"
export ROS_HOME="$OUT/roshome"
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"

source /opt/ros/melodic/setup.bash >/dev/null 2>&1
source "$WS/devel/setup.bash" >/dev/null 2>&1
export ROS_PACKAGE_PATH="$REPO/slam_ws/src:${ROS_PACKAGE_PATH:-}"

PIDS=()
stop_all() {
  for pid in "${PIDS[@]}"; do kill "$pid" 2>/dev/null; done
  sleep 2
  for pid in "${PIDS[@]}"; do kill -9 "$pid" 2>/dev/null; done
  pkill -f fastlio_mapping 2>/dev/null
  pkill -f livox_pc2_to_custom 2>/dev/null
  pkill -f slam_web_bridge 2>/dev/null
  sleep 2
}
trap 'stop_all' EXIT

# clean any leftover from a previous run
pkill -f fastlio_mapping 2>/dev/null
pkill -f livox_pc2_to_custom 2>/dev/null
pkill -f slam_web_bridge 2>/dev/null
pkill -f 'rosbag play' 2>/dev/null
pkill -f 'rosmaster --core' 2>/dev/null
sleep 2

: > "$MAT"
rm -rf "$ROS_LOG_DIR"; mkdir -p "$ROS_LOG_DIR"

say "[bench] host: $(uname -m) nproc=$(nproc) online=$(cat /sys/devices/system/cpu/online)"
say "[bench] starting roscore"
roscore >"$OUT/roscore.log" 2>&1 &
PIDS+=($!)
sleep 8

say "[bench] playing ${SECS}s of the bag"
rosbag play --quiet -u "$SECS" "$BAG" >"$OUT/bag.log" 2>&1 &
PIDS+=($!)
sleep 4

say "[bench] starting SLAM half (converter + FAST-LIO2 + exporter)"
roslaunch lidar_slam_bridge mid360_slam_web.launch \
  input_topic:=/livox/lidar \
  custom_msg_pkg:=livox_ros_driver2 \
  map_port:=8766 \
  >"$OUT/slam.log" 2>&1 &
PIDS+=($!)

sleep 25   # IMU init + mapping settle

m0=$(wc -l < "$MAT" 2>/dev/null || echo 0)
t0=$(date +%s)
say "[bench] measuring from t=${t0}s (mat_pre=$m0 lines)"

top -b -n 2 -d 3 >"$OUT/top.txt" 2>&1 &
TP=$!

for t in /livox/lidar /livox/lidar_custom /Odometry /cloud_registered; do
  f="$OUT/hz_$(echo "$t" | tr '/' '_').txt"
  timeout 13 rostopic hz -w 200 "$t" >"$f" 2>&1
  say "--- rate $t"
  tail -2 "$f" | tee -a "$RES"
done

m1=$(wc -l < "$MAT" 2>/dev/null || echo 0)
t1=$(date +%s)
wait $TP 2>/dev/null

say ""
say "================ RESULT (SLAM half) ================"
say "bag seconds requested : $SECS"
say "wall window           : $((t1-t0)) s"
say "mat_pre lines         : $m0 -> $m1 (delta $((m1-m0)))"
say "registered rate       : $(awk -v d=$((m1-m0)) -v t=$((t1-t0)) 'BEGIN{if(t>0)printf "%.2f Hz", d/t; else print "n/a"}')"
say ""
say "--- top (sample 2)"
awk '/^ *PID/{n++} n==2' "$OUT/top.txt" | head -14 | tee -a "$RES"
say ""
say "--- slam.log tail"
tail -14 "$OUT/slam.log" | tee -a "$RES"
say "===================================================="
say "[bench] done; stopping"
