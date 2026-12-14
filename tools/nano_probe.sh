#!/usr/bin/env bash
# Read-only FAST-LIO2 / pipeline probe.
#
# Answers one question on the machine it runs on: how many LiDAR scans per
# second actually reach FAST-LIO2, how many it registers, and where the CPU
# goes. It starts nothing, stops nothing and writes nothing except stdout.
#
# Usage (on the Nano, with the stack already running):
#   ./tools/nano_probe.sh                 # default port 5000, 15 s per topic
#   PORT=8080 DUR=20 ./tools/nano_probe.sh
#   ./tools/nano_probe.sh --no-ros        # only host + /api/status
#
# Paste the whole output back; it is designed to be compared field by field
# against the laptop numbers in AGENTS.md (2026-12-14 section).
set -u

PORT=${PORT:-5000}
DUR=${DUR:-15}
WITH_ROS=1
[ "${1:-}" = "--no-ros" ] && WITH_ROS=0

HAVE() { command -v "$1" >/dev/null 2>&1; }
hr() { printf '\n== %s\n' "$1"; }

hr "host"
printf 'date            %s\n' "$(date -Is 2>/dev/null || date)"
printf 'hostname        %s\n' "$(hostname 2>/dev/null)"
printf 'kernel/arch     %s %s\n' "$(uname -r 2>/dev/null)" "$(uname -m 2>/dev/null)"
if HAVE nproc; then printf 'nproc           %s\n' "$(nproc)"; fi
if [ -r /sys/devices/system/cpu/online ]; then
  printf 'cpu online      %s\n' "$(cat /sys/devices/system/cpu/online)"
fi
if [ -r /proc/cpuinfo ]; then
  printf 'cpu model       %s\n' "$(awk -F': ' '/model name/{print $2; exit}' /proc/cpuinfo)"
fi
for c in 0 1 2 3; do
  f=/sys/devices/system/cpu/cpu$c/cpufreq/scaling_cur_freq
  [ -r "$f" ] && printf 'cpu%s cur MHz     %s\n' "$c" "$(( $(cat "$f") / 1000 ))"
done
if HAVE free; then free -m | sed 's/^/mem             /'; fi
df -h / 2>/dev/null | sed 's/^/disk            /'
df -h "$HOME" 2>/dev/null | tail -1 | sed 's/^/disk home       /'

hr "thermal (throttling check)"
for z in /sys/devices/virtual/thermal/thermal_zone*/temp; do
  [ -r "$z" ] || continue
  n=$(basename "$(dirname "$z")")
  t=$(cat "$z" 2>/dev/null)
  case "$t" in ''|*[!0-9]*) continue;; esac
  printf '%-16s %s C\n' "$n" "$(( t / 1000 ))"
done
if HAVE tegrastats; then
  timeout 3 tegrastats --interval 1000 2>/dev/null | head -3 | sed 's/^/tegrastats      /'
fi

hr "processes (top 10 by CPU, 1 s sample)"
if HAVE top; then
  top -b -n2 -d1 2>/dev/null | awk '/^ *PID/{n++} n==2' | head -12
else
  ps -eo pid,pcpu,pmem,rss,comm --sort=-pcpu 2>/dev/null | head -12
fi

hr "pipeline processes (RSS + CPU lifetime)"
ps -eo pid,pcpu,rss,etime,args 2>/dev/null \
  | grep -Ei 'fastlio|laserMapping|livox_pc2_to_custom|slam_web_bridge|ros_bridge|dem_service|app\.py|rosmaster|roslaunch|rosbag' \
  | grep -v grep | sed 's/^/  /' | cut -c1-160

hr "dashboard /api/status (port $PORT)"
if HAVE curl; then
  curl -s -m 5 "http://127.0.0.1:$PORT/api/status" > /tmp/nano_status.json 2>/dev/null
  if [ -s /tmp/nano_status.json ]; then
    if HAVE python3; then
      python3 - <<'PY' 2>/dev/null || head -c 2000 /tmp/nano_status.json
import json
d = json.load(open('/tmp/nano_status.json'))
def show(name, keys):
    b = d.get(name)
    if not isinstance(b, dict):
        return
    print('%-6s %s' % (name, ' '.join('%s=%s' % (k, b[k]) for k in keys if k in b)))
show('cloud', ['fps', 'points', 'frame_bytes', 'total_frames', 'last_frame_age_s'])
show('slam',  ['status', 'connected', 'pose_age_s', 'drop_count', 'dropped'])
show('map',   ['points', 'tiles', 'dropped_points', 'trajectory_points',
               'trajectory_length_m', 'max_points', 'reset_count', 'updated_age_s'])
show('dem',   ['status', 'dsm_cells', 'batches', 'flush_ms_p95',
               'publish_latency_p95_s', 'error', 'geotiff_error'])
slam = d.get('slam') or {}
if isinstance(slam.get('meta'), dict):
    print('slam.meta', slam['meta'])
PY
    else
      head -c 2000 /tmp/nano_status.json; echo
    fi
  else
    echo "no answer on 127.0.0.1:$PORT (is the dashboard on another port? try PORT=...)"
  fi
else
  echo "curl not available; skipping"
fi

if [ "$WITH_ROS" = 0 ]; then
  hr "ROS probe skipped (--no-ros)"
  exit 0
fi

hr "ROS environment"
REPO=$(cd "$(dirname "$0")/.." 2>/dev/null && pwd)
# ROS Melodic tools are Python 2; strip Python-3 site-packages from PYTHONPATH.
if [ -r "$REPO/scripts/ros_py2_env.sh" ]; then
  # shellcheck disable=SC1091
  . "$REPO/scripts/ros_py2_env.sh" >/dev/null 2>&1 || true
fi
if [ -f /opt/ros/melodic/setup.bash ]; then
  # shellcheck disable=SC1091
  . /opt/ros/melodic/setup.bash >/dev/null 2>&1 || true
fi
printf 'ROS_MASTER_URI  %s\n' "${ROS_MASTER_URI:-<unset>}"
if ! HAVE rostopic; then
  echo "rostopic not found; cannot measure topic rates (source /opt/ros/melodic/setup.bash)"
  exit 0
fi
if ! timeout 5 rosnode list >/dev/null 2>&1; then
  echo "no reachable ROS master at ${ROS_MASTER_URI:-http://localhost:11311}"
  exit 0
fi

hr "topic rates (${DUR}s each)"
for t in /livox/lidar /livox/lidar_custom /Odometry /cloud_registered /cloud_registered_body; do
  if ! timeout 5 rostopic type "$t" >/dev/null 2>&1; then
    printf '%-26s <not published>\n' "$t"
    continue
  fi
  out=$(timeout "$DUR" rostopic hz -w 15 "$t" 2>&1 | tail -2 | tr '\n' ' ')
  printf '%-26s %s\n' "$t" "${out:-<no data in ${DUR}s>}"
done

hr "points per frame"
for t in /livox/lidar /livox/lidar_custom; do
  timeout 5 rostopic type "$t" >/dev/null 2>&1 || continue
  w=$(timeout 8 rostopic echo -n1 "$t/width" 2>/dev/null | head -1)
  h=$(timeout 8 rostopic echo -n1 "$t/height" 2>/dev/null | head -1)
  printf '%-26s width=%s height=%s\n' "$t" "${w:-?}" "${h:-?}"
done

hr "FAST-LIO2 internal counters"
if [ -r "$HOME/mx_ws/src/FAST_LIO/Log/mat_pre.txt" ]; then
  f="$HOME/mx_ws/src/FAST_LIO/Log/mat_pre.txt"
elif [ -n "${FASTLIO_WS:-}" ] && [ -r "$FASTLIO_WS/src/FAST_LIO/Log/mat_pre.txt" ]; then
  f="$FASTLIO_WS/src/FAST_LIO/Log/mat_pre.txt"
else
  f=$(ls -1 "$HOME"/*/src/FAST_LIO/Log/mat_pre.txt 2>/dev/null | head -1)
fi
if [ -n "${f:-}" ] && [ -r "$f" ]; then
  printf 'mat_pre         %s\n' "$f"
  awk 'NR==1{t0=$1} {t1=$1; n++} END{if(n>1) printf "states=%d  span=%.1fs  rate=%.3f Hz\n", n, t1-t0, (n-1)/(t1-t0)}' "$f"
else
  echo "mat_pre.txt not found (FAST-LIO2 was not started from a workspace with Log/)"
fi

hr "done"
echo "Compare 'topic rates' and 'map' with the laptop reference in AGENTS.md."
