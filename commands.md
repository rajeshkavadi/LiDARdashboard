# Health & Verification Commands — LiDAR + GPS + Pipeline

Run these on the machine hosting the stack (Nano: `~/sayooj/LiDARdashboard`, user `nvidia`; laptop: `/home/rajesh/rviz_web_app`). Nothing here starts or stops the main stack unless explicitly marked **(action)**.

Quick default addresses (MID-360S live mode):

| item | value |
|---|---|
| LiDAR IP | `10.77.77.193` |
| host IP / CIDR | `10.77.77.5/24` |
| interface | Nano: `eth0` · laptop: `enp0s31f6` |
| Nano Wi-Fi/SSH | `192.168.1.105` (user `nvidia`) |
| gpsd | `localhost:2947`, device `/dev/ttyACM0` |
| ports | Flask `5000`, live bridge `8765`, map ingest `8766`, ROS master `11311` |
| session dirs | `~/sayooj/sensor_recording/<YYYY-MM-DD>/<HH-MM-SS>/` |

---

## 0. Environment preflight (run in every new shell)

```bash
cd ~/sayooj/LiDARdashboard          # laptop: cd ~/rviz_web_app

# Strip Python 3 site-packages so ROS Melodic (Python 2) does not crash
source scripts/ros_py2_env.sh
ros_py2_sanitize
source /opt/ros/melodic/setup.bash

# Nano usually needs its FAST-LIO / message workspace sourced for topics only
source ~/mx_ws/devel/setup.bash     # laptop: source ~/pdal_dem/fastlio_ws/devel/setup.bash
```

Check which ROS master you are talking to (a stale root-owned master on 11311 can confuse `rosnode`/`rostopic`):

```bash
echo "ROS_MASTER_URI=$ROS_MASTER_URI"
rostopic list >/dev/null && echo "ROS master OK" || echo "ROS master NOT reachable"
pgrep -af 'rosmaster|roscore' || echo "no ROS master running"
```

---

## 1. Is the LiDAR connected? (network + driver)

### 1.1 Cable / interface / IP

```bash
# Interface state (expect UP and 10.77.77.5/24)
ip -br addr show eth0                    # laptop: enp0s31f6
ip link show eth0

# Routing and neighbour table
ip route get 10.77.77.193
ip neigh show dev eth0

# Can the host reach the sensor?
ping -I eth0 -c 4 10.77.77.193           # laptop: ping -I enp0s31f6 ...
```

Expected: replies, interface `UP`, `10.77.77.5/24` present.

If ping works but no data later, check NetworkManager did not flush the address / restart DHCP:

```bash
nmcli -t -f DEVICE,STATE,CONNECTION device | grep -E 'eth0|enp0s31f6'
journalctl -u NetworkManager --since "10 min ago" --no-pager | tail -40
# start_live.sh normally unmanages the port:
nmcli device status
```

Restore normal desktop networking afterwards with:
```bash
sudo nmcli device set eth0 managed yes   # laptop: enp0s31f6
```

### 1.2 Driver process and launch

```bash
pgrep -af 'livox|roslaunch' || echo "no Livox driver / roslaunch"
rosnode list | grep -i livox || echo "no Livox ROS node"
```

If live mode was started via `scripts/start_live.sh`, the startup log should show:
```text
[live] enp0s31f6 configured with 10.77.77.5/24
[live] LiDAR reachable at 10.77.77.193
[live] discovery broadcast from 10.77.77.5 works
[live] /livox/lidar is publishing frames
```

Broadcast failure (`Detection lidars failed` / `ENETUNREACH`) usually means the host address vanished from the interface or another program (Livox Viewer / second driver) owns the sensor.

### 1.3 LiDAR topics + rates

```bash
rostopic list | grep -Ei 'lidar|imu|livox'

# Message type must be sensor_msgs/PointCloud2 for the dashboard/converter path
rostopic type /livox/lidar
rostopic type /livox/imu

# Rates (10 Hz LiDAR, ~200 Hz IMU)
rostopic hz /livox/lidar -w 100
rostopic hz /livox/imu -w 200

# First message sanity (header stamp + point count / fields)
rostopic echo -n 1 /livox/lidar/header
rostopic echo -n 1 /livox/imu/header
```

Healthy: `/livox/lidar` ~9.9–10.0 Hz, `/livox/imu` ~200 Hz, timestamps advancing.

Common failure: topic registered but 0 Hz → driver connected to no sensor / sensor still booting (~up to 100 s after power-up). No `/livox/lidar` at all → driver not running or wrong topic name.

---

## 2. Is GPS working? (gpsd, receiver, fixes, SBAS)

### 2.1 Device + gpsd

```bash
# USB receiver present?
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
dmesg | tail -20 | grep -iE 'usb|acm|gps|u-blox' || true

# gpsd process and listening socket
pgrep -af gpsd || echo "gpsd NOT running"
ss -tlnp 2>/dev/null | grep ':2947' || echo "port 2947 not listening"

# Direct gpsd stream (5 JSON messages / 10 raw NMEA lines)
timeout 5 gpspipe -w -n 5
timeout 5 gpspipe -r -n 10 | head
```

If gpsd is not running **(action)**:
```bash
sudo systemctl stop gpsd gpsd.socket 2>/dev/null
sudo gpsd -N -n /dev/ttyACM0
```

### 2.2 Fix quality, satellites, SBAS

```bash
# Human-readable satellite/SBAS report (~4 s)
python3 tools/sbas_status.py
python3 tools/sbas_status.py --seconds 15

# Continuous watch: which SBAS satellite is locked / applied
python3 tools/sbaswatch.py 5
```

What to look for:
- `fix_quality`: `1` = GPS only, `2` = SBAS/DGPS corrections **applied** (this is the success indicator).
- `fix_mode`: `3D` (not `2D`/no fix).
- `satellites_used`: several satellites.
- `sbas_prn` / `sbas_system`: e.g. PRN 127/128/132 = GAGAN; `sbas_used` reports `false` even when corrections are applied — trust `fix_quality == 2`.
- No fix yet: `fix_quality 0`, 0 sats, empty lat/lon. Wait for cold start outdoors with clear sky (can take a few minutes).

### 2.3 Is the recorder actually saving GPS?

While a session is recording:

```bash
SESSION=$(ls -dt ~/sayooj/sensor_recording/*/* | head -1); echo "$SESSION"
ls -l "$SESSION"/gps*
tail -3 "$SESSION"/gps.csv
wc -l "$SESSION"/gps_raw.nmea          # run twice: must be increasing
cat "$SESSION"/gps.log
```

`gps.csv` columns of interest: `host_receive_s`, `gps_utc_time`, `latitude_deg`, `longitude_deg`, `altitude_msl_m`, `fix_quality`, `fix_mode`, `satellites_used`, `hdop`, `vdop`, `sbas_prn`, `sbas_system`.

Expected startup line in `recording.log`:
```text
[record] gps: GPS is UP - gpsd connected, ... fix(es) recorded; latest fix: UTC ..., quality 2, 3D, sats ..., SBAS ...
```
Warnings such as `gpsd unavailable`, `NO FIX yet`, or `gps: skipped` mean GPS is not being captured but LiDAR recording continues.

---

## 3. Are all topics / nodes up? (full pipeline)

```bash
# Nodes
rosnode list
# Expect (names depend on launch): livox_ros_driver*, livox_pc2_to_custom,
# laserMapping, slam_web_bridge, lidar_web_bridge (dashboard bridge)

# Topic list
rostopic list

# Rates in one shot
rostopic hz /livox/lidar -w 100
rostopic hz /livox/lidar_custom -w 100
rostopic hz /livox/imu -w 200
rostopic hz /Odometry -w 100
rostopic hz /cloud_registered -w 100
```

| Topic | Healthy rate | Meaning |
|---|---|---|
| `/livox/lidar` | ~10 Hz | raw driver PointCloud2 |
| `/livox/lidar_custom` | ~10 Hz | converter output to FAST-LIO2 |
| `/livox/imu` | ~200 Hz | IMU |
| `/Odometry` | ~10 Hz | FAST-LIO2 pose |
| `/cloud_registered` | ~10 Hz | registered scan in map frame |

Check subscriptions/publishers of individual nodes:

```bash
rosnode info /laserMapping | head -60
rosnode info /livox_pc2_to_custom | head -40
```

---

## 4. Is SLAM following the sensor? (throughput, lag, FAST-LIO2)

```bash
# Which FAST-LIO2 build is selected?
source scripts/fastlio2_ws.sh
ws="$(fastlio2_find_workspace "$PWD")"
echo "workspace: $ws"
echo "message package: $(fastlio2_msg_package "$ws")"
ls -l "$ws/devel/lib/fast_lio/fastlio_mapping"
./scripts/start_slam.sh --check      # validates backend, starts nothing

# FAST-LIO2 state log (rows = registered scans)
tail -3 "$ws/src/FAST_LIO/Log/mat_pre.txt"
wc -l "$ws/src/FAST_LIO/Log/mat_pre.txt"
```

`mat_pre.txt` should advance at ~10 rows/s during live data (for a bag: compare its bag-time span with playback position). Rows advancing much slower than input = estimator falling behind.

Converter / FAST-LIO2 queue and drop messages:

```bash
# In an active recording session:
grep -aE 'No point|skip this scan|buffer full|loop back|dropped|queue' "$SESSION"/slam.log | tail -20
```

### Dashboard status (`/api/status`) — the single best health snapshot

```bash
curl -s http://127.0.0.1:5000/api/status | python3 -m json.tool

# One-shot summary
curl -s http://127.0.0.1:5000/api/status | python3 - <<'PY'
import json, sys
d = json.load(sys.stdin)
c = d.get("cloud", {}); r = d.get("ros", {}); s = d.get("slam", {})
m = d.get("map", {}); dem = d.get("dem", {})
print("bridge_connected:", r.get("bridge_connected"), "lidar_topic:", r.get("topic"),
      "lidar_active:", r.get("lidar_active"))
print("cloud: seq=%s fps=%s points=%s age_s=%s" % (
    c.get("seq"), c.get("fps"), c.get("points"), c.get("last_frame_age_s")))
print("slam: status=%s connected=%s backend=%s pose_age_s=%s lag_s=%s lag_state=%s" % (
    s.get("status"), s.get("connected"), (s.get("meta") or {}).get("backend"),
    s.get("pose_age_s"), s.get("lag_s"), s.get("lag_state")))
print("map: points=%s tiles=%s traj=%s dropped=%s" % (
    m.get("points"), m.get("tiles"), m.get("trajectory_points"), m.get("dropped_points")))
print("dem: status=%s has_grid=%s cells=%s error=%s" % (
    dem.get("status"), dem.get("has_grid"), dem.get("dsm_cells"), dem.get("error")))
print("dem_live:", d.get("dem_live"))
print("tunnel:", d.get("tunnel"))
PY

# Live watch (Ctrl+C to stop)
watch -n 1 'curl -s http://127.0.0.1:5000/api/status | python3 -c "import sys,json;d=json.load(sys.stdin);print(\"cloud\",d[\"cloud\"][\"fps\"],d[\"cloud\"][\"points\"],\"| slam\",d[\"slam\"][\"status\"],d[\"slam\"][\"pose_age_s\"],d[\"slam\"].get(\"lag_s\"),\"| map\",d[\"map\"][\"points\"],\"| dem\",d[\"dem\"][\"status\"],d[\"dem\"][\"dsm_cells\"],d[\"dem\"][\"error\"])"'
```

What healthy looks like:
- `cloud.fps` ≈ 10, `cloud.points` ~20,000, `last_frame_age_s` < 0.5 s, `artifacts/ros/lidar_active: true`
- `slam.status: mapping` (not `offline`), `pose_age_s` ~0.1 s, `lag_state: ok` (steady lag ≈ −0.1 s is normal; large positive/growing lag = FAST-LIO2 cannot keep up)
- `map.points`, `map.tiles`, `map.trajectory_points` increasing; `dropped_points` small/zero
- `dem.status: ready`, `has_grid: true`, `error: null`, `dsm_cells` increasing
- `slam.meta.backend` should say `fastlio2`

Read-only stack tools:

```bash
./tools/live_check.sh                 # checks running live stack (does not start/stop anything)
./tools/live_check.sh --record /tmp/livecheck.bag
./tools/nano_probe.sh                 # delivered vs registered scans + CPU split (Nano)
```

---

## 5. Recording health (standalone recorder)

### 5.1 Processes / ports / files

```bash
# Processes
pgrep -af 'fastlio_mapping|livox_pc2_to_custom|record_session|record_gps|rosbag|livox_ros' || true
pgrep -af 'app.py|ros_bridge|incremental_dsm|dem_service' || true

# Ports
ss -tlnp 2>/dev/null | grep -E ':(5000|8765|8766|11311)\b'
```

During a recording:

```bash
SESSION=$(ls -dt ~/sayooj/sensor_recording/*/* | head -1); echo "$SESSION"
ls -lh "$SESSION"
tail -5 "$SESSION"/index.csv
tail -5 "$SESSION"/health.csv
tail -20 "$SESSION"/recording.log
tail -10 "$SESSION"/dsm_incremental.log 2>/dev/null
cat "$SESSION"/.dsm_incremental/worker_status.json 2>/dev/null
```

Chunk integrity quick check (PCD header `POINTS` must match body size: file size = header + POINTS × 16 bytes for x/y/z/intensity float32):

```bash
python3 - "$SESSION" <<'PY'
import glob, os, sys
for p in sorted(glob.glob(os.path.join(sys.argv[1], "chunk_*.pcd"))):
    head = b""
    with open(p, "rb") as f:
        while b"DATA" not in head:
            head += f.readline()
        hdr = len(head)
    body = os.path.getsize(p) - hdr
    pts = next(int(l.split()[1]) for l in head.decode().splitlines() if l.startswith("POINTS"))
    print(os.path.basename(p), "points=%d" % pts,
          "expected_bytes=%d" % (pts * 16), "actual_body=%d" % body,
          "OK" if body == pts * 16 else "MISMATCH")
PY
```

Healthy live recorder (from `health.csv` / `final_report.txt`):
- chunks appear every ~60 s (`chunk_0000.pcd`, …), size growing
- queue drops `0`, late rows `0`, lag ≈ −0.1 s, `cloud_hz` ~10, `imu_hz` ~200, `odom_hz` ~10
- `gps.csv` rows increasing
- disk free above `--min-free-gb` (watchdog stops recording if below)

After Ctrl+C:

```bash
cat "$SESSION"/final_report.txt          # verdict PASS / WARN / FAIL + per-chunk table
cat "$SESSION"/session.json | python3 -m json.tool | less
ls -lh "$SESSION"/dsm_geo.* "$SESSION"/.dsm_incremental/dsm_live.* 2>/dev/null
```

`final_report.txt` is the fastest answer to "did the recording go well?" — it reports PASS/WARN/FAIL per check (rates, drops, PCD headers, timestamps, lag, CPU temp, disk). Must-have in `session.json`: `status` = `complete`, `errors` = `[]`, `slam.message_package` matches the machine (`livox_ros_driver` laptop / `livox_ros_driver2` Nano), `slam.binary` points to the verified workspace.

Rebuild the report at any time without changing data:
```bash
python3 scripts/record_report.py "$SESSION"
```

Re-run / recover DSM on a finished session:
```bash
python3 tools/incremental_dsm.py "$SESSION" --finalize
# or batch:
python3 tools/post_record_dsm.py "$SESSION"
```

---

## 6. General system health

```bash
# CPU / memory / swap / load
top -b -n1 -o %CPU | head -20
free -h
uptime

# Disk (recordings fill the SD card at ~19 GB/h; keep > 1 GB free)
df -h / ~
du -sh ~/sayooj/sensor_recording/*

# Nano power mode + CPU cores (MAXN = 4 cores ~10 Hz; 5 W = 2 cores ~7.7-8.5 Hz)
nvpmodel -q
nproc
cat /sys/devices/system/cpu/online

# Temperature / CPU frequency
for z in /sys/devices/virtual/thermal/thermal_zone*/temp; do
  printf '%s: ' "$z"; echo "$(( $(cat "$z") / 1000 )) C"
done
cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq

# Clock (Mid-360 without GPS/PTP sync uses host clock for ROS stamps)
date -u
timedatectl 2>/dev/null | head -8
```

On a fresh / overloaded Nano, change power mode only when you intend to **(action)**:
```bash
sudo nvpmodel -m 0      # MAXN (4 cores)
nvpmodel -q
```

### Logs to inspect on failure

```bash
ls -t ~/.ros/log | head          # ROS run logs; latest dir has per-node logs
# Active session logs:
tail -50 "$SESSION"/slam.log
tail -50 "$SESSION"/driver.log
tail -50 "$SESSION"/recorder.stdout.log
tail -50 "$SESSION"/recording.log
tail -30 "$SESSION"/gps.log
grep -aiE 'error|traceback|failed|crash|exception' "$SESSION"/*.log | tail -40
```

A dashboard stack started in a terminal writes logs to that terminal (or wherever you redirected it); for the recorder everything is in the session folder.

---

## 7. Fast triage table

| Symptom | First checks |
|---|---|
| Dashboard shows nothing / 0 fps | §1 network + driver, `rostopic hz /livox/lidar`, `cloud.bridge_connected` in `/api/status`, port 8765 |
| Topic exists but 0 Hz | sensor still booting / wrong driver config / another client owns sensor (§1.1–1.2) |
| `slam.status: offline` | `./scripts/start_slam.sh --check`, workspace/binary exists, `rosnode list` has `laserMapping` + `slam_web_bridge`, Python 3 packages in `PYTHONPATH` (§0) |
| SLAM mapping but map lags / grows slowly | `rostopic hz /livox/lidar_custom /Odometry`, `mat_pre.txt` row rate, `slam.lag_s`, Nano power mode (MAXN), CPU (`fastlio_mapping` saturated?) |
| Map looks like a tornado/spiral | builtin backend used, or looping a bag with FAST-LIO2 without restart, or broken timeline (`SLAM_BACKEND=fastlio2`, do not loop bag with stateful SLAM) |
| DSM empty / `has_grid: false` | `dem_service` process running, `dem.error` in `/api/status`, map ingest receiving poses/tiles, wait for 2 s flush |
| GPS files missing / no rows | gpsd running on 2947, receiver on `/dev/ttyACM0`, `tools/sbas_status.py`, `gps.log`, `RECORD_NO_GPS`/`--no-gps` not set |
| GPS has rows but no fix | cold start, antenna view of sky, `fix_quality=0`, check `gpspipe -w` |
| GeoTIFF rotated in QGIS | stationary session default heading is 270°; re-run with `--deg` or move ≥3 m so `trajectory_fit` works; don't rotate in QGIS |
| Recording session has zero chunks | consume the log: input type/publisher check, preflight (port/use_sim_time/rosbag play), `session.log`; delete empty session dir |
| `start_live.sh` appears to hang | it should exit 0 if a driver is already publishing; check `pgrep -af livox`; stale processes: kill via PIDs, not `pkill -f` matching the shell |
| Ports already in use | `ss -tlnp | grep -E ':5000|:8765|:8766'`, stop old stack PIDs before restart |
| Recording stops suddenly | `df -h` (disk watchdog), `grep WARNING recording.log`, CPU temp, power mode |
