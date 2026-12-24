# LiDAR Live - Livox Mid-360 web dashboard, standalone recorder, and DSM

This repository contains a complete toolkit for a Livox Mid-360 / Mid-360S LiDAR:

1. **Live dashboard** - a read-only web page that shows the live point cloud, the
   SLAM global map and trajectory, and an incremental Digital Surface Model
   (DSM) on a map.
2. **Standalone recorder** - records raw sensor data (PCD + IMU + odometry +
   GPS) to disk on a laptop or a Jetson Nano. It runs without the full
   dashboard and produces a quality report when stopped.
3. **Post-recording DSM** - turns a finished recording into a georeferenced
   GeoTIFF surface model, with a JSON metadata file and two PNG previews. This
   runs automatically when a live recording stops, and can also be run by hand
   on any finished session.

The software is built for Ubuntu 18.04 (ROS Melodic, Python 2 for ROS nodes,
Python 3 for the web backend and DSM tools). It runs on x86-64 laptops and on
aarch64 Jetson Nano boards. No GPU is required.

There is no DTM (bare-earth) processing in the pipeline: no PDAL, no SMRF, no
ground classification. The surface product is a DSM: the highest robust
surface per 0.5 m cell (terrain, vehicles, walls, roofs, tree canopy).

---

## Table of contents

1. [What you can do](#1-what-you-can-do)
2. [Requirements and install](#2-requirements-and-install)
3. [Build FAST-LIO2](#3-build-fast-lio2)
4. [Quick start](#4-quick-start)
5. [Machine profiles and local configuration](#5-machine-profiles-and-local-configuration)
6. [The live dashboard](#6-the-live-dashboard)
7. [The standalone recorder](#7-the-standalone-recorder)
8. [Georeferenced DSM from a session](#8-georeferenced-dsm-from-a-session)
9. [DSM in the web UI during recording](#9-dsm-in-the-web-ui-during-recording)
10. [How the live pipeline works](#10-how-the-live-pipeline-works)
11. [Output files and formats](#11-output-files-and-formats)
12. [Tools reference](#12-tools-reference)
13. [Tests and benchmarks](#13-tests-and-benchmarks)
14. [Troubleshooting](#14-troubleshooting)
15. [GPS and SBAS](#15-gps-and-sbas)
16. [Known limitations and security](#16-known-limitations-and-security)

---

## 1. What you can do

Three common workflows, each with its own entry point:

| I want to... | Command |
| --- | --- |
| Watch the LiDAR live in the browser and build a map + DSM | `sudo ./scripts/start_all.sh --live` |
| Replay a recorded bag in the browser | `./scripts/start_all.sh /path/to/file.bag` |
| Replay a folder of clips | `./scripts/start_all.sh --file /path/to/folder` |
| Record the physical sensor to disk (with GPS and DSM) | `sudo ./scripts/start_record.sh --nano --live` |
| Process a finished recording into a GeoTIFF DSM | `python3 tools/post_record_dsm.py <session_dir>` |

If you are new to the project, read sections 2 to 4, then pick the workflow you
need.

---

## 2. Requirements and install

### Hardware

| Item | Value |
| --- | --- |
| LiDAR | Livox Mid-360 / Mid-360S |
| Sensor address / host address | `10.77.77.193` / `10.77.77.5/24` |
| Sensor Ethernet port | dedicated NIC, `enp0s31f6` on the laptop, `eth0` on the Nano |
| GPS (optional) | u-blox 7 on `/dev/ttyACM0`, served by `gpsd` on `localhost:2947` |
| Host | Ubuntu 18.04.6 LTS, x86-64 laptop or aarch64 Jetson Nano |
| GPU | not required |

The LiDAR must be on its own Ethernet interface (not Wi-Fi). The scripts
configure that interface automatically and stop NetworkManager from fighting
with the static address. Only one program may talk to the sensor at a time -
close Livox Viewer and any other driver before starting.

### Software

ROS Melodic (Python 2.7 nodes):

```bash
sudo apt install -y ros-melodic-ros-base ros-melodic-rosbag ros-melodic-tf \
                    ros-melodic-sensor-msgs ros-melodic-nav-msgs \
                    python-numpy python-scipy
```

Python 3 web and DSM dependencies (user install, no root):

```bash
python3 -m pip install --user -r requirements.txt
```

Notes:

- `tifffile==2020.9.3` is pinned on purpose. It is the last release that works
  on Python 3.6; do not upgrade it on Ubuntu 18.04 / JetPack 4.x.
- `pdal` is not needed and should not be installed for the DSM pipeline.
- Cloudflare Tunnel is optional. Set `NO_TUNNEL=1` to skip it. If `cloudflared`
  is not installed the tunnel is simply reported as unavailable.
- On the Jetson Nano, activate the Python 3 venv (`source ~/venvs/mx/bin/activate`)
  or let the nano profile point to `/home/nvidia/venvs/mx/bin/python3`. The ROS
  scripts strip Python 3 entries from `PYTHONPATH` automatically before sourcing
  ROS, so an activated venv cannot break `roscore`/`rosbag`/`rospy`.

### ROS environment

All scripts source `/opt/ros/melodic/setup.bash` themselves and put the current
directory first on `ROS_PACKAGE_PATH`. You do not need to source ROS in your
shell. If you run `rosrun`/`roslaunch` by hand, source it first.

---

## 3. Build FAST-LIO2

FAST-LIO2 is the SLAM estimator. The checkout at `slam_ws/src/FAST_LIO` is not
a git submodule of this repository, and upstream hardcodes a Debug build. The
repository tracks a patch to make a Release build work; without it the mapping
node runs 2-3 times slower.

```bash
cd slam_ws/src/FAST_LIO
git apply ../../../patches/fast_lio_release.patch

cd ../..
source /opt/ros/melodic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

Verify the result:

```bash
grep CMAKE_BUILD_TYPE slam_ws/build/CMakeCache.txt   # must say Release
ls -l slam_ws/devel/lib/fast_lio/fastlio_mapping
```

On machines where the build already lives in another workspace (for example
`~/pdal_dem/fastlio_ws` on the laptop or `~/mx_ws` on the Jetson), you do not
need to rebuild in this repository. The scripts find a workspace in this order:

1. `$FASTLIO_WS`
2. `$LIVOX_WS`
3. `<repo>/slam_ws`
4. `~/mx_ws`
5. `~/ws_livox`
6. any workspace under `$HOME` containing `devel/lib/fast_lio/fastlio_mapping`
   (shallow search)

A candidate only counts when both `devel/lib/fast_lio/fastlio_mapping` is
executable and `devel/setup.bash` exists. Check what will be selected without
starting anything:

```bash
./scripts/start_slam.sh --check
```

See `patches/README.md` for the patch details and the exact upstream revision.

---

## 4. Quick start

Every command below is run from the repository root:

```bash
cd /path/to/rviz_web_app
```

### 4.1 Live dashboard with the physical sensor

```bash
sudo ./scripts/start_all.sh --live
```

This starts the Livox driver (and configures the sensor NIC), the Flask web
backend, the live cloud bridge, FAST-LIO2, the map exporter and the DSM worker.
Open the printed URL (default `http://127.0.0.1:5000/`, or `http://<lan-ip>:5000/`
from another machine on the same network). Press Ctrl+C in the terminal to stop
everything.

### 4.2 Replay a bag in the dashboard

```bash
./scripts/start_all.sh /path/to/recording.bag
```

The whole stack starts, the bag plays once, and everything stops when the bag
ends. The default SLAM backend is FAST-LIO2.

### 4.3 Replay a folder of clips

```bash
./scripts/start_all.sh --file /path/to/folder
```

If the folder contains several short bags they are stitched into one continuous
timeline first, so the map and DSM do not see a time jump between clips. Use
`--file --follow` only for a folder that is still being written.

### 4.4 Record the physical sensor to disk

On the Jetson Nano:

```bash
sudo ./scripts/start_record.sh --nano --live
```

On the laptop:

```bash
sudo ./scripts/start_record.sh --live
```

Stop with Ctrl+C. The recorder closes the current chunk, writes
`final_report.txt`, runs the post-recording DSM automatically (when GPS was
recorded) and shuts everything down. See section 7 for details.

### 4.5 CPU-only test without a sensor (replay into the recorder)

If no sensor is attached you can still exercise the full recording path with a
bag. The run stops when the bag ends:

```bash
./scripts/start_record.sh --replay /path/to/bag.bag --no-web
```

---

## 5. Machine profiles and local configuration

Hardware-specific settings live in profiles, not in the code:

| Profile | File | Used for |
| --- | --- | --- |
| `laptop` | `scripts/profiles/laptop.env` | x86-64 machine (auto-detected) |
| `nano` | `scripts/profiles/nano.env` | Jetson Nano: `FASTLIO_WS=~/mx_ws`, `LIVOX_IFACE=eth0`, `LIDAR_PYTHON3=~/venvs/mx/bin/python3` |

Selection order:

1. an explicit `--nano` / `--laptop` / `--profile=<name>` argument
2. the `LIDAR_PROFILE` environment variable (`laptop`, `nano`, `auto`)
3. automatic detection: aarch64/arm64 selects `nano`, everything else `laptop`

The chosen profile is printed at startup. A value already set in the shell
always wins over a profile value.

You can pin machine-local values in `~/.config/lidar_dashboard.env` (only
`KEY=VALUE` lines; no shell code). Allowed keys:

```
ALLOW_BUILTIN_LIVE ALLOW_DEBUG_BUILD DESKEW FASTLIO_WS IMU_TOPIC
LIDAR_PYTHON3 LIDAR_TOPIC LIVOX_HOST_CIDR LIVOX_HOST_IP LIVOX_IFACE
LIVOX_IP LIVOX_NM_UNMANAGE LIVOX_READY_TIMEOUT LIVOX_WS
LIVOX_WS_SETUP LOOP_CLOSURE SLAM_BACKEND
```

Example:

```
FASTLIO_WS=/home/rajesh/pdal_dem/fastlio_ws
```

Common environment variables:

| Variable | Meaning |
| --- | --- |
| `SLAM_BACKEND` | `fastlio2` (default), `builtin` (drifting ICP fallback), `external` |
| `FASTLIO_WS` | pin the FAST-LIO2 workspace |
| `LOOP_CLOSURE=1` | enable the optional pose-graph loop-closure backend (default off) |
| `NO_TUNNEL=1` | skip the Cloudflare Tunnel |
| `NO_DEM=1`, `NO_SLAM=1`, `NO_BRIDGE=1` | leave that component out of `start_all.sh` |
| `BAG_LOOP=--loop` | loop the bag; do not use it with a stateful SLAM backend |
| `BAG_RATE=0.6` | slow down bag playback for a slower machine |
| `LIVOX_IP`, `LIVOX_HOST_IP`, `LIVOX_IFACE`, `LIVOX_HOST_CIDR` | override sensor network values |
| `LIVOX_NM_UNMANAGE=0` | leave NetworkManager alone |
| `DSM_RESOLUTION`, `DSM_FLUSH_S`, `DSM_CORRIDOR_M` | live DSM tuning (defaults 0.5, 2, 30) |
| `LIDAR_WEB_PORT`, `LIDAR_WEB_HOST` | dashboard port (5000) and bind address (0.0.0.0) |

`./scripts/start_all.sh --help` and `./scripts/start_record.sh --help` list the
full set.

---

## 6. The live dashboard

### 6.1 One command

```bash
# physical sensor (configures the NIC, starts the Livox driver)
sudo ./scripts/start_all.sh --live

# a bag, played once; the stack stops when the bag ends
./scripts/start_all.sh /path/to/recording.bag

# a recording folder (one bag or several clips, stitched)
./scripts/start_all.sh --file /path/to/folder

# Jetson Nano profile explicitly
./scripts/start_all.sh --nano --live
```

`start_all.sh` starts, in order: Flask dashboard, Cloudflare tunnel (unless
disabled), DSM worker, ROS master, Livox driver or bag playback, FAST-LIO2
(with the converter and exporter), and the live cloud bridge. It stops all of
them when the bag ends or on Ctrl+C.

`start_all.sh` refuses to start if port 5000, 8766 or 8765 is already in use,
so a restart never silently attaches to an old backend.

### 6.2 Terminal by terminal

Use separate terminals, in this order. Source ROS in each one first:

```bash
source /opt/ros/melodic/setup.bash
cd /path/to/rviz_web_app
```

| # | Component | Command |
| --- | --- | --- |
| 1 | ROS master | `roscore` |
| 2 | Web backend | `./scripts/start_web.sh` |
| 3 | SLAM (converter + FAST-LIO2 + exporter) | `./scripts/start_slam.sh` |
| 4 | Bag replay | `./scripts/play_bag.sh /path/to/file.bag` |
| 4' | or live sensor | `./scripts/start_live.sh` (needs root for the NIC) |
| - | Live cloud bridge | `./scripts/start_bridge.sh` |
| - | DSM worker | `./scripts/start_dem.sh` |

Playback may start before or at the same time as SLAM; the nodes auto-detect
their topics. `start_all.sh` already runs this sequence in the right order.

### 6.3 Individual components

```bash
./scripts/start_web.sh                       # Flask only
./scripts/start_dem.sh --resolution 0.5      # DSM worker only
./scripts/start_slam.sh                      # SLAM stack (FAST-LIO2 by default)
SLAM_BACKEND=external SLAM_NAME=fast-lio2 ./scripts/start_slam.sh
                                             # exporter against a node you started
./scripts/start_bridge.sh                    # live cloud bridge for /ws/points
./scripts/play_bag.sh <bag>                  # one pass, no loop
./scripts/start_live.sh --dry-run            # show the live network/config plan
./scripts/start_slam.sh --check              # workspace + binary + launch check
```

### 6.4 The browser UI

Views:

- FRONT, BACK, LEFT, RIGHT: fixed perspective views from the LiDAR origin.
- TOP: overhead orthographic map with 5 m range rings.
- FREE VIEW: orbit camera (mouse drag, wheel zoom, right-drag pan).

Colour modes:

- Height: z relative to the sensor, adaptive min/max.
- Intensity: raw per-point intensity / 255.
- Distance: 3-D range from the sensor, scaled to a smoothed 99th percentile.

Wheel zoom works in every fixed view (perspective views narrow the FOV, TOP
scales its zoom). Every view change resets zoom to 1. The max-points selector
caps the number of rendered points per frame in the browser.

The DSM tab shows the live DSM height map; quads whose corner elevation differs
by more than 1.5 m are skipped so a no-data edge cannot stretch into a spike.

### 6.5 Dashboard status and lag

`/api/status` reports the health of every component: `cloud.*`, `slam.*`,
`map.*`, `dem.*`. Useful fields:

- `slam.pose_age_s`: wall-clock age of the last odometry message.
- `slam.lag_s`: newest `/livox/lidar` stamp minus newest `/Odometry` stamp.
  0.1 s is healthy; above 1 s sets `lag_warning`. A bag played slower than real
  time is not reported as lag.
- `slam.lag_state`: `ok`, `behind` or `unknown` (for example after a bag loop or
  clock jump).
- `dem.dsm_cells`, `dem.batches`, `dem.error`, `dem.geotiff_error`.

FAST-LIO2 queue sizes:

- Live mode passes a LiDAR queue of 3 and an internal buffer cap of 3, so stale
  scans are dropped instead of hoarded. Drops are logged.
- Bag playback keeps the large queue (200000) and no buffer cap so every scan
  can be processed. On a slow machine slow the bag instead:
  `BAG_RATE=0.6 ./scripts/start_all.sh <bag>`.
- The IMU queue stays large on purpose: dropping IMU samples corrupts the
  inertial integration.

### 6.6 Dashboard exports

While the dashboard is running:

- `GET /api/status` - JSON status
- `GET /api/map/export.pcd` - current global map (PCD)
- `GET /api/map/export.trajectory` - trajectory CSV of x, y, z
- `GET /api/dem/export.tif` - live DSM GeoTIFF
- `GET /api/dem/export.json` - DSM metadata

### 6.7 Serving cost

The Flask backend is IO-bound, not CPU-bound. With the real protocols fed at
live rates and all three WebSockets plus a 1 Hz status poll connected, it used
7.2 percent of one core on a 4-core laptop. Two earlier causes were fixed:
`/ws/points` busy-waited on idle frames, and `/api/status` scanned `/proc` twice
per request. The map snapshot now reuses pre-encoded tile messages, and event
logs are bounded.

---

## 7. The standalone recorder

`scripts/start_record.sh` records the sensor to disk without the full
dashboard. It starts the Livox driver, the converter and FAST-LIO2, one
recording node, and optionally the stripped-down live web UI. It never starts
RViz, the map exporter, the map ingest (port 8766), the DSM worker service or
the built-in ICP backend.

### 7.1 Commands

```bash
# field recording on the Jetson Nano
sudo ./scripts/start_record.sh --nano --live

# field recording on the laptop
sudo ./scripts/start_record.sh --live

# also save a raw ROS bag of /livox/lidar, /livox/imu, /Odometry
sudo ./scripts/start_record.sh --nano --live --bag

# stationary sensor: state the heading if the default is not right
sudo ./scripts/start_record.sh --nano --live --deg=270

# without GPS logging, or without the post-record DSM
sudo ./scripts/start_record.sh --nano --live --no-gps
sudo ./scripts/start_record.sh --nano --live --no-dsm

# without the web UI (or set NO_TUNNEL=1 to keep it local only)
sudo ./scripts/start_record.sh --nano --live --no-web

# no sensor attached: validation replay through the same path
./scripts/start_record.sh --replay /path/to/livox.bag --no-web
```

Run as your normal user. Only the sensor NIC setup uses `sudo -n` internally.
A root run is supported for compatibility (files are chowned back) but is not
recommended.

### 7.2 Options

| Option | Default | Meaning |
| --- | --- | --- |
| `--nano` / `--laptop` / `--profile=<name>` | platform | machine profile |
| `--bag` | off | also record a raw rosbag of LiDAR, IMU and odometry |
| `--chunk-seconds <s>` | 60 | length of each PCD/CSV chunk |
| `--queue-size <n>` | 40 | base queue scale: imu=100n, odom=10n, cloud=max(4, n/2) |
| `--queue-imu/-odom/-cloud <n>` | from scale | override one queue depth in messages |
| `--reorder-seconds <s>` | 5 | keep a chunk open this long for delayed IMU/odometry |
| `--input-format auto\|pointcloud2\|custommsg` | auto | input path; `auto` uses the converter unless the driver already publishes the CustomMsg type the FAST-LIO2 build expects |
| `--pointcloud2` / `--custommsg` | - | force one input path |
| `--min-free-gb <g>` | 1 | stop recording below this free disk space |
| `--session-root <dir>` | `~/sayooj/sensor_recording` | where sessions are created |
| `--no-web` | off | do not start the web UI, bridge or tunnel |
| `--no-email` | off | do not email the links (`RECORD_EMAIL=0`); the Cloudflare URL is still printed |
| `--no-gps` | off | do not record GPS (GPS is skipped in replay anyway) |
| `--no-dsm` | off | do not run the incremental or batch DSM |
| `--deg <degrees>` | calibrated default | compass heading of LiDAR forward (+Y in the SLAM map), degrees clockwise from true north |
| `--replay <bag>` | - | validation only: feed a bag instead of the sensor |
| `-h`, `--help` | - | print all options and environment variables |

Exit status: 0 clean stop, 130 Ctrl+C (SIGINT), 143 SIGTERM, 1 recording
failure, 2 bad invocation or failed preflight. Exit 130/143 still means the
recording was finalized cleanly - check the `RESULT` line and
`final_report.txt`.

### 7.3 What happens during recording

1. The script validates the environment: ROS, Python 3 with Flask, free web
   and ingest ports, FAST-LIO2 workspace and Release build, and that the
   backend is FAST-LIO2.
2. It starts the GPS logger in live mode (unless `--no-gps`), attaching to
   `gpsd` and writing `gps_raw.nmea` and `gps.csv` for the whole session.
3. It starts the LiveLiDAR driver (unless one is already publishing) and waits
   for real LiDAR and IMU messages.
4. It starts FAST-LIO2, verifies the running `/laserMapping` binary path and
   the topic message types, then starts the recorder node.
5. In live mode, a low-priority incremental DSM worker (`nice 19`, idle I/O,
   single-threaded BLAS) starts summarising each closed chunk while recording
   continues. It also writes an approximate live DSM snapshot for the web UI.
6. The stripped-down web UI starts (unless `--no-web`) and prints the local,
   same-LAN and Cloudflare tunnel URLs. When the Cloudflare URL is ready it is
   also emailed to the addresses in `recivers/` if `email_credentials` has a
   sender address and app password (see section 7.8).
7. Every 30 s a progress line shows scans (registered / input), FAST-LIO2 lag,
   and GPS fix/SBAS status, plus edge-triggered warnings for queue overflow,
   0 Hz topics, lag, high CPU temperature or low disk. When the LiDAR link
   recovers after a cable drop and input, registered scans and IMU are flowing
   again, a single `LiDAR link restored ... Everything is up and working`
   notice is printed. Each completed chunk is logged with its GPS/SBAS summary
   for that chunk's time window.

The `RECORDING STARTED` banner prints only after the first chunk file exists,
so you know data is actually going to disk.

### 7.4 Stopping and the final report

Press Ctrl+C. The shutdown order is:

1. raw rosbag (if `--bag`) is finalized
2. recorder stops, closes the last chunk and writes `session.json`
3. GPS logger stops
4. incremental DSM is told to finalize; if it fails, the batch
   `tools/post_record_dsm.py` runs as a fallback
5. web UI, FAST-LIO2, driver and ROS master stop

`final_report.txt` is written into the session folder with PASS / WARN / FAIL
checks: scans registered vs input, topic rates, queue drops, lag, CPU
temperature, disk space, per-chunk PCD headers, and the DSM result. A recording
failure never prevents finalizing completed chunks.

### 7.5 Recording files

Each invocation creates a new session folder:
`~/sayooj/sensor_recording/<YYYY-MM-DD>/<HH-MM-SS>/` (override with
`--session-root`). A folder is never reused. Files are created readable by
everyone (directories 777, files 666); when started with `sudo` the folder is
chowned back to `$SUDO_USER`.

| File | Content |
| --- | --- |
| `chunk_NNNN.pcd` | binary PCD, float32 `x y z intensity`, frame `camera_init`, no downsampling |
| `chunk_NNNN_imu.csv` | `stamp_ros_s,host_stamp_s,acc_x_g,acc_y_g,acc_z_g,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s` |
| `chunk_NNNN_odom.csv` | `stamp_ros_s,host_stamp_s,x_m,y_m,z_m,qx,qy,qz,qw` plus the six twist fields as published |
| `index.csv` | one row per closed chunk, including `registered_scans`, `input_scans`, `registered_pct` |
| `health.csv` | 1 Hz CPU, memory, temperature, frequency, disk, queue lengths, drops, lag, topic rates |
| `session.json` | schema `lidar_record_session/2`: platform, profile, power mode, FAST-LIO2 binary/build/message package, topic types, sensor config, extrinsics, units, git commit, runtime summary and status |
| `recording.log` | shell and recorder log |
| `final_report.txt` | automatic quality report, PASS / WARN / FAIL |
| `gps_raw.nmea` | whole-session raw NMEA stream from gpsd (live mode) |
| `gps.csv` | whole-session GPS fixes, one row per GGA fix |
| `gps.log` | GPS logger output |
| `dsm_geo.tif` | georeferenced DSM, Float32 GeoTIFF, WGS-84 / UTM, metres above MSL |
| `dsm_geo.json` | CRS, bounds, georeferencing mode/quality, counts, elevation stats, warnings |
| `dsm_geo.log` | post-record DSM processing log |
| `dsm_geo_top.png` | north-up top-view preview (1200x900) with metadata text chunks |
| `dsm_geo_iso.png` | isometric 3-D preview (1200x900) with metadata text chunks |
| `.dsm_incremental/` | incremental worker state (`state.npz`, `worker_status.json`, live preview `dsm_live.bin` + `dsm_live.json`) |
| `dsm_incremental.log` | incremental worker log |
| `raw_livox_HHMMSS.bag` | only with `--bag` |

### 7.6 Units and timestamps

Units are recorded as published, never converted:

- IMU acceleration is in **g** (Livox convention); gyro is in rad/s.
- Position is metres in `camera_init`.
- `nav_msgs/Odometry.twist` is usually zero because FAST-LIO2 does not fill it.
  `session.json` records this.

Timestamp columns in the IMU and odometry CSVs:

- `stamp_ros_s` is `msg.header.stamp` from the Livox driver. Without
  GPS/PTP time sync (`time_type == kTimestampTypeNoSync`), the driver stamps
  each packet with the host OS clock at receive time; it is not a sensor
  internal clock.
- `host_stamp_s` is the host wall clock when the recorder callback received the
  message. The two columns differ by roughly 1-2 ms (transport delay).
- Values are Unix epoch seconds. Convert with `date -d @<stamp>`.
- Epoch seconds and ROS header stamps are **UTC instants**; they do not depend
  on the machine's timezone. The Nano's `/etc/timezone` is `Asia/Kolkata`
  (IST, +0530) - the scripts do not set or change it. `date`/`iso_time` just
  display those instants in local time (e.g. 05:33 UTC is 11:03 IST);
  `health.csv` `iso_time` includes the real local offset (`+0530`) on Python 2
  and 3.
- In `start_record.sh` GPS lines, the timestamp shown is the UTC time from the
  latest `gps.csv` row alongside its quality, fix mode, satellites and SBAS
  status (no age column).

GPS timestamps are in `gps.csv`: `host_receive_s` is the host epoch seconds
when the fix arrived; `gps_utc_s` and `gps_utc_time` are the GPS UTC time from
the NMEA sentence.

### 7.7 Chunking and data integrity

Chunks are indexed by LiDAR sensor timestamp, not arrival order: chunk `k`
covers `[origin + k*chunk_seconds, origin + (k+1)*chunk_seconds)`, where
`origin` is the first registered cloud stamp. This prevents a scan from being
split across chunks and keeps delayed IMU/odometry in the right chunk. Rows
that arrive later than `--reorder-seconds` after their chunk ended are kept in
the oldest open chunk and counted as `late_imu` / `late_odom`.

Queue drops are counted per stream (`cloud`, `imu`, `odom`, `input`) and are
reported in `health.csv`, `session.json` and `final_report.txt`. The recording
report counts zero drops as PASS.

`scans_processed` and `dropped_scans` columns in `index.csv` are literally
`n/a`: FAST-LIO2's internal input queue is not observable from outside, so
those counters are never invented. The report instead compares
`registered_scans` (from FAST-LIO2's output) with `input_scans` (from a
lightweight subscriber on the raw LiDAR topic). A value around 100 percent is
normal; slight over-100 percent in a chunk happens because FAST-LIO2 stamps a
cloud at scan end while the input counter sees scan start.

### 7.8 Heading for stationary recordings

FAST-LIO2 starts with the map frame equal to the sensor body frame at the
moment recording starts. Map +Y is LiDAR forward; map +X is 90 degrees clockwise
from forward.

For moving sessions, `post_record_dsm.py` recovers the heading by fitting the
SLAM trajectory to the GPS UTM track (needs at least 3 m of SLAM motion by
default). For stationary sessions the fit is impossible, so the tool uses a
heading:

- No `--deg`, or `--deg=0`: calibrated default heading **270 degrees**
  (clockwise from true north), `mode = calibrated_default_heading`.
- `--deg=N`: literal manual heading, `mode = manual_heading`. Suffixes like
  `270deg`, `270degree`, `270degrees` (or a degree symbol suffix) are accepted; negative and
  above-360 values are normalized.

The heading is the compass direction of the LiDAR forward axis. Example: facing
west (270 degrees) should use `--deg=270`. If the output looks rotated in QGIS,
check this value - do not rotate the GeoTIFF after the fact, because that
breaks the georeferencing tags.

`start_record.sh --deg <value>` forwards the heading to both the incremental
worker and the batch tool, so automatic processing on Ctrl+C uses it.

### 7.9 Email notification of the recording links

When the Cloudflare public URL becomes available, `start_record.sh` prints it
in the terminal (always, regardless of email) and also emails it (only the
Cloudflare link, subject `Lidar recording link`). Configuration:

- `email_credentials` at the repo root (ignored by git) holds
  `sender_email = "your@gmail.com"` and
  `sender_password = "your_16_character_app_password"` (a Gmail App Password,
  not the account password). The file ships with both values empty.
- `recivers/` holds recipient addresses in any regular text file (one per
  line, or comma/space/semicolon separated; `#` comments ignored).

If either credential is empty/missing, or there is no valid recipient, no
email is sent and the log says so; the Cloudflare URL is still displayed and
kept in `recording.log`. Email failure (SMTP/network) is logged as a warning
and never stops or fails the recording. Disable with `--no-email` or
`RECORD_EMAIL=0`. Override paths with `LIDAR_EMAIL_CREDENTIALS` and
`LIDAR_EMAIL_RECIPIENTS_DIR`. Manual test:
`python3 scripts/send_record_links.py --cloudflare-url https://x.trycloudflare.com --dry-run`.

### 7.10 Standalone health check

`./scripts/check_health.sh` is a read-only check that can be run in any
terminal, with or without `start_record.sh` running. It queries live ROS
topics/rates and header UTC timestamps directly, reads gpsd directly (fix
quality, SBAS system and PRN - e.g. `MSAS detected PRN 129 (35 dB-Hz)`, and
whether corrections are applied), inspects the newest or active session
folder, FAST-LIO2 `mat_pre.txt` rate, disk/memory/temperature and Nano power
mode. Options: `--session DIR`, `--rate-seconds N`.

---

## 8. Georeferenced DSM from a session

### 8.1 Automatic

In live mode `start_record.sh` runs this for you after Ctrl+C. It is skipped in
`--replay`, with `--no-gps`, when `--no-dsm` is given, when `gps.csv` is
missing or empty, or when no complete `chunk_*.pcd` exists. A DSM failure never
changes the recording result.

### 8.2 Manual

Re-run on a finished session (for an older session, different parameters, or
after a skipped run):

```bash
python3 tools/post_record_dsm.py /path/to/session
python3 tools/post_record_dsm.py /path/to/session --deg=270
python3 tools/post_record_dsm.py /path/to/session --resolution 0.25 --out-prefix test_dsm
```

The incremental finalizer can be run by hand too:

```bash
# process complete chunks now, keep state, do not finalize
python3 tools/incremental_dsm.py /path/to/session --once

# finalize immediately
python3 tools/incremental_dsm.py /path/to/session --finalize --deg 270
```

A manual run overwrites `dsm_geo.*` in that session and writes its own
`dsm_geo.log`. Options include `--resolution`, `--corridor-radius`,
`--corridor-cell`, `--voxel`, `--min-neighbors`, `--cell-rank`,
`--gps-min-quality`, `--min-slam-motion`, `--max-fit-rms`, `--deg`,
`--out-prefix`, `--quiet`.

### 8.3 How the DSM is computed

1. Read all complete `chunk_*.pcd` files, the odometry CSVs and `gps.csv`.
2. Keep points within `--corridor-radius` (default 30 m) of the SLAM trajectory.
   The corridor uses a 5 m lookup grid, so it is a conservative superset out to
   `radius + cell*sqrt(2)`, about 37 m for the defaults. It never drops valid
   surface near the path.
3. Voxel noise filter: keep a point only if its 0.3 m 3x3x3 neighbourhood has
   at least 3 occupied voxels.
4. Per 0.5 m cell, take the 3rd-highest point (rank 3 by default) as the
   robust surface height.
5. Georeference: convert GPS fixes to UTM (zone from the median longitude) and
   match them to the SLAM trajectory by time. Vertical offset is the median of
   GPS altitude minus SLAM z, so raster heights are metres above MSL.
6. Rasterize north-up in UTM at `--resolution`, writing `-9999` for no-data.

The finalization step of the incremental worker produces the same result as the
batch tool. During recording it keeps a compressed summary of each chunk's
corridor / DSM cell / voxel groups plus exact top-rank z values, so the final
merge stays exact.

### 8.4 Georeferencing modes

| Mode | When | Quality | Meaning |
| --- | --- | --- | --- |
| `trajectory_fit` | SLAM moved at least `--min-slam-motion` (3 m) and the fit succeeds | good | rotation and translation measured from GPS vs SLAM, scale fixed to 1 |
| `manual_heading` | explicit nonzero `--deg` | manual | your heading; overrides the GPS/SLAM fit |
| `calibrated_default_heading` | stationary, no `--deg` or `--deg=0` | calibrated default | calibrated 270 deg heading |

If trajectory fit is attempted but rejected (too little motion, too few
inliers, RMS above `--max-fit-rms`), the tool falls back to the calibrated
default heading and emits a warning in `dsm_geo.json` and the logs.

GPS handling: rows with `fix_quality >= --gps-min-quality` (default 1) are used;
1D fixes are skipped. Duplicate rows in the same UTC second (raw GGA plus a
translated GGA) are merged by median latitude/longitude/altitude.

### 8.5 Previews

`dsm_geo_top.png` is a north-up UTM view of the raster; `dsm_geo_iso.png` is an
isometric heightfield with 2x vertical exaggeration. Both are 1200x900 and
embed `tEXt` metadata chunks (`EPSG`, `CRS`, `GeorefMode`, `GeorefQuality`,
`GeoReference`, `MetadataJSON`, and others). They are previews only: the
GeoTIFF tags and `dsm_geo.json` are the authoritative georeferencing record.
A PNG uses only the Python standard library (`zlib` + `struct`) and a built-in
bitmap font, so no plotting package is needed.

---

## 9. DSM in the web UI during recording

In live recording mode with the web UI enabled, the DSM tab shows a live
preview that is rebuilt after each closed chunk by the incremental worker:

- `tools/incremental_dsm.py` writes `.dsm_incremental/dsm_live.bin` (an LVD1
  `DEM_FULL` message) and `dsm_live.json` atomically after each chunk, at most
  once every 2 seconds, and always once with the exact final surface during
  finalization.
- `webapp/app.py` serves it at `GET /api/dsm/live` with ETag support; the
  browser polls it every 1.5 seconds while the DSM tab is visible.
- `/api/status` includes `dem_live` with chunk count, cells, grid size and
  elevation range.

The preview is approximate by design: it uses the corridor built from chunks
received so far and skips the global voxel-neighbourhood filter until
finalization. The final GeoTIFF and JSON are exact. There is no GLOBAL MAP in
recording mode (no map exporter, no port 8766, no `/ws/map`).

---

## 10. How the live pipeline works

```
Livox Mid-360S                      (UDP, 10.77.77.193 -> host 10.77.77.5)
   |  driver: livox_ros_driver (xfer_format=0)
   v
/livox/lidar  (sensor_msgs/PointCloud2, x y z intensity tag line timestamp)
/livox/imu    (sensor_msgs/Imu, 200 Hz, 6-axis: orientation is zero)
   |
   +-- livox_pc2_to_custom.py --> /livox/lidar_custom  (CustomMsg, 19 B/point)
   |                                  |
   |                                  v
   |                         FAST-LIO2 (fast_lio/fastlio_mapping)
   |                                  | /Odometry          (camera_init)
   |                                  | /cloud_registered  (camera_init)
   |                                  | /path, TF camera_init -> body
   v                                  v
ros_bridge.py                    slam_web_bridge.py  (voxel de-dup, tiles)
   | TCP 127.0.0.1:8765                | TCP 127.0.0.1:8766 (LVM1 bytes)
   v                                  v
Flask (webapp/app.py)  <--------------+   (frame hub, map ingest, map hub)
   |  /ws/points  (live cloud, LDS1)      |  /ws/map  (global map, LVM1)
   |  /ws/dem     (DSM raster, LVD1)      |  /api/*  (status, exports)
   v
Browser (Three.js): LIVE cloud, GLOBAL MAP + trajectory, DSM height map
                                ^
                                | /internal/map/stream + /internal/dem/*
                        dem_service.py (Python 3, NumPy DSM)
```

The dashboard is read-only with respect to ROS: no module publishes a transform,
cloud or pose back into ROS.

### Components

| File | Role |
| --- | --- |
| `ros_pkg/lidar_web_bridge/scripts/ros_bridge.py` | `/livox/lidar` to binary frames on TCP 8765 (live cloud) |
| `slam_ws/src/lidar_slam_bridge/scripts/livox_pc2_to_custom.py` | PointCloud2 to Livox CustomMsg, pre-serialized bytes, validated against the genpy serializer |
| `slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py` | map exporter: voxel de-dup, 20 m tiles, pose and trajectory |
| `slam_ws/src/lidar_slam_bridge/scripts/slam_voxel.py` | per-tile sorted int64 voxel index with capacity handling |
| `slam_ws/src/lidar_slam_bridge/scripts/loop_closure.py` | optional pose-graph loop-closure backend (off by default) |
| `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch` | converter + laserMapping + exporter |
| `slam_ws/src/lidar_slam_bridge/launch/mid360_record.launch` | converter + laserMapping for the recorder |
| `slam_ws/src/lidar_slam_bridge/scripts/record_session.py` | standalone recorder ROS node |
| `slam_ws/src/lidar_slam_bridge/scripts/record_core.py` | ROS-free recorder core (PCD writer, CSV writers, queues, health) |
| `scripts/record_gps.py` | gpsd to `gps_raw.nmea` and `gps.csv` |
| `scripts/record_report.py` | writes `final_report.txt` |
| `webapp/dem_service.py` | incremental live DSM worker (NumPy only) |
| `webapp/app.py`, `map_ingest.py`, `map_hub.py`, `dem_hub.py`, `frame_hub.py`, `protocol.py` | Flask backend, ingest, hubs, LDS1/LVM1/LVD1 framing |
| `webapp/static/js/viewer.js`, `dem_view.js`, `app.js` | Three.js rendering and UI |
| `tools/eval_dsm.py` | offline DSM quality evaluation |
| `tools/post_record_dsm.py` | batch georeferenced DSM from a session |
| `tools/incremental_dsm.py` | incremental worker/finalizer and live preview |
| `tools/sbas_status.py` | GNSS satellites, signal strength and SBAS status from gpsd |
| `scripts/start_all.sh` | one-command live dashboard stack |
| `scripts/start_record.sh` | standalone recorder entry point |
| `scripts/check_health.sh` | standalone read-only live health check (network, GPS/SBAS, ROS topics + UTC stamps, SLAM, session, system) |
| `scripts/send_record_links.py` | emails the recording's Cloudflare live-view link (stdlib SMTP) |
| `scripts/start_live.sh` | Livox driver and sensor NIC setup |
| `scripts/fastlio2_ws.sh` | FAST-LIO2 workspace resolver |
| `scripts/machine_profile.sh`, `scripts/lidar_env.sh`, `scripts/profiles/` | machine profiles and local config |
| `patches/fast_lio_release.patch` | tracked FAST-LIO2 Release build fix |
| `patches/fastlio_lidar_buffer_cap.patch` | FAST-LIO2 internal pending-scan cap |

### Live DSM worker (web dashboard)

Per batch (flushed at 20,000 points or 2 s):

1. Trajectory corridor: 30 m around the walked path on a 5 m lookup grid
   (conservative superset out to about 37 m).
2. Voxel noise filter: keep a point if its 0.3 m 3x3x3 neighbourhood has at
   least 3 occupied voxels.
3. Robust batch elevation: 3rd-highest z per 0.5 m cell within the batch.
4. Rolling aggregation: each cell keeps its last three independent
   observations and publishes their median. A single observation publishes a
   cell (`min-cell-hits 1`). A surface may rise without a jump limit (a wall,
   then its roof); one isolated high outlier is out-voted by the median.
5. Pit/spike diagnostics are reported only, never masked.

### Map exporter

- Voxel size 0.15 m, tiles 20 m, only new voxels are sent.
- Each tile is a sorted int64 array of packed 21-bit voxel keys, about 8 bytes
  per voxel instead of 60-80 for a Python set.
- Capacity `max_voxels`, default 4,000,000 (about 32 MB of keys). On reaching
  it the exporter logs one warning and stops adding voxels. Raise it with
  `max_voxels:=8000000` on the roslaunch command if RAM allows.

### Loop closure (optional)

`LOOP_CLOSURE=1` enables `loop_closure.py`: keyframes every 0.8 m or 0.35 rad,
ICP-verified loop detection, and an SE(3) pose graph. It is off by default
because a correction rebuilds the map and resets the live DSM. It is useful
for recordings that revisit a place. Tune with `lc_keyframe_distance` and
`lc_search_radius` on the launch file.

---

## 11. Output files and formats

### Wire protocols

- **Live cloud** (`/ws/points`, TCP 8765): LDS1 header (magic, count,
  timestamp) + N * (x, y, z, intensity) float32.
- **Global map** (`/ws/map`, TCP 8766, `/internal/map/stream`): LVM1 messages -
  `HELLO`, `MAP_TILE_ADD(tx,ty,tz,count,points)`, `MAP_POSE`,
  `MAP_TRAJECTORY(start_index, count, xyz)`, `MAP_RESET`. Tiles are 20 m cubes
  of voxel-deduplicated float32 x,y,z,intensity.
- **DSM** (`/ws/dem`, `/internal/dem/patch`): LVD1 `DEM_FULL` (whole grid) or
  `DEM_PATCH` (rectangle) with origin, resolution, width/height, rectangle,
  nodata and a little-endian float32 payload. A PATCH without a preceding FULL
  is rejected with 409 and the worker resends FULL. Any reset (new SLAM
  session, `MAP_RESET`, loop-closure correction) clears the grid.

### Live DSM exports

`LIDAR_DEM_DIR` (default `/tmp/lidar_dem`), rewritten every 20 seconds:

| File | Content |
| --- | --- |
| `current.tif` | Float32 DSM GeoTIFF, 0.5 m pixels, nodata -9999, north-up. Pixel scale, tiepoint at the north-west corner, projected / PixelIsArea geokeys, GDAL_NODATA and a local-frame citation. Coordinates are local metres of the SLAM map frame; no geographic CRS is claimed. |
| `dem_meta.json` | surface type, origin, size, resolution, min/max elevation, counts, diagnostics, `geotiff_error` |

Export failures are logged and exposed as `dem.geotiff_error` in `/api/status`.

### Georeferenced DSM tags

`dsm_geo.tif` from `post_record_dsm.py` carries:

- `33550` ModelPixelScale (resolution)
- `33922` ModelTiepoint at the north-west corner
- `34735` GeoKeyDirectory: projected model, PixelIsArea, EPSG UTM zone
  (`326xx` north / `327xx` south), linear unit metre, angular unit degree
- `42112` GDAL metadata (local citation), `42113` GDAL_NODATA = -9999

`dsm_geo.json` schema is `post_record_geodsm/1` and records CRS/EPSG, UTM
bounds, elevation stats, input counts, parameters, georeferencing
mode/quality/rotation/heading, `warnings`, and `outputs` (including PNG names,
sizes, triangle count and preview metadata status).

---

## 12. Tools reference

### 12.1 `tools/eval_dsm.py`

Scores a saved map and trajectory:

```bash
# save map and trajectory while the dashboard is running
curl -o map.pcd http://127.0.0.1:5000/api/map/export.pcd
curl -o traj.csv http://127.0.0.1:5000/api/map/export.trajectory

python3 tools/eval_dsm.py map.pcd --trajectory traj.csv \
        --label corrected --out dsm_eval

# compare against the previous aggregation config
python3 tools/eval_dsm.py map.pcd --trajectory traj.csv --legacy \
        --min-cell-hits 2 --max-jump 3.0 --label previous --out dsm_eval
```

`--trajectory` also accepts a FAST-LIO2 `Log/mat_pre.txt` with
`--trajectory-format matpre`. The default fitted plane is for the
`recording_204159` dataset; override with `--plane-normal` / `--plane-point`.

Primary metrics:

| Metric | Definition | Pass |
| --- | --- | --- |
| `plane.below_1m_pct` | valid cells more than 1 m below the fitted ground plane | < 0.5 percent |
| `trajectory.ground_like_p90` | P90 of the signed offset from the estimated ground level, over ground-like cells | <= 0.3 m |
| `trajectory.ground_like_abs_p90` | P90 of the absolute offset, same cells | <= 0.3 m |
| `cells_beyond_corridor_bound` | cells farther than `radius + cell*sqrt(2)` from the path | must be 0 |
| `ghost_cells_far` | same count using `--ghost-distance` (default `auto` = corridor bound) | 0 |

The ground level is estimated from the data: the peak of the near-path
DSM-minus-trajectory histogram inside a plausible sensor-height window. A cell
is ground-like when it is within `--ground-band` (default 0.5 m) of that level.
Canopy (more than 2 m above the path), cells above the band and cells below the
ground band are reported separately. Knobs: `--ground-band`, `--ground-height`,
`--ghost-distance`, `--traj-radius`.

### 12.2 `tools/sbas_status.py` and `tools/sbaswatch.py`

Query gpsd for satellites, C/N0, fix quality and SBAS. See section 15.

### 12.3 Benchmarks

```bash
python2 tools/bench_converter.py     # reference vs pre-serialized CustomMsg
python3 tools/bench_voxel.py --existing 2000000 --impl previous
python3 tools/bench_voxel.py --existing 2000000 --impl current
```

### 12.4 Other scripts

| Tool | Purpose |
| --- | --- |
| `tools/odometry_eval.py` | offline evaluation of the built-in ICP odometry on a bag |
| `tools/stitch_clips.py` | merge a folder of clip bags into one continuous timeline |
| `tools/live_check.sh` | quick live-stack check |
| `tools/nano_bench_slam.sh`, `tools/nano_bench_full.sh` | Jetson benchmark helpers |
| `recording_scripts/record_sensors.sh` | older recording entry point (single bag, optional GPS/NMEA, `--lidar` mode) |

---

## 13. Tests and benchmarks

```bash
# Python 3 unit tests
python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm \
        tests.test_status_lag tests.test_record_report tests.test_record_session \
        tests.test_incremental_live -v
python3 -m py_compile webapp/*.py tools/eval_dsm.py tools/post_record_dsm.py \
        tools/incremental_dsm.py scripts/record_gps.py scripts/record_report.py
node --check webapp/static/js/app.js
node --check webapp/static/js/dem_view.js
bash -n scripts/*.sh
```

Python 2 tests:

```bash
# pose-graph regression (no ROS needed)
python2 tests/test_loop_closure.py -v

# converter byte-equality and priority (ROS + a FAST-LIO2 workspace sourced)
source /opt/ros/melodic/setup.bash
source ~/pdal_dem/fastlio_ws/devel/setup.bash   # or your workspace
python2 tests/test_converter.py -v
python2 -m py_compile slam_ws/src/lidar_slam_bridge/scripts/*.py
```

`tests/test_record_session.py` covers PCD/CSV writers, queues, chunk rollover,
health and metadata; `tests/test_record_report.py` covers the PASS/WARN/FAIL
report; `tests/test_incremental_live.py` covers the incremental worker and live
DSM preview files.

---

## 14. Troubleshooting

### 14.1 The map looks like a spinning tornado

A tornado is an accumulation-frame problem, not a FAST-LIO2 registration
failure: the live single scan stays centred and correct while the global map
and trajectory wind around, because each new scan is placed with a slowly
drifting or rotating pose.

Causes, most likely first:

1. **Wrong backend.** `SLAM_BACKEND=builtin` uses bundled ICP odometry with no
   IMU/gravity constraint and no loop closure; over a multi-minute walk yaw
   drifts continuously. Use the default `fastlio2`.
2. **Looping a stateful SLAM backend.** `BAG_LOOP=--loop` replays a bag with
   header stamps jumping backwards; FAST-LIO2 integrates a negative dt and
   corkscrews upward. Never loop with FAST-LIO2 alive. Loop with `NO_SLAM=1`,
   or restart `laserMapping` per pass.
3. **Multiple publishers of the same topics.** A leftover `rosbag play`,
   `laserMapping` or `slam_web_bridge`, or a driver plus a bag both feeding
   `/livox/lidar`, interleave two timelines. Kill leftovers first.
4. **RViz fixed frame set to `body` or `livox_frame`.** `/cloud_registered`,
   `/Odometry` and `/path` are in `camera_init` (TF `camera_init` -> `body`).
   Set RViz Fixed Frame to `camera_init`.

Diagnostics, after `source /opt/ros/melodic/setup.bash`:

```bash
rosnode list            # expect /laserMapping /livox_pc2_to_custom /slam_web_bridge
rostopic info /livox/lidar   # exactly one publisher
rostopic info /Odometry      # exactly one publisher
pgrep -af "rosbag play|laserMapping|ros_play|slam_web_bridge"
rostopic echo -n 1 /Odometry/pose/pose/position
```

Reproducing the builtin tornado on purpose (five terminals, in order):

```bash
# 1) master
roscore
# 2) dashboard
./scripts/start_web.sh
# 3) live cloud bridge
./scripts/start_bridge.sh
# 4) intentionally wrong backend
SLAM_BACKEND=builtin ./scripts/start_slam.sh
# 5) replay once
./scripts/play_bag.sh /path/to/file.bag
```

Watch the pose climb/rotate:

```bash
watch -n 5 'rostopic echo -n 1 /Odometry/pose/pose/position'
```

Then stop it (be careful not to match your own shell):

```bash
pkill -INT -f 'rosbag [p]lay'
rosnode kill /laserMapping /livox_pc2_to_custom /slam_web_bridge /lidar_web_bridge 2>/dev/null
pkill -INT -f 'roslaunch lidar_slam_[b]ridge'
pkill -INT -f 'roslaunch lidar_web_[b]ridge'
pkill -INT -f 'webapp/app[.]py'
pkill -INT -f '[r]oscore'
```

### 14.2 The SLAM backend is offline

Check the workspace resolution:

```bash
./scripts/start_slam.sh --check
```

The resolver searches `FASTLIO_WS`, `LIVOX_WS`, `slam_ws`, `~/mx_ws`,
`~/ws_livox`, then workspaces under `$HOME`. A candidate needs an executable
`devel/lib/fast_lio/fastlio_mapping` and `devel/setup.bash`. If none is found,
`start_slam.sh` prints every path checked and exits 2. Pin one explicitly:

```bash
FASTLIO_WS=/path/to/ws ./scripts/start_slam.sh --check
```

Also check the FAST-LIO2 build is Release. `start_record.sh` refuses a non-Release
build unless `ALLOW_DEBUG_BUILD=1` is set.

### 14.3 Live mode shows no frames

`scripts/start_live.sh` says what it checked:

1. Interface is up with `10.77.77.5/24`
2. NetworkManager stops managing the port
3. Ping to `10.77.77.193` on that interface succeeds
4. The SDK discovery broadcast from the host address works
5. One real message arrives on `/livox/lidar`

If not:

```bash
ip -br addr show enp0s31f6
ip route get 10.77.77.193
ip neigh show dev enp0s31f6
ping -I enp0s31f6 10.77.77.193
journalctl -u NetworkManager | tail -50
rostopic hz /livox/lidar
```

Only one client may talk to the sensor - close Livox Viewer and any second
driver. Restore normal wired management when finished:

```bash
sudo nmcli device set enp0s31f6 managed yes
```

Note: after power-up the sensor can take around 100 seconds before the first
LiDAR frames arrive. The startup wait loop allows up to about 4 minutes.

### 14.4 Port already in use

`start_all.sh` and `start_record.sh` refuse to start if the dashboard port,
8765 or 8766 is in use. Find the old process (`ss -tlnp` or `pgrep -af`) and
stop it before retrying.

### 14.5 Python 3 packages break ROS

If `roscore`, `rosbag` or `rospy` die with a `SyntaxError` from `rospkg` or
`yaml`, a Python 3 `PYTHONPATH` (venv, `~/.local`, conda) is active. All
scripts call `ros_py2_sanitize` from `scripts/ros_py2_env.sh` first. If you run
`rosrun`/`roslaunch` by hand, source that file and call it yourself:

```bash
source scripts/ros_py2_env.sh
ros_py2_sanitize
```

### 14.6 DSM stays empty or `has_grid` is false

The live DSM needs the trajectory first (for the corridor filter) and the map
stream second. Give it a few seconds after startup. Check `/api/status` for
`dem.status`, `dem.batches`, `dem.dsm_cells` and `dem.error`. `geotiff_error`
reports a failed GeoTIFF write.

### 14.7 Recording session has zero chunks

An empty bag almost always means the sensor did not publish. The recorder now
waits for one real message on each topic and aborts instead of opening a bag.
Check `recording.log` for `Detection lidars failed` or network errors (see
14.3), and make sure the session is not from a run where you pressed Ctrl+C
during startup. Delete the empty session folder and re-record.

### 14.8 `final_report.txt` says WARN or FAIL

- Queue drops > 0: raise `--queue-size`; if `--bag` was used on a slow machine,
  expect drops because rosbag recording and the recorder compete for CPU/disk.
- Lag above 0.5 s: FAST-LIO2 cannot keep up; close other CPU users, check power
  mode on the Jetson (MAXN is 4 cores, 5 W mode powers two cores down).
- Registered percent well below 100: same cause; on Jetson 5 W mode FAST-LIO2
  only registers about 7.7-8.5 Hz, while MAXN reaches 10 Hz.
- Low disk or high temperature: free space or improve cooling.

### 14.9 The GeoTIFF looks rotated in QGIS

This is expected for stationary sessions when the heading assumption does not
match the physical setup. Re-run the DSM with the correct `--deg` (LiDAR forward
clockwise from north); or record with at least 3 m of motion so the tool
measures the heading from GPS. Do not rotate the raster in QGIS, because that
breaks its georeferencing tags.

### 14.10 GPS files missing

Check `gps.log` and gpsd:

```bash
gpspipe -w | head
sudo gpsdctl add /dev/ttyACM0
```

GPS is skipped in `--replay` and with `--no-gps`. A missing gpsd does not stop
the LiDAR recording; the logger retries.

### 14.11 `start_live.sh` never returns / hangs

Fixed: when a Livox driver was already running the script used to sleep in a
loop. It now exits 0 and reports that nothing needs to be started. Related:
`start_all.sh` no longer mistakes an old backend for its own.

### 14.12 The map stops growing

The exporter reached `max_voxels` (default 4,000,000); look for the one-time
warning in the SLAM log. Raise it on the launch command if RAM allows. Also
note the browser map budget (`mapMaxPoints` 1,000,000) halves rendered density
once exceeded: the map keeps growing on the server but the browser thins it.

---

## 15. GPS and SBAS

Notes from the u-blox 7 investigation (full details in `sbas.md`).

Receiver in use: `1546:01a7` u-blox 7 on `/dev/ttyACM0`, capabilities
`GPS;SBAS;GLO;QZSS`. Identify any u-blox with:

```bash
gpsctl -i -t /dev/ttyACM0
```

### 15.1 Start gpsd correctly

gpsd takes a port from a udev hotplug event. If gpsd was restarted while the
receiver was already plugged in, it has no device and every client sees an
empty satellite list:

```bash
sudo gpsdctl add /dev/ttyACM0
gpspipe -w | grep -m1 '"class":"DEVICE"'   # must list /dev/ttyACM0
```

Make it survive restarts:

```bash
sudo sed -i 's|^DEVICES=""|DEVICES="/dev/ttyACM0"|' /etc/default/gpsd
sudo systemctl restart gpsd
```

### 15.2 Satellites, signal strength, SBAS

```bash
python3 tools/sbas_status.py              # about 4 s, no root
python3 tools/sbas_status.py --seconds 15
```

Output includes satellites in view vs used, the SNR column (C/N0 in dB-Hz),
used flag, decoded SBAS operator/PRN, and GGA fix quality (`1` autonomous,
`2` SBAS/DGPS corrections applied, `4`/`5` RTK).

Stock alternatives:

```bash
gpsmon
cgps -s
gpspipe -w | grep '"class":"SKY"' | tail -1
```

Raw NMEA straight from the receiver (stop gpsd first):

```bash
sudo systemctl stop gpsd.socket gpsd
sudo cat /dev/ttyACM0 | grep -E 'GSV|GGA' | head
sudo systemctl start gpsd
```

### 15.3 PRN to SBAS system

SBAS satellites are in PRN range 120-158:

| PRN | System | Satellite / slot |
| --- | --- | --- |
| 127 / 128 / 132 | GAGAN (India) | GSAT-8 55 E, GSAT-10 83 E, GSAT-15 93.5 E |
| 129 / 137 / 139 | MSAS (Japan) | QZS-6 90.5 E, QZS-3 127 E, QZS-7 175 W |
| 131 / 133 / 135 / 138 | WAAS (USA) | 117 W, 129 W, 125 W, 107.3 W |
| 120 / 121 / 123 / 126 / 136 | EGNOS (Europe) | 5 W to 64 E |
| 122 / 124 | SPAN (AU/NZ) | 143.5 E, 178 E |
| 130 | BDSBAS (China) | 140 E |
| 134 | KASS (Korea) | 91.5 E |

The authoritative system identifier is the `sys` byte of `UBX-NAV-SBAS`
(`0` WAAS, `1` EGNOS, `2` MSAS, `16` GPS). `ubxtool` is not available on
Ubuntu 18.04 (gpsd 3.17); use u-center or the raw UBX poll in `sbas.md`.

### 15.4 Why the receiver may lock MSAS and not GAGAN

Recorded case: PRN 129 tracked at 19 deg elevation, 40 dB-Hz, but GGA quality
`1` (tracked, not applied), GAGAN PRNs never seen. Likely reasons:

1. GAGAN is not on u-blox 7's validated list (datasheet lists WAAS, EGNOS,
   MSAS).
2. GAGAN may broadcast test-mode (MT 0) messages; u-blox discards SBAS
   satellites broadcasting MT 0 unless `CFG-SBAS` "use test mode" is enabled.
3. Only three SBAS channels and a default PRN mask; the engine latched onto the
   first usable one and never scanned 127/128/132.
4. Visibility is not the problem (GAGAN GEOs are high above the horizon from
   Hyderabad).
5. A GEO covering Japan is not valid for corrections over India.

Force GAGAN with the mask and test-mode flag (u-center: Configuration view ->
SBAS -> enable, use test mode, apply corrections, integrity, PRN mask 127, 128,
132 -> Send), or with the raw UBX script in `sbas.md` section 9. Then let it run
at least 10 minutes outdoors with a clear sky view; a full SBAS correction set
takes that long to download and GGA quality flips to `2` only when applied.

### 15.5 What SBAS can and cannot do

- SBAS improves accuracy by roughly 1-2 m (about 2.5 m autonomous to 2.0 m
  SBAS). It is a bonus, not a georeferencing solution.
- u-blox 7 cannot do RTK or PPK (no raw carrier-phase output, no RTK engine).
  Centimetre absolute accuracy needs a different receiver (u-blox M8P / F9P
  with a base station or NTRIP/PPK).
- `tools/post_record_dsm.py` and the incremental worker use whatever is in
  `gps.csv` (GGA quality 1 or 2). Nothing in the pipeline needs to change if
  SBAS starts working.
- Absolute DSM accuracy remains unverified without a survey-grade reference;
  SBAS is not one.

---

## 16. Known limitations and security

- **Loop closure is off by default.** FAST-LIO2 is odometry. `LOOP_CLOSURE=1`
  adds a pose-graph backend, but a correction rebuilds the map and resets the
  live DSM. A single pass through a new area cannot be corrected; long
  revisiting walks drift without closure.
- **The DSM is a surface model.** Roofs and tree canopy are kept; ground under
  canopy is not modelled. Absolute accuracy is unverified (no survey/GNSS).
- **Stationary heading is assumed.** Without 3 m of motion the heading comes
  from `--deg` or the calibrated default (270 deg). A session recorded facing a
  different direction must pass `--deg`.
- **Voxel capacity is finite.** The exporter stops adding voxels at
  `max_voxels` (default 4,000,000) after one warning.
- **Builtin backend drifts.** It exists as a zero-build fallback and is refused
  in live recording mode.
- **The dashboard has no authentication.** It binds `0.0.0.0` by default so
  other machines on the same LAN can open it. Use only on a trusted network,
  or bind loopback with `LIDAR_WEB_HOST=127.0.0.1`. Internal map-stream and DEM
  endpoints answer only loopback clients.
- **The DSM tab renders at display refresh rate** while active (browser CPU,
  dirty 32x32 blocks only, no polling).
- **Incremental worker memory grows with session geometry.** The state keeps
  per-chunk summaries for all unique cells/voxels (bounded only by the data,
  no explicit cap). State is kept after finalization for crash recovery.
- **The live DSM preview is approximate.** Exact output is the final GeoTIFF
  and JSON.
- **A map export while mapping is running may have a header/body mismatch** in
  `/api/map/export.pcd`. Export from a finished run (or stop SLAM first).
- **Native CustomMsg migration is not done.** The default input is PointCloud2
  through the converter; `--custommsg` works only with a FAST-LIO2 build using
  `livox_ros_driver2` and is refused otherwise.
- **Nano performance.** Full-stack 10 Hz on the Nano requires MAXN power mode
  (4 cores). In 5 W mode FAST-LIO2 registers about 7.7-8.5 Hz and the map is
  decimated; the recorder warns about the power mode but does not change it.
- **FAST-LIO2 running behind on long bag replays** can hoard scans in its
  internal queue. Live mode caps the queue and buffer; bag playback leaves
  them large. Slow the bag (`BAG_RATE`) if the host cannot keep up.
- **`--replay` is validation only.** It plays only `/livox/lidar` and
  `/livox/imu` and stops at the end of the bag.
