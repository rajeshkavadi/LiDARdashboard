# Repository Guide — LiDAR Dashboard, Standalone Recorder & DSM

**Repo:** `/home/rajesh/rviz_web_app`
**Scope of this document:** what every folder/file is for, how the pieces fit, what each markdown file is, how to run and test it, and the rules/invariants a future maintainer must not break.

> For day-to-day operator instructions see **`README.md`**. This file is the map of the codebase — written so a new intern (or research guide) can open any folder and know what is in it and why.

---

## 1. What this project is

A toolkit for a **Livox Mid-360 / Mid-360S LiDAR + IMU** (optionally a **u-blox GPS**) running on **Ubuntu 18.04 + ROS Melodic** (x86-64 laptop or aarch64 Jetson Nano). It has three main use-cases:

1. **Live web dashboard**
   - A read-only Three.js web page showing:
     - the **live point cloud** from the LiDAR (binary WebSocket),
     - the **SLAM global map** and walked trajectory (FAST-LIO2),
     - an incremental **DSM (Digital Surface Model)** raster rendered in 3D,
     - optional Cloudflare Quick Tunnel so the page can be opened outside the LAN.
   - The live pipeline is read-only: it does not drive or modify the sensor, RViz, or the driver's own topics.

2. **Standalone recorder** (`scripts/start_record.sh`)
   - Sensor → Livox driver → FAST-LIO2 → recorder node writes chunked **PCD + IMU CSV + odometry CSV** files to disk.
   - Also logs **GPS** (via gpsd) for the whole session, produces a **`final_report.txt`** health report on stop, and can open a stripped-down **live-only web UI** while recording.

3. **Georeferenced DSM**
   - After (or during) a recording, the session's registered point clouds + GPS + odometry are processed into:
     - a **GeoTIFF (`dsm_geo.tif`)** in WGS-84 / UTM, heights in metres above MSL,
     - **`dsm_geo.json`** metadata,
     - two **PNG previews** (`dsm_geo_top.png`, `dsm_geo_iso.png`).
   - The same tool can be re-run manually on any finished session.

There is **no DTM / bare-earth processing** anymore: no PDAL, no SMRF, no ground classification. The surface product is a **DSM** — the highest robust surface per cell (terrain, roofs, walls, canopy).

---

## 2. High-level architecture / data flow

```
PHYSICAL SENSOR / BAG
        │
        ├── Livox MID-360S driver (livox_ros_driver2, xfer_format=0)
        │       /livox/lidar  (sensor_msgs/PointCloud2, ~10 Hz)
        │       /livox/imu    (sensor_msgs/Imu, ~200 Hz)
        │
        ├──► ROS bridge (Python 2)                         ──► Flask /ws/points ──► LIVE cloud
        │       livox_pc2_to_custom.py (PointCloud2 → livox_ros_driver{,2}/CustomMsg)
        │           └──► FAST-LIO2 (laserMapping)
        │                   ├── /Odometry
        │                   ├── /cloud_registered
        │                   └── /path
        │                       └── slam_web_bridge.py (Python 2 exporter)
        │                               ├── voxel de-dup per 20 m tile
        │                               ├── optional loop closure (off by default)
        │                               └── LVM1 stream → TCP 127.0.0.1:8766
        │                                       └── Flask map ingest
        │                                               ├── /ws/map ──► GLOBAL MAP in browser
        │                                               └── LVM1 → DSM worker
        │
        ├──► ros_bridge.py (Python 2)  ── LVP1 TCP 127.0.0.1:8765 ──► Flask frame hub
        │
        └──► Standalone recorder path (no full dashboard):
                rosbag / driver → converter → FAST-LIO2
                     → record_session.py (Python 2)
                           ├── chunk_NNNN.pcd
                           ├── chunk_NNNN_imu.csv
                           ├── chunk_NNNN_odom.csv
                           ├── index.csv, health.csv, session.json
                           ├── gps.csv, gps_raw.nmea (via scripts/record_gps.py
                           │                          reading gpsd on :2947)
                           └── final_report.txt
                     → tools/incremental_dsm.py (background worker during recording)
                     → tools/post_record_dsm.py  (final/batch fallback)
                           └── dsm_geo.tif / dsm_geo.json / dsm_geo_*.png
```

### Key runtime components (separate processes)

| Process | Language / interpreter | Started by | Listens / publishes |
|---|---|---|---|
| `webapp/app.py` (Flask + Flask-Sock) | Python 3 | `scripts/start_web.sh`, `start_all.sh`, `start_record.sh` | HTTP `:5000` (UI, `/api/*`, `/ws/*`), optional Cloudflare tunnel |
| `ros_pkg/.../ros_bridge.py` | Python 2 / rospy | `scripts/start_bridge.sh` | TCP ingest to backend `127.0.0.1:8765` |
| `livox_pc2_to_custom.py` | Python 2 / rospy | `mid360_slam_web.launch`, `mid360_record.launch` | `/livox/lidar_custom` (CustomMsg) |
| FAST-LIO2 (`fastlio_mapping`) | C++ / ROS | `mid360_slam_web.launch`, `mid360_record.launch` | `/Odometry`, `/cloud_registered`, `/path` |
| `slam_web_bridge.py` | Python 2 / rospy | `mid360_slam_web.launch` | TCP `127.0.0.1:8766` (LVM1 map stream) |
| `webapp/dem_service.py` | Python 3 (NumPy only) | `scripts/start_dem.sh`, `start_all.sh` | loopback HTTP to Flask `/internal/*`, exports GeoTIFF |
| `webapp/map_ingest.py` | Python 3 thread inside `app.py` | `app.py` | TCP `127.0.0.1:8766` (from exporter) |
| `webapp/tunnel.py` | Python 3 thread inside `app.py` | `app.py` | spawns `cloudflared tunnel --url ...` |
| `record_session.py` | Python 2 / rospy | `scripts/start_record.sh` | subscribes `/cloud_registered`, `/livox/imu`, `/Odometry`, raw LiDAR, `/rosout` |
| `scripts/record_gps.py` | Python 3 | `scripts/start_record.sh` (live) | connects to gpsd `localhost:2947` |
| `tools/incremental_dsm.py` | Python 3 | `scripts/start_record.sh` (live) | polls `index.csv`, writes DSM state/preview |
| `livox_ros_driver2` | C++ / ROS | `scripts/start_live.sh` (via `ros_pkg` launch) | `/livox/lidar`, `/livox/imu` |

### Machine profiles

`scripts/machine_profile.sh` loads a `KEY=VALUE` file from `scripts/profiles/` (`laptop.env`, `nano.env`). Selection order:
1. explicit `--nano` / `--laptop` / `--profile=<name>`
2. `$LIDAR_PROFILE`
3. `auto`: `aarch64`/`arm64` → **nano**, otherwise → **laptop**

`nano.env` pins `FASTLIO_WS=~/mx_ws`, `LIVOX_IFACE=eth0`, `LIVOX_HOST_IP=10.77.77.5`, `LIVOX_IP=10.77.77.193`. `laptop.env` is deliberately empty; values come from environment or autodiscovery. `scripts/lidar_env.sh` additionally reads `~/.config/lidar_dashboard.env` with a whitelist parser (no shell code).

---

## 3. How to run (quick reference)

```bash
# Live physical sensor, full dashboard (laptop)
sudo ./scripts/start_all.sh --live
# Same on Jetson Nano (uses nano profile: ~/mx_ws, eth0, ~/venvs/mx python)
./scripts/start_all.sh --nano --live

# Replay a bag / folder / clips
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag /path/file.bag
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --file /path/session_folder
./scripts/start_all.sh --bag            # default bag in repo root (auto-found)

# Dashboard only, individual pieces
./scripts/start_web.sh                  # Flask on :5000
./scripts/start_bridge.sh               # live-cloud ROS bridge :8765
SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh
./scripts/start_dem.sh                  # DSM worker (subscribes to backend)
./scripts/start_live.sh                 # sensor driver only
./scripts/start_tunnel.sh               # optional manual cloudflared tunnel

# Standalone recording (no full dashboard)
sudo ./scripts/start_record.sh --nano --live
./scripts/start_record.sh --live --bag          # also save a raw ROS bag
./scripts/start_record.sh --replay /path/x.bag  # validation without sensor
# useful options: --no-web --no-gps --no-dsm --deg=<heading> --session-root DIR --chunk-seconds N

# Manual / repeated DSM processing of a finished session
python3 tools/post_record_dsm.py ~/sayooj/sensor_recording/<date>/<time>
python3 tools/incremental_dsm.py <session_dir> --finalize
```

Environment toggles worth knowing: `NO_TUNNEL=1`, `NO_SLAM=1`, `NO_DEM=1`, `NO_BRIDGE=1`, `SLAM_BACKEND=fastlio2|builtin|external`, `LOOP_CLOSURE=0|1` (default **0**), `FASTLIO_WS`, `LIVOX_IP`, `LIVOX_HOST_IP`, `LIVOX_IFACE`, `DSM_RESOLUTION`, `DSM_FLUSH_S`, `DSM_CORRIDOR_M`, `LIDAR_WEB_PORT`, `LIDAR_DEM_DIR`, `RECORD_DEG`.

Ports: Flask **5000** (all interfaces by default), live bridge ingest **8765**, map exporter ingest **8766**, ROS master **11311**. The internal ingest ports stay on loopback and are never tunneled.

---

## 4. Folder-by-folder inventory

### 4.1 Repository root

| Path | Role |
|---|---|
| `README.md` | **Main user-facing documentation.** Quick start, build FAST-LIO2, commands, profiles, recording formats, DSM pipeline/georeferencing, protocols, troubleshooting, limitations, GPS/SBAS notes. |
| `AGENTS.md` | **Working-context log / engineering history.** Chronological record of every change, measurements, decisions, failed experiments and known issues. Huge (5k+ lines). Reference for "why is it like this?". |
| `claude_answers.md` | Long-form Q&A / diagnostic reports from earlier sessions (DTM era, Gate A audits, Nano, etc.). Historical — some early sections describe removed PDAL/SMRF behavior; see top-of-file current notice in `AGENTS.md`. |
| `r_ans.md` | Answers report on FAST-LIO2 on Nano, per-stage latency, RAM/disk, TOP vs FREE density. Measurement history. |
| `nano_deployment_report.md` | Snapshot of Nano deployment state, shared repo, build environment, readiness checks. |
| `nano_config_comparison.md` | Laptop vs Nano FAST-LIO2 config/build comparison. |
| `nano_fullbag_analysis.md` | Analysis of the 2026-12-14 full-bag Nano run (power mode, backlog, throughput). |
| `nano_fullbag_benchmark.md` | Procedure for the follow-up full-bag benchmark (prepared, not run at time of writing). |
| `report_nano.md` | Report from the later Nano full-bag benchmark runs A–D (FAST-LIO queue/buffer parameters and results). |
| `optimization.md` | Backlog of performance optimization ideas (mostly older PDAL/DEM-era). Not an active spec. |
| `sbas.md` | Feasibility report on SBAS/GAGAN reception with u-blox 7 GPS receiver. |
| `new_ip.md` | Tiny note with current network addresses and `source ~/venvs/mx/bin/activate` reminder. |
| `commANDS` | Operator cheat-sheet for manually recording GPS (gpspipe/gpsd) and LiDAR (rosbag) with Ubuntu 18.04 + ROS Melodic. Note: contains older IP addresses; treat current defaults in `scripts/profiles/nano.env` as authoritative. |
| `requirements.txt` | Install guide comments plus Python 3 `pip` pins: Flask 2.0.3, flask-sock, simple-websocket, Werkzeug, Jinja2, itsdangerous, MarkupSafe, numpy 1.19.5, **`tifffile==2020.9.3`** (last Py3.6-compatible). |
| `.gitignore` | Ignores `*.bag`, `*.pyc`, `__pycache__/`, except `vendor/py2/**`. |
| `.freebuff/` | Local tooling artefact (`project-id`); not part of app. |
| `20261030_221123_mid360s.bag` | Sample/demo bag (1.15 GB) used for replay tests. Ignored by git. |
| `fftest_profile/` | Throwaway Firefox profile created for headless UI testing. Safe to delete. |
| `gps_result_temp/` | Sample GPS logging output from a test (`gps.csv`, `gps_raw.nmea`, `gps.log`, `final_report.txt`). Scratch data. |
| `nano_runs/` | Collected Nano benchmark raw outputs (`env.txt`, `samples.txt`, `mat_pre.txt`, `status_last.json`, `summary.txt`) per run timestamp. Evidence for `report_nano.md` / `nano_fullbag_analysis.md`. |
| `scripts_backup/2026-12-22_12-17-05/` | Snapshot copy of `scripts/` + `tools/` with `MD5SUMS` taken on the Nano **before** the live-DSM feature. Not executed. |
| `tools_backup/2026-12-22_12-17-05/` | Same, for `tools/`. Not executed. |
| `vendor/` | Third-party offline payloads: `vendor/py2/` is vendored Python 2 `scipy` (with compiled modules), `vendor/pdal/` and `vendor/pdal_debs/` are old PDAL payloads from the removed DTM/PDAL era. Keep `vendor/py2` (loop closure / `slam_core` import scipy); PDAL payload is unused by the live code. |

### 4.2 `scripts/` — orchestration shell & helper scripts

| File | Responsibility |
|---|---|
| `start_all.sh` | **Top-level launcher** for the live dashboard stack. Starts roscore if needed, Flask/tunnel, live bridge, SLAM (FAST-LIO2 default, must be explicit to be builtin), DSM worker. Handles `--live`, `--bag`, `--file`, `--follow`, `--nano`, port-in-use guard, child-exit detection, prints URLs. |
| `start_record.sh` | **Standalone recorder launcher.** Starts driver (reuses one already publishing), converter + FAST-LIO2 (`mid360_record.launch`), verifies the running binary/message package, starts `record_session.py`, `record_gps.py`, incremental DSM worker, and optionally the live-only web UI. Handles ordered shutdown, writes `final_report.txt`, runs/falls back to DSM finalization, chown/permissions. |
| `start_record_backup.sh`, `start_record_backup_gps_live_dsm.sh`, `start_record_backup_web.sh` | Historical snapshots of `start_record.sh` at different feature stages. **Do not run as the main path**; kept for reference/rollback. |
| `start_live.sh` | Configures the dedicated sensor Ethernet interface (unmanages NetworkManager, sets host IP `10.77.77.5/24` on `eth0`/`enp0s31f6`), writes runtime Livox driver JSON from template, runs discovery-broadcast self-test, pings sensor (`10.77.77.193`), launches `ros_pkg/.../livox_mid360s_live.launch`, waits for `/livox/lidar`, and prints readiness diagnostics if not publishing. Exits 0 when a driver is already publishing. |
| `start_slam.sh` | Starts the SLAM backend + exporter. Supports `SLAM_BACKEND=fastlio2` (default, finds workspace and verifies binary), `builtin` (portable Python ICP odometry, refused in live unless `ALLOW_BUILTIN_LIVE=1`), `external` (exporter only). `--check` validates and exits; `--nano` applies profile; forwards loop-closure, queue sizes and message package. |
| `start_web.sh` | Starts only the Flask/WebSocket backend (`webapp/app.py`) with the profile's Python 3, default host `0.0.0.0`, prints local + LAN URLs. |
| `start_bridge.sh` | Starts the Python 2 live-cloud ROS bridge (`ros_pkg/.../ros_bridge.py`) on `127.0.0.1:8765`. Sanitizes `PYTHONPATH` and keeps `ros_pkg` on `ROS_PACKAGE_PATH`. |
| `start_dem.sh` | Starts `webapp/dem_service.py` DSM worker. Accepts `DSM_RESOLUTION`, `DSM_FLUSH_S`, `DSM_CORRIDOR_M`, `LIDAR_DEM_DIR`, `LIDAR_DEM_BACKEND`; forwards extra args. |
| `start_tunnel.sh` | Standalone `cloudflared tunnel --url http://localhost:$PORT` wrapper (writes log `/tmp/lidar_cf_tunnel.log`). Normally `tunnel.py` inside the Flask app manages the tunnel automatically. |
| `play_bag.sh` | Bag / folder playback helper. Auto-finds repo bag; `--folder DIR` discovers clips under `DIR` or `DIR/lidar_data`; default mode stitches clips via `tools/stitch_clips.py` into one continuous timeline; `--follow` streams clips as they arrive. Derives topics from the bag. |
| `fastlio2_ws.sh` | **Sourceable resolver** for a workspace with a built FAST-LIO2 binary + `devel/setup.bash`. Order: `$FASTLIO_WS`, `$LIVOX_WS`, `<repo>/slam_ws`, `~/mx_ws`, `~/ws_livox`, then shallow `find` under `$HOME`. Also reports message package (`livox_ros_driver` / `livox_ros_driver2`). |
| `lidar_env.sh` | Sourceable loader for `~/.config/lidar_dashboard.env` (or `$LIDAR_ENV_FILE`). Whitelisted `KEY=VALUE` parsing only, no shell evaluation; environment wins. |
| `machine_profile.sh` | Sourceable profile loader/selector (`laptop`/`nano`/auto), loads `scripts/profiles/<name>.env` via `lidar_env.sh`. |
| `ros_py2_env.sh` | Sourceable helper that strips Python 3 `site-packages` entries from `PYTHONPATH` so ROS Melodic's Python 2 tools (`roscore`, `roslaunch`, `rosbag`, rospy nodes) don't import Py3 code and crash. |
| `profiles/laptop.env` | Laptop profile (empty by design; autodiscovery). |
| `profiles/nano.env` | Nano hardware constants: `FASTLIO_WS=~/mx_ws`, `LIVOX_IFACE=eth0`, IPs. |
| `record_gps.py` | Python 3 GPS logger for a session. Connects to gpsd (`localhost:2947`), writes `gps_raw.nmea` (raw sentences) and `gps.csv` (one row per GGA fix with host/UTC time, lat/lon/alt, geoid sep, fix quality, 2D/3D, sats, HDOP/VDOP, gpsd error estimates, strongest SBAS PRN/system/SNR/used). Reconnects on gpsd drop; retries if gpsd unavailable; SIGINT/SIGTERM flushes cleanly. |
| `record_report.py` | Python 3 generator for **`final_report.txt`**. Reads `session.json`, `index.csv`, `health.csv`, chunk PCD/CSV headers & counts, computes PASS/WARN/FAIL checks, per-chunk table and explanations. `--write` writes atomically into session. |

### 4.3 `webapp/` — Flask backend + browser front end

#### Python backend

| File | Responsibility |
|---|---|
| `app.py` | Entry point and HTTP/WebSocket server. Serves `index.html`, `/api/status` (1 Hz status), `/api/dsm/live` (live DSM preview file with ETag/304), `/api/map/export.pcd`, `/api/map/export.trajectory` (CSV), `/api/map/reset`, `/api/dem/export.tif`, `/api/dem/export.json`; WebSockets `/ws/points` (live cloud), `/ws/map` (global map), `/ws/dem` (DSM); loopback internal endpoints `/internal/map/stream` and `/internal/dem/{patch,status}` used by the exporter and DSM worker; supports `--live-only`, `--live-dsm PATH`, `--no-tunnel`, host/port/ingest/map ports. Starts `FrameIngestServer`, `MapIngestServer`, `DemHub`, and `CloudflareTunnel`. |
| `protocol.py` | Shared binary protocol definitions and encoders/decoders: **LVP1** live frame, **LVM1** global-map tile/trajectory/pose/reset, **LVD1** DSM patch/full. Single source of truth for wire layouts. |
| `frame_hub.py` | Live-cloud store: receives LVP1 frames from bridge (`FrameIngestServer` on 8765), keeps only newest frame, fans out on `/ws/points` with condition waiting (no busy loop), parses bridge HELLO metadata. Also process-running helper (`/proc` scan cached 2 s for `/api/status`). |
| `map_hub.py` | In-memory global map store: per-tile encoded LVM1 messages, trajectory chunks, bounded event log (`deque`), point/tile caps, snapshot + incremental streaming for `/ws/map`. |
| `map_ingest.py` | Loopback TCP server (default 8766) accepting LVM1 messages from `slam_web_bridge.py`. New exporter connection = new mapping session → clears map, notifies `on_new_session` (resets DEM). |
| `dem_hub.py` | In-memory DSM grid store and LVD1 fan-out for `/ws/dem`; bounded event log, stores status/diagnostics, serves authoritative grid to browser/export. |
| `dem_service.py` | **DSM worker** (separate process, NumPy only). Consumes map tiles + poses/trajectory over `/internal/map/stream`, maintains `TrajectoryCorridor`, voxel noise filter (0.3 m, 3×3×3, ≥3 neighbours), robust per-cell elevation (rank-3), incremental grid (rolling median of last 3 observations, `min_cell_hits=1`, `max_jump=0` off), pit/spike diagnostics, pushes LVD1 to Flask `/internal/dem/*`, exports GeoTIFF via `tifffile` (`write_dsm_geotiff`), `dem_meta.json`, and `dsm_export_arrays`. No PDAL/ground classification. |
| `tunnel.py` | Manages automatic Cloudflare Quick Tunnel child process: detects `cloudflared`, parses public `trycloudflare.com` URL from its log, reports status in `/api/status`, restarts on failure (bounded), clean shutdown on exit. Only proxies Flask port; degrades gracefully if `cloudflared` missing. |

#### Front end

| File | Responsibility |
|---|---|
| `templates/index.html` | Single-page UI template: tabs (Dashboard, RViz, View, DSM), cards/controls, legend, HUD elements. Jinja flags for `live_only`. |
| `static/js/app.js` | UI controller: tab switching, `/api/status` polling, reconnecting WebSockets (`/ws/points`, `/ws/map`, `/ws/dem`), live-only mode handling (no map/DEM WS, DSM tab driven by `/api/dsm/live`), live DSM ETag polling, HUD/stats/legend updates, WebGL fallback. |
| `static/js/viewer.js` | Three.js renderer: live cloud point buffers, global map tiled buffers, cameras/views (FRONT/BACK/LEFT/RIGHT/TOP/FREE), TOP distance rings + labels, wheel zoom, colour modes (height / intensity / distance), max-points budget, render loop. |
| `static/js/dem_view.js` | Three.js DSM surface viewer: renders LVD1 `DEM_FULL`/`DEM_PATCH` as 32×32 block meshes, colour ramp by elevation, skips nodata and large elevation steps, stats callback. |
| `static/css/style.css` | Layout, theme, responsive panels, `.live-only` hiding rules. |
| `static/vendor/three.min.js`, `OrbitControls.js` | Vendored Three.js r128 and OrbitControls (no external CDN runtime dependency). |

### 4.4 `ros_pkg/lidar_web_bridge/` — ROS package for live driver & bridge

| File | Responsibility |
|---|---|
| `package.xml`, `CMakeLists.txt` | Catkin package metadata/install rules. |
| `scripts/ros_bridge.py` | Python 2 ROS node subscribing to the live LiDAR `PointCloud2` topic (auto-detects `/livox/lidar`, `/mid360/livox/lidar`, etc.), extracts x/y/z/intensity (with fallbacks for field naming/types, packed rgb), clips intensity 0–255, sends LVP1 frames to `127.0.0.1:8765`. Also tracks IMU for health. Missing topic fails loudly instead of showing frozen UI. |
| `launch/lidar_web.launch` | Launches `ros_bridge.py` (topic/port/stride/max_points args, optional RViz). |
| `launch/livox_mid360s_live.launch` | Launches `livox_ros_driver2` for the MID-360S with runtime config JSON, `xfer_format=0` (PointCloud2), no RViz. Used by `start_live.sh` / recorder. |
| `config/livox_MID360s_live.json` | Driver network config template with `__HOST_IP__` / `__LIDAR_IP__` placeholders replaced at runtime. |
| `rviz/lidar_view.rviz` | Optional RViz config for the bridge launch. |

### 4.5 `slam_ws/` — catkin workspace (FAST-LIO2 + bridge nodes)

| Path | Responsibility |
|---|---|
| `src/CMakeLists.txt` | Symlink to catkin toplevel (`/opt/ros/melodic/.../toplevel.cmake`). |
| `src/FAST_LIO/` | Upstream hku-mars **FAST-LIO2** (git repo itself, not a submodule of this repo). Contains `src/laserMapping.cpp`, `IMU_Processing.hpp`, `preprocess.*`, configs (`config/mid360.yaml` etc.), launch files, `Log/`, `PCD/`. **Local modifications are tracked as patches in `patches/`**, not committed here: Release build type, bounded input queues, lidar buffer cap; message package may be `livox_ros_driver2` on the Nano. Build outputs go to `slam_ws/build` and `slam_ws/devel` (ignored/untracked; may be empty on a fresh checkout). |
| `src/livox_ros_driver/` | Minimal message-definition package for `livox_ros_driver/CustomMsg` + `CustomPoint` (so the converter can advertise/import the message type on a workspace that uses `livox_ros_driver`; the Nano uses `livox_ros_driver2` from its own `~/mx_ws`). |
| `src/lidar_slam_bridge/package.xml`, `CMakeLists.txt` | Catkin package for bridge/recorder nodes and launch/config. |
| `src/lidar_slam_bridge/config/mid360_web.yaml` | **FAST-LIO2 configuration** used for this project (Livox CustomMsg path `lidar_type: 1`, `scan_line: 4`, `blind: 0.5`, `point_filter_num: 3`, extrinsics, mapping covariances, etc.). |
| `src/lidar_slam_bridge/launch/mid360_slam_web.launch` | Live dashboard SLAM launch: converter + `laserMapping` + `slam_web_bridge` exporter. Args include `input_topic`, `custom_topic`, `custom_msg_pkg`, queue sizes (`lidar_queue_size`, `imu_queue_size`), `loop_closure` (default **false**), `lc_*`, `max_voxels` (default 4,000,000), `map_port` (8766), `backend_name`. |
| `src/lidar_slam_bridge/launch/mid360_record.launch` | Recorder-only SLAM launch: converter (optional) + `laserMapping`, same config; no exporter, Flask, bridge, DSM or RViz. Supports direct CustomMsg input (`use_converter:=false`) and `imu_topic`. |
| `src/lidar_slam_bridge/scripts/livox_pc2_to_custom.py` | PointCloud2 → Livox `CustomMsg` converter (Python 2). Uses real per-point `timestamp` field for `offset_time`; refuses malformed input; **fast path serializes with NumPy into pre-serialized bytes published via `rospy.AnyMsg`** (19 bytes/point), validated against genpy serializer at startup with per-point fallback. Chooses `livox_ros_driver` or `livox_ros_driver2` based on `~custom_msg_pkg`. |
| `src/lidar_slam_bridge/scripts/slam_web_bridge.py` | Python 2 exporter. Subscribes odometry + registered cloud (auto-detected topics across FAST-LIO2, Point-LIO, LIO-SAM, DLIO, builtin), voxel-downsamples into 20 m tiles using `slam_voxel.VoxelIndex`, sends only new points as LVM1 to `127.0.0.1:8766`, maintains trajectory, optionally runs loop closure and rebuilds map with `MAP_RESET`. Stats log includes keyframes/loops/dropped/capacity. |
| `src/lidar_slam_bridge/scripts/slam_voxel.py` | `VoxelIndex`: per-tile sorted `int64` packed voxel keys with `searchsorted` membership and `np.insert` merge, capacity cap (warning once, bounded memory), memory accounting. |
| `src/lidar_slam_bridge/scripts/loop_closure.py` | Optional pose-graph/loop-closure backend: keyframe creation from scans, spatial candidate search + point-to-point ICP verification (vendored scipy cKDTree), SE(3) pose-graph optimisation via `scipy.optimize.least_squares` with LM, map rebuild data. Disabled by default (`LOOP_CLOSURE` default 0); must be explicitly enabled. |
| `src/lidar_slam_bridge/scripts/slam_core.py` | Portable built-in ICP odometry core (NumPy/SciPy): voxel downsample, deskew with gyro + per-point timestamps, constant-velocity prediction, point-to-point ICP with SVD/Umeyama, bounded local voxel map. Used by `lidar_odometry.py` and `tools/odometry_eval.py`. Drifts; fallback only. |
| `src/lidar_slam_bridge/scripts/lidar_odometry.py` | Python 2 ROS node wrapping `slam_core.py`, publishes `/Odometry`, `/cloud_registered`, `/path` (+ optional TF); used by `SLAM_BACKEND=builtin`. |
| `src/lidar_slam_bridge/scripts/record_core.py` | **ROS-free recording core** (importable in Py2 and Py3): `PcdStreamWriter` (streaming binary PCD to `.tmp`, header rewritten with real POINTS on close, atomic rename), `CsvWriter`, `RecordingSession` (timestamp-based chunk routing, `index.csv`, `health.csv`), `MultiStreamQueue` (independent bounded per-stream queues + drops/high-water), `LagTracker` (same-clock lag with resets), disk guard, `/proc` samplers, metadata helpers. Unit-tested by `tests/test_record_session.py`. |
| `src/lidar_slam_bridge/scripts/record_session.py` | Python 2 rospy node around `record_core.py`. Subscribes `/cloud_registered`, `/livox/imu`, `/Odometry`; an `AnyMsg` subscriber on raw LiDAR counts input scans cheaply; `/rosout` subscriber counts FAST-LIO2 skip/buffer-full/loop-back messages. Queues callbacks, single writer thread does conversion + I/O; writes chunks, index/health, `session.json`; clean SIGINT/SIGTERM finalization. |

### 4.6 `tools/` — offline tools, evaluation, diagnostics, benchmarks

| File | Responsibility |
|---|---|
| `post_record_dsm.py` | **Batch georeferenced DSM generator** for a finished session. Reads `chunk_*.pcd`, `chunk_*_odom.csv`, `gps.csv`; corridor → global voxel noise filter → rank-3 per 0.5 m cell; georeferences via GPS/SLAM rigid 2D fit (`trajectory_fit`) or anchor-only/calibrated-default heading (`calibrated_default_heading` default **270°** clockwise from north for the standard stationary setup, `--deg` manual override); vertical offset from GPS MSL; writes `dsm_geo.tif` (Float32, UTM, MSL, -9999 nodata, GeoTIFF tags 33550/33922/34735/34737/42112/42113), `dsm_geo.json` (`post_record_geodsm/1`), `dsm_geo.log`, and pure-stdlib PNG previews (`dsm_geo_top.png`, `dsm_geo_iso.png`) with embedded `tEXt` metadata. Uses only NumPy + tifffile. |
| `incremental_dsm.py` | **Incremental DSM worker/finalizer** for live recording. Polls `index.csv` for complete chunks, summarises each into `(coarse corridor cell, DSM cell, 0.3 m voxel)` top-rank z/counts, atomically persists `.dsm_incremental/state.npz`, merges and finalizes on `FINALIZE` flag (corridor/voxel/rank/georef/raster/tif/json/PNGs). Also writes approximate live preview `dsm_live.bin` (LVD1 `DEM_FULL`) + `dsm_live.json` after each closed chunk (bounded raster size, throttled by `--live-snapshot-seconds`, exact-then-approx at finalization). Reuses helpers from `post_record_dsm.py`. Worker detached with `--once`/`--finalize` options for manual/recovery runs. |
| `eval_dsm.py` | Offline **DSM acceptance evaluator**. Runs real DSM stages on a saved `.pcd` map + trajectory CSV, fits ground plane, reports plane-violation %, trajectory height on `ground_like` cells (data-driven ground level + band), ghost cells (default beyond real corridor bound `radius + cell*sqrt(2)`), coverage, timings, memory, and optional plots + JSON. `--legacy` reproduces old aggregator behavior for A/B. |
| `odometry_eval.py` | Python 2 offline evaluation of built-in ICP odometry (`slam_core.py`) on a bag (rate, distance, displacement, optional GNSS comparison). |
| `stitch_clips.py` | Python 2 tool merging multiple short bag clips into one continuous bag on a single increasing timeline (shifts header stamps + Livox per-point timestamps, replaces inter-clip dead time with small seam). Used by `play_bag.sh` default stitched folder mode. |
| `bench_converter.py` | Python 2 benchmark of converter fast path vs naive genpy serialization. Needs ROS + FAST-LIO workspace sourced. |
| `bench_voxel.py` | Benchmark of exporter voxel store (old Python set vs `VoxelIndex` sorted int64 arrays). |
| `sbas_status.py` | Python 3 single-shot SBAS/GPS satellite status report from gpsd (PRNs, signal, whether corrections applied). |
| `sbaswatch.py` | Tiny continuous SBAS watcher printing which SBAS satellite is locked/applied every N seconds via gpsd. |
| `live_check.sh` | Read-only preflight/health checker for an already-running live FAST-LIO2 → DSM stack (topic rates, lag, IMU checks; optional `--record DIR`). Starts/stops nothing. |
| `nano_probe.sh` | Read-only probe on a running stack: delivered vs registered scan rates, CPU split, `/api/status` fields. |
| `nano_bench_slam.sh` | Nano SLAM-half benchmark (converter + FAST-LIO2 + exporter, no Flask/DSM). |
| `nano_bench_full.sh` | Nano full-stack benchmark (`start_all.sh` user path, 90 s sampling). |
| `nano_bench_fullbag.sh` | Nano full-bag benchmark harness (power-mode check, samples, summary). |

### 4.7 `tests/` — unit / regression tests

| File | Responsibility |
|---|---|
| `test_dsm.py` | DSM-only pipeline tests: corridor, voxel noise filter, robust elevation, incremental aggregation, pit/spike diagnostics, LVD1 protocol, GeoTIFF write/read. |
| `test_slam_voxel.py` | `VoxelIndex` sorted int64 voxel store + capacity flags. |
| `test_eval_dsm.py` | Tests for `tools/eval_dsm.py`: plane violation, corridor ghost bound, ground-level estimation, deterministic output. |
| `test_incremental_live.py` | Live DSM preview snapshot validity/atomic replace + incremental helpers. |
| `test_record_session.py` | Recording core: PCD header/body, queues/drops, timestamp chunking, lag tracking, health/index, metadata. |
| `test_record_report.py` | `scripts/record_report.py` PASS/WARN/FAIL logic and report generation. |
| `test_status_lag.py` | `/api/status` lag computation semantics. |
| `test_converter.py` | Python 2 byte-for-byte check of fast `CustomMsg` serializer vs genpy (needs ROS + workspace with `livox_ros_driver*`). |
| `test_loop_closure.py` | Python 2 synthetic room loop-closure regression (detect loop, bounded corrected pose error). |
| `synthetic_feed.py` | Test harness sending synthetic LVP1/LVM1/DEM traffic to the backend (no ROS needed). |

Run commands:

```bash
python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm \
  tests.test_incremental_live tests.test_record_session tests.test_record_report \
  tests.test_status_lag -v
python2 tests/test_loop_closure.py -v
source /opt/ros/melodic/setup.bash
source ~/pdal_dem/fastlio_ws/devel/setup.bash   # or the workspace with livox_ros_driver*
python2 tests/test_converter.py -v
```

### 4.8 `patches/` — tracked patches to external FAST-LIO2 tree

Because `slam_ws/src/FAST_LIO` is not a submodule of this repo, local edits there are not captured by the repo. These patch files are the reproducible record:

| File | Purpose |
|---|---|
| `patches/README.md` | Explains each patch, base commit (`7cc4175`), how to apply/verify and which workspace builds include them. |
| `fast_lio_release.patch` | Replaces hardcoded `Debug` CMake build type with "respect explicit type, default Release". |
| `fastlio_queue_sizes.patch` | Replaces hardcoded `200000` subscriber queues with `common/lid_queue_size` / `common/imu_queue_size` params (live mode uses 3 for lidar, bag keeps 200000). |
| `fastlio_lidar_buffer_cap.patch` | Adds optional cap on internal `lidar_buffer` pending-scan list (default 0=off; Nano run showed cap=3 keeps lag ≤0.4 s and bounds RSS). |

### 4.9 `recording_scripts/record_sensors.sh`

Older/simpler **continuous session recorder script** (bag + optional raw GPS NMEA, one rosbag per session, no split, no FAST-LIO2/DSM). Predecessor to `scripts/start_record.sh`; kept for reference and raw-bag/GPS recording workflows. Uses `lidar_data/` + `gps_data/` layout under `~/sensor_recording/<date>/recording_<time>/`.

### 4.10 `vendor/`

- `vendor/py2/` — vendored Python 2 scipy (and dist-info) for machines/workspaces lacking system `python-scipy`. Imported by `loop_closure.py` / `slam_core.py` in ROS Python 2 when needed. Keep.
- `vendor/pdal/`, `vendor/pdal_debs/` — old PDAL offline payload from removed DTM era; **unused by current DSM-only code** (PDAL is not imported anywhere).

### 4.11 Build / runtime artefacts (not source, safe to clean)

- `slam_ws/build/`, `slam_ws/devel/` — catkin build products; may be absent/empty in a fresh checkout. FAST-LIO2 binary usually lives in an external workspace (`~/pdal_dem/fastlio_ws` on laptop, `~/mx_ws` on Nano), discovered by `fastlio2_ws.sh`.
- `webapp/static/vendor/` — tracked JS libraries (not build output).
- `__pycache__/`, `*.pyc` — ignored bytecode (except `vendor/py2/**`).
- `fftest_profile/`, `gps_result_temp/`, `.freebuff/` — local scratch/test artefacts.
- `nano_runs/`, `scripts_backup/`, `tools_backup/` — evidence/backup snapshots, not used at runtime.
- `20261030_221123_mid360s.bag` — demo bag, gitignored.

---

## 5. Documentation map — what each markdown is for

| Doc | Audience | Status / How to use |
|---|---|---|
| **`README.md`** | End users / operators | **Current authoritative how-to.** Start here for install/build, run commands, options, output formats, protocols, troubleshooting, limitations. |
| **`AGENTS.md`** | Maintainers / future sessions | **Engineering log / working context.** Chronological by date; contains the "CURRENT IMPLEMENTATION" banner at top and detailed change records, measured numbers, failures. Read the latest sections for current truth; older sections may describe removed features (PDAL/SMRF/DTM). |
| `claude_answers.md` | Maintainers / research guide | Long Q&A/diagnostic archive (e.g., DSM review §15/16, earlier DEM/DMT reports). Historical; not all sections reflect current code. |
| `r_ans.md` | Maintainers | Measurements/answers on Nano, latency, memory, TOP vs FREE rendering. |
| `nano_deployment_report.md`, `nano_config_comparison.md`, `nano_fullbag_analysis.md`, `nano_fullbag_benchmark.md`, `report_nano.md` | Nano maintainers | Dated snapshots/benchmarks of Jetson Nano state, config parity, power mode, FAST-LIO2 queues/buffers and full-bag throughput. |
| `optimization.md` | Maintainers | Historical optimization backlog (written before DSM-only switch; some suggestions reference removed PDAL/DEM). |
| `sbas.md` | GPS maintainers | SBAS/GAGAN feasibility report for u-blox 7 receiver. |
| `new_ip.md`, `commANDS` | Operators | Quick notes: IP addresses / venv activation; manual GPS+LiDAR recording steps (contains old IPs). Use `scripts/profiles/nano.env` and `start_live.sh` defaults as source of truth. |
| `patches/README.md` | Maintainers | How the external FAST-LIO2 patches work and how to apply/build. |
| **`repo.md`** (this file) | Guide / new interns | Repository map: folders, files, responsibilities, architecture, conventions. |

---

## 6. Protocols and data formats (cheat sheet)

### Wire protocols (`webapp/protocol.py`, `frame_hub.py`)

- **LVP1** — live cloud frame, bridge → backend and backend → browser.
  `magic "LVP1" | u32 count | f64 stamp | u32 seq | u16 frame_id_len | u16 pad | frame_id padded | count*(f32 x,y,z,intensity)`.
- **LVS1** — bridge/export HELLO JSON (`magic "LVS1" | u32 json_len | json`).
- **LVM1** — global map, exporter → backend → browser.
  Header `magic "LVM1" | u8 type | 3 pad | payload`.
  Types: `1 TILE_ADD` (tile indices tx/ty/tz + points x,y,z,intensity), `2 TRAJECTORY_APPEND` (start_index, count, xyz f64), `3 POSE` (stamp + xyz + quaternion), `4 RESET`.
- **LVD1** — DSM, worker → backend → browser.
  Header `magic "LVD1" | u8 type | 3 pad | payload`.
  Types: `1 PATCH` (origin, resolution, grid size, dirty rect, nodata, heights), `2 FULL` (full grid).

### Recording session outputs (`~/sayooj/sensor_recording/<date>/<HH-MM-SS>/` by default)

- `chunk_NNNN.pcd` — binary PCD, `x y z intensity` float32, frame `camera_init`, no downsampling; header `POINTS` fixed on close; written `.tmp` then renamed.
- `chunk_NNNN_imu.csv` — `stamp_ros_s,host_stamp_s,acc_x_g,acc_y_g,acc_z_g,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s` (raw driver units: accel in **g**, gyro in rad/s; epoch seconds, host vs ROS receive time).
- `chunk_NNNN_odom.csv` — `stamp_ros_s,host_stamp_s,x_m,y_m,z_m,qx,qy,qz,qw` + 6 twist fields (FAST-LIO2 twist is usually zero).
- `index.csv` — one row per closed chunk; includes `input_scans`, `registered_scans`, `registered_pct`, late-row counts, `scans_processed`/`dropped_scans` = `n/a` (not observable from FAST-LIO2).
- `health.csv` — 1 Hz CPU%, temp, freq, disk free, queue depths/drops, lag, cloud/imu/odom rates, recording active.
- `session.json` — schema `lidar_record_session/2`; platform/profile/power mode, SLAM binary/type/message package/topics, sensor/extrinsics, units/timestamp conventions, git commit/dirty, queue/reorder settings, lag semantics, errors, status.
- `gps.csv`, `gps_raw.nmea` — whole-session GPS fixes + raw NMEA (see `scripts/record_gps.py`).
- `final_report.txt` — PASS/WARN/FAIL health report (`scripts/record_report.py`).
- DSM outputs: `dsm_geo.tif`, `dsm_geo.json`, `dsm_geo.log`, `dsm_geo_top.png`, `dsm_geo_iso.png`.
- Incremental worker state: `.dsm_incremental/state.npz`, `worker_status.json`, `FINALIZE`, and live preview `dsm_live.bin` / `dsm_live.json`.
- Logs: `recording.log`, `recorder.stdout.log`, `slam.log`, `driver.log`, `roscore.log`, `gps.log`.
- `dsm_geo.tif` GeoTIFF tags: `33550` ModelPixelScale, `33922` ModelTiepoint, `34735` GeoKeyDirectory (projected, EPSG:326xx/327xx, PixelIsArea), `34737` citation, `42112` GDAL metadata, `42113` GDAL_NODATA (`-9999`). Heights in metres above MSL; raster north-up UTM. PNGs are previews only (metadata embedded as `tEXt`).

### Dashboard exports (`webapp/app.py`)

- `/api/status` — JSON status (cloud/bridge, SLAM, map, DSM, tunnel, lag, live preview metadata).
- `/api/map/export.pcd` — accumulated global map PCD (note: header/body race if exported while map is still growing; export after stop for exactness).
- `/api/map/export.trajectory` — CSV x,y,z trajectory.
- `/api/dem/export.tif`, `/api/dem/export.json` — current DSM GeoTIFF/metadata.
- DSM files also exported to `LIDAR_DEM_DIR` (default `/tmp/lidar_dem`: `current.tif`, `dem_meta.json`).

---

## 7. Important rules / invariants / gotchas

1. **DSM only.** Do not reintroduce PDAL, SMRF, ground classification, halo tiles, `ground_points.pcd`, or `pdal_failures` gate into `webapp/dem_service.py`. The DSM worker is NumPy-only.
2. **Runtime DSM defaults** (don't change without a measurement): `DSM_RESOLUTION=0.5`, `DSM_FLUSH_S=2`, `DSM_CORRIDOR_M=30`, `--batch-points 20000`, median-of-last-3 observations, `min_cell_hits=1`, `max_jump=0` (off; if set only rejects downward steps), pit/spike are diagnostics only (`pit_max_hits=0`).
3. **Loop closure off by default** (`LOOP_CLOSURE=0`, launch `loop_closure:=false`); must be explicitly enabled. It can rewrite/rebuild the map and triggers `MAP_RESET` (which resets the DEM).
4. **FAST-LIO2 is the default SLAM backend**; `builtin` ICP drifts ("tornado" if used live/looping) and is refused in live mode unless `ALLOW_BUILTIN_LIVE=1`. No silent backend fallback.
5. **Python 2 vs Python 3.** All ROS nodes/tools meant to run under ROS Melodic use `#!/usr/bin/env python2` (`ros_bridge.py`, `livox_pc2_to_custom.py`, `slam_*_bridge.py`, `lidar_odometry.py`, `record_session.py`, `record_core.py`, `tools/stitch_clips.py`, `tools/odometry_eval.py`, `tests/test_converter.py`, `tests/test_loop_closure.py`). Flask, DSM tools, report/GPS scripts are Python 3. An activated Python 3 venv must not leak its `site-packages` into `PYTHONPATH` for ROS commands — scripts call `source scripts/ros_py2_env.sh && ros_py2_sanitize` before sourcing ROS.
6. **ROS's `setup.bash` consumes positional args** (`"$@"` is forwarded to `_setup_util.py`). All scripts save/clear/restore args around `source /opt/ros/melodic/setup.bash`.
7. **FAST-LIO2 workspace selection** uses `fastlio2_ws.sh`: `$FASTLIO_WS` wins and a bad value is an error; otherwise candidates `<repo>/slam_ws`, `~/mx_ws`, `~/ws_livox`, then shallow discovery under `$HOME` (finds `~/pdal_dem/fastlio_ws` on the laptop). A candidate counts only if both executable `devel/lib/fast_lio/fastlio_mapping` and `devel/setup.bash` exist. Message package (`livox_ros_driver` vs `livox_ros_driver2`) is read from the build and forwarded as `custom_msg_pkg`.
8. **Live sensor network.** Dedicated Ethernet interface must be unmanaged by NetworkManager (`nmcli device set <iface> managed no`) before setting the host IP, otherwise DHCP timeout flushes the address and the SDK discovery broadcast fails (`Detection lidars failed` / `ENETUNREACH`). Defaults: LiDAR `10.77.77.193`, host `10.77.77.5/24`, laptop iface `enp0s31f6`, Nano `eth0`. Only one driver/client may own the sensor.
9. **Live preflight / record safety.** `start_record.sh` refuses `builtin`, verifies the running `/laserMapping` binary/workspace/message types before creating files, detects `rosbag play`, `/use_sim_time`, unexpected `/livox/lidar` publisher, free web/ingest ports, and low disk.
10. **Chunk writes are timestamp-based, not arrival-based.** Open chunks persist for `--reorder-seconds` (5 s) to absorb reordering; late rows are kept and counted, never silently dropped. PCD `.tmp` is never read by the worker; only complete `index.csv` rows + `.pcd`.
11. **Lag semantics.** `fastlio_lag_s` = latest raw LiDAR input header.stamp − latest `/cloud_registered` header.stamp, same sensor/bag clock. Steady −0.1 s is normal (input stamped at scan start, cloud at scan end). Huge values (>600 s) mean different clock domains and are marked invalid; >3600 s blank guard in recorder health.
12. **GPS/DSM heading.** FAST-LIO2 starts with `rot=I` so SLAM map axes are the sensor's initial body axes, not north. For stationary recordings `post_record_dsm.py` uses **calibrated default heading 270° clockwise from north** (SLAM +Y = LiDAR forward, map +X = 90° clockwise from forward). Explicit `--deg H` overrides. For moving sessions (≥3 m SLAM translation) a robust 2D GPS/SLAM fit (`trajectory_fit`) recovers heading per session. A correctly oriented raster in QGIS depends on this; don't hand-rotate the GeoTIFF in QGIS (that breaks tags vs pixels).
13. **Server serving cost fixes** (keep them): `/ws` loops must condition-wait (no busy spin); `/api/status` process check cached (2 s TTL); event logs bounded (`deque`); map tile messages encoded once; GeoTIFF encoding outside grid lock. Ports 8765/8766 are loopback-only and guarded by local-request checks.
14. **Tifffile pinned** `2020.9.3` (last Py3.6-compatible). GeoTIFF write failures must be logged and exposed (`geotiff_error`), not swallowed.
15. **Bytecode is untracked** (`*.pyc`, `__pycache__` ignored; `vendor/py2/**` exempt).
16. **The `.bag` in the repo root is ignored by git**, sample playback only.
17. **`scripts/*.sh` require bash** and use `bash -n` as a sanity check. JS syntax check with `node --check`.
18. **Nano power mode matters:** 5 W powers down 2 of 4 cores → FAST-LIO2 ~7.7–8.5 Hz; MAXN gives 4 cores → ~10 Hz. Scripts warn/report but do not change `nvpmodel`.
19. **Dashboard binding** defaults to `0.0.0.0` (LAN reachable). No authentication on pages/WebSockets — only expose on trusted networks; internal ingest endpoints reject non-loopback.
20. **Map export race:** `/api/map/export.pcd` writes header from stats while tiles may still grow; export from a finished run for exact counts.

---

## 8. Current state, known limitations and open items

- **DSM acceptance:** plane-violation pass; near-path ground surface reproduced to ~6.5 cm P90 on the Gate A map; far-ghost metric now honest (corridor admits up to `radius + cell·√2 ≈ 37.07 m`); full map coverage beyond corridor is outside scope unless a second final pass is added.
- **Near-path ground sample** can be small where canopy dominates; always report the cell count with the P90.
- **FAST-LIO2 is odometry, not loop-closing SLAM** by default (loop closure optional, off).
- **Loop closure** can pause cloud callbacks and resets the DEM on correction; false loops possible in repetitive geometry.
- **Built-in ICP backend** is portable but drifts; only fallback.
- **Native `livox_ros_driver2` CustomMsg** direct input (`--custommsg`) exists but requires a workspace built against `livox_ros_driver2` and was not fully tested on a moving sensor; converter path (`xfer_format=0`) is the proven default.
- **Nano** validated for recording/replay at ~10 Hz in MAXN; 5 W is slower; performance numbers for laptop may not carry over.
- **No survey/GNSS ground truth** for absolute accuracy checks; sensor height inferred from data.
- **Absolute timestamps** on Mid-360 without GPS/PTP sync come from host receive clock (`high_resolution_clock`), not a sensor internal clock; IMU and odom CSV `stamp_ros_s` and `host_stamp_s` are both host epoch (transport delay ~1–2 ms).
- **Incremental DSM** state is retained after finalization for crash recovery; no automatic compaction; memory scales with unique voxel/cells on long walking sessions.
- **Documentation drift:** `AGENTS.md` and older md files are chronological logs; when in doubt, trust `README.md`, the actual code, and the most recent `AGENTS.md` sections.

---

## 9. Suggested onboarding path

1. Read **`README.md`** sections 1–4 and 10–12 (what it is, build/run, pipeline, protocols).
2. Skim **`repo.md`** (this file) §2–§7.
3. Run the **Python 3 unit tests** to confirm environment:
   ```bash
   python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm \
     tests.test_incremental_live tests.test_record_session tests.test_record_report \
     tests.test_status_lag -v
   ```
4. Try a **headless/bag run** or the **synthetic feed** (`tests/synthetic_feed.py`) + Flask if no sensor is attached.
5. For live work: verify `./scripts/fastlio2_ws.sh` resolution via
   `source scripts/fastlio2_ws.sh && fastlio2_find_workspace "$PWD"`,
   check sensor link with `ip -br addr` and `ping 10.77.77.193`, then
   `sudo ./scripts/start_all.sh --live` (laptop) or `./scripts/start_all.sh --nano --live`.
6. For recorder work: `sudo ./scripts/start_record.sh --nano --live`, inspect
   `~/sayooj/sensor_recording/<date>/<time>/final_report.txt`, `session.json`,
   `dsm_geo.json`.
7. Before changing behavior, check the relevant **`AGENTS.md`** section for measurements/rationale and the invariants in §7 above.

---

*Maintainers: keep `README.md` current for operators and append new dated sections to `AGENTS.md` when you change behavior or measure something — this repo's history lives there, not only in git commit messages.*
