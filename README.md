# LiDAR Live — Livox Mid-360 web dashboard with FAST-LIO2 and a DSM

A **read-only** web dashboard for a Livox Mid-360 / Mid-360S LiDAR:

* **RViz** remains the ground-truth viewer and is left untouched.
* **FAST-LIO2** registers the scans and publishes odometry, the registered cloud
  and a path.
* A **SLAM web exporter** streams that map, pose and trajectory to the backend.
* **Flask** relays binary frames over WebSockets and serves a **Three.js** UI.
* A **DSM worker** builds an incremental Digital **Surface** Model (highest
  robust surface per 0.5 m cell — terrain, vehicles, walls, roofs, canopy) and
  writes a GeoTIFF.

There is **no DTM / bare-earth processing** anywhere in the live path: no PDAL,
no SMRF, no ground classification, no ground-point product. An earlier revision
had one; it was removed on 2026-12-09 because it dominated CPU and produced
unstable results on sparse cells.

Non-goals: object detection / ML, modifying RViz, text/JSON point transport
(frames are binary).

---

## 1. Data flow

```
Livox Mid-360S                      (UDP, 10.77.77.193 -> host 10.77.77.5)
   │  driver: livox_ros_driver (xfer_format=0)
   ▼
/livox/lidar  (sensor_msgs/PointCloud2, x y z intensity tag line timestamp)
/livox/imu    (sensor_msgs/Imu, 200 Hz, 6-axis: orientation is zero)
   │
   ├── livox_pc2_to_custom.py ──► /livox/lidar_custom  (CustomMsg, 19 B/point)
   │                                  │
   │                                  ▼
   │                         FAST-LIO2 (fast_lio/fastlio_mapping)
   │                                  │ /Odometry          (camera_init)
   │                                  │ /cloud_registered  (camera_init)
   │                                  │ /path, TF camera_init -> body
   ▼                                  ▼
ros_bridge.py                    slam_web_bridge.py  (voxel de-dup, tiles)
   │ TCP 127.0.0.1:8765                │ TCP 127.0.0.1:8766 (LVM1 bytes)
   ▼                                  ▼
Flask (webapp/app.py)  ◄──────────────┘   (frame hub, map ingest, map hub)
   │  /ws/points  (live cloud, LDS1)      │  /ws/map  (global map, LVM1)
   │  /ws/dem     (DSM raster, LVD1)      │  /api/*  (status, exports)
   ▼
Browser (Three.js): LIVE cloud, GLOBAL MAP + trajectory, DSM height map
                                ▲
                                │ /internal/map/stream + /internal/dem/*
                        dem_service.py (Python 3, NumPy DSM)
```

Everything the dashboard needs is derived read-only from ROS topics; no module
publishes a transform, a cloud or a pose back into ROS.

---

## 2. Hardware and software

| Item | Value |
| --- | --- |
| LiDAR | Livox Mid-360 / Mid-360S, firmware as shipped by the vendor |
| Sensor address / host address | `10.77.77.193` / `10.77.77.5/24`, dedicated NIC `enp0s31f6` |
| OS | Ubuntu 18.04.6 LTS (laptop: x86-64; Jetson Nano: aarch64) |
| ROS | Melodic (Python 2.7 nodes) |
| Web backend | Python 3.6, Flask + flask-sock |
| SLAM | FAST-LIO2 (hku-mars/FAST_LIO, commit `7cc4175`), built **Release** |
| GPU | not required and not used |
| Browser view | Three.js (vendored), WebGL2 with a 2D fallback |

The scripts hardcode `/opt/ros/melodic/setup.bash`. ROS Melodic is Python 2;
the dashboard is Python 3. The scripts strip Python 3 entries from
`PYTHONPATH` (`scripts/ros_py2_env.sh`) before sourcing ROS, so an activated
venv cannot break `roscore`/`rosbag`/`rospy`.

---

## 3. Components

| File | Role |
| --- | --- |
| `ros_pkg/lidar_web_bridge/scripts/ros_bridge.py` | `/livox/lidar` → binary frames → `127.0.0.1:8765` (live cloud). |
| `slam_ws/src/lidar_slam_bridge/scripts/livox_pc2_to_custom.py` | `PointCloud2` → Livox `CustomMsg` for FAST-LIO2. Uses the real per-point `timestamp`; refuses to fabricate timing. |
| `slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py` | Global map exporter: voxel de-dup, 20 m tiles, pose and trajectory. |
| `slam_ws/src/lidar_slam_bridge/scripts/slam_voxel.py` | Per-tile **sorted int64** voxel keys, capacity handling (see §7). |
| `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch` | converter + `laserMapping` + exporter. |
| `webapp/dem_service.py` | Incremental DSM worker (NumPy only). |
| `webapp/app.py`, `map_ingest.py`, `map_hub.py`, `dem_hub.py`, `protocol.py` | Flask backend, ingest, LVM1/LVD1 framing. |
| `webapp/static/js/viewer.js`, `dem_view.js`, `app.js` | Three.js rendering and UI. |
| `scripts/start_all.sh` | One-command stack (backend, master, DSM, playback/driver, SLAM, bridge). |
| `scripts/start_live.sh` | Livox driver + network setup for the physical sensor. |
| `tools/eval_dsm.py` | Offline DSM quality evaluation (§10). |
| `tools/bench_converter.py`, `tools/bench_voxel.py` | Micro-benchmarks (§10). |
| `tools/sbas_status.py` | GNSS satellites, C/N0 and SBAS status from gpsd — no root (§13). |
| `patches/fast_lio_release.patch` | Tracked FAST-LIO2 Release patch (§5). |

---

## 4. Install

```bash
# ROS Melodic + Python 2 dependencies (bridge, rosbag, scipy for the built-in ICP)
sudo apt install -y ros-melodic-ros-base ros-melodic-rosbag ros-melodic-tf \
                    ros-melodic-sensor-msgs ros-melodic-nav-msgs \
                    python-numpy python-scipy

# Python 3 web dependencies (user install, no root)
python3 -m pip install --user -r requirements.txt
```

`requirements.txt` pins the Python 3.6-compatible set, including
`tifffile==2020.9.3` (GeoTIFF writer; 2020.9.3 is the last release that
installs on Python 3.6 — do not "upgrade" it on Ubuntu 18.04 / JetPack 4.x).
`pdal` is **not** required and should not be installed for the DSM pipeline.
Cloudflare Tunnel is optional (`NO_TUNNEL=1` skips it).

## 5. Build FAST-LIO2 (Release)

The FAST-LIO2 checkout at `slam_ws/src/FAST_LIO` is not a git submodule of this
repository, so upstream's hardcoded `SET(CMAKE_BUILD_TYPE "Debug")` must be
patched — otherwise `-DCMAKE_BUILD_TYPE=Release` is ignored and the mapping node
runs 2–3x slower. The patch is tracked here:

```bash
cd slam_ws/src/FAST_LIO
git apply ../../../patches/fast_lio_release.patch

cd ../..
source /opt/ros/melodic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

Verify the build type: `grep CMAKE_BUILD_TYPE slam_ws/build/CMakeCache.txt`
must say `Release` (see `patches/README.md` for more checks, the exact upstream
revision, and the workspace precedence used by `scripts/start_slam.sh`).

---

## 6. Run

### 6.1 One command (recommended)

```bash
# replay a recorded bag once; the whole stack stops when the bag ends
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag \
  /home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag

# replay a recording session folder (one bag or several clips, stitched)
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --file \
  /home/rajesh/sensor_recording/2026-12-08/recording_204159

# physical sensor (starts the Livox driver and configures the NIC)
sudo ./scripts/start_all.sh --live
```

Then open <http://127.0.0.1:5000/> (or `http://<lan-ip>:5000/` from another
machine on the same network) and hard-refresh with **Ctrl+Shift+R** after
front-end edits.

**`SLAM_BACKEND=fastlio2` is not optional.** Without it the default backend is
the bundled ICP odometry (`builtin`), which has no IMU/gravity constraint and
drifts badly over a long walk — see §11 (the "tornado").

### 6.2 Terminal by terminal

Use four terminals, in this order, all with ROS sourced:

```bash
source /opt/ros/melodic/setup.bash
cd /home/rajesh/rviz_web_app
```

| # | Terminal | Command |
| --- | --- | --- |
| 1 | ROS master | `roscore` |
| 2 | Web backend | `./scripts/start_web.sh` |
| 3 | SLAM (FAST-LIO2 + exporter) | `SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh` |
| 4 | Bag replay | `./scripts/play_bag.sh /path/to/session.bag` (once; add `BAG_LOOP=--loop` **only** without a stateful SLAM backend) |
| 4′ | Live sensor instead of a bag | `./scripts/start_live.sh` (needs root for the NIC setup) |
| — | Live cloud bridge (optional second view) | `./scripts/start_bridge.sh` |
| — | DSM worker (started automatically by `start_all.sh`) | `./scripts/start_dem.sh` |

Playback **must** start after the master and before/at the same time as SLAM:
`play_bag.sh` is a plain `rosbag play`, and the SLAM nodes auto-detect the
topics, so the order only affects the first seconds.

`scripts/start_all.sh` already does all of this in the right order and tears
everything down at the end of the bag.

### 6.3 Individual components

```bash
./scripts/start_web.sh                       # Flask only (behind the tunnel too)
./scripts/start_dem.sh --resolution 0.5      # DSM worker only
SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh
SLAM_BACKEND=external SLAM_NAME=fast-lio2 ./scripts/start_slam.sh   # exporter against a node you launched
./scripts/start_bridge.sh                    # live cloud for /ws/points
./scripts/play_bag.sh <bag>                  # one pass, no loop
./scripts/start_live.sh --dry-run            # show the live network/config plan
```

Useful environment variables: `NO_TUNNEL`, `NO_DEM`, `NO_SLAM`, `NO_BRIDGE`,
`FASTLIO_WS`, `LIDAR_TOPIC`, `LOOP_CLOSURE=1`, `LIDAR_DEM_DIR`,
`DSM_RESOLUTION`, `DSM_FLUSH_S`, `DSM_CORRIDOR_M`, `BAG_LOOP=--loop`,
`LIVOX_IP`, `LIVOX_HOST_CIDR`, `LIVOX_IFACE`.
`./scripts/start_all.sh --help` lists the rest.

Checking a configuration without starting anything:

```bash
SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh --check   # workspace + binary + launch
./scripts/start_live.sh --dry-run                       # NIC/config/launch plan
```

`start_slam.sh --check` exists because every "is FAST-LIO2 wired up?" question
used to start a persistent `roslaunch` and leave a second SLAM node on the
network. `start_all.sh` refuses to start if port 5000, 8766 or 8765 is already
in use, so a restart can never silently attach the new components to an old
backend. `start_live.sh` exits 0 when a Livox driver is already publishing
instead of parking in a loop forever.

---

## 7. Global map, voxels and the DSM

### 7.1 Exporter

* Voxel size 0.15 m, tiles 20 m, only **new** voxels are sent.
* Storage: each tile is a **sorted `int64` array** of packed 21-bit voxel keys
  (`searchsorted` membership, `np.insert` merge). This replaced a Python
  `set` of ints: ~8 bytes per voxel instead of ~60–80, and no per-point Python
  loop.
* Capacity: `~max_voxels` (launch argument, default **4,000,000** ≈ 32 MB of
  keys). When it is reached the exporter logs a warning once and stops adding
  voxels; raise it if RAM allows (`roslaunch ... max_voxels:=8000000`).
* Trajectory is published as a `nav_msgs/Path`-independent stream of x,y,z.

### 7.2 DSM worker

Per batch (flushed at 20,000 points or 2 s):

1. **trajectory corridor** — 30 m around the walked path (5 m lookup grid).
   The grid makes this a *conservative superset*: a whole 5 m cell is kept when
   its near edge is inside the radius, so real surface out to
   `radius + cell·√2` (~37 m for the defaults) is admitted. That is intended —
   it never drops valid surface — and the DSM evaluator's ghost metric measures
   against exactly that bound (see §10);
2. **voxel noise filter** — a point survives if its 0.3 m 3×3×3 voxel
   neighbourhood holds ≥3 occupied voxels;
3. **robust batch elevation** — the 3rd-highest z per 0.5 m cell *within the
   batch* (a lone stray return cannot define a surface);
4. **rolling aggregation** — the cell keeps its last **three** independent
   observations and publishes their median. A single batch publishes a cell
   (`--min-cell-hits 1`): the exporter sends each voxel only once, so requiring
   two batches only hid legitimate surface. A surface may rise **without a
   jump limit** (a wall seen low, then its roof), and one isolated high outlier
   is out-voted by the other two observations.
5. **pit/spike diagnostics** (supplementary only; walls and kerbs legitimately
   differ from their 5×5 neighbourhood).

There is no temporal persistence claim: the exporter never re-sends a voxel, so
the DSM has no repeated observation of the same voxel per scan. Moving objects
are not filtered by the two-batch rule (it is gone) — only by the spatial noise
filter.

### 7.3 Exports

`LIDAR_DEM_DIR` (default `/tmp/lidar_dem`), rewritten every 20 s:

| File | Content |
| --- | --- |
| `current.tif` | Float32 DSM GeoTIFF, 0.5 m pixels, nodata `-9999`, north-up (TIFF row 0 = north). `ModelPixelScale` = resolution, tiepoint = north-west corner, `GeoKeyDirectory` = projected / PixelIsArea, `GDAL_NODATA`, citation in `GDAL_METADATA`. Coordinates are **local metres** of the SLAM map frame — no geographic CRS is claimed. |
| `dem_meta.json` | Surface type, origin, size, resolution, min/max elevation, counts, diagnostics, and `geotiff_error` (null on success; an export failure is logged to stderr and reported in `/api/status`). |

Also available over HTTP: `/api/map/export.pcd`, `/api/map/export.trajectory`
(CSV of x,y,z), `/api/dem/export.tif`, `/api/dem/export.json`,
`/api/status`.

---

## 8. Wire protocols

* **Live cloud** (`/ws/points`, and the bridge's TCP ingest): LDS1 header
  (magic, count, timestamp) + N × (x, y, z, intensity) float32.
* **Global map** (`/ws/map`, TCP 8766 and `/internal/map/stream`): LVM1
  messages — `HELLO`, `MAP_TILE_ADD(tx,ty,tz,count,points)`, `MAP_POSE`,
  `MAP_TRAJECTORY(start_index, count, xyz)`, `MAP_RESET`. Tiles are 20 m
  cubes of voxel-deduplicated float32 x,y,z,intensity.
* **DSM** (`/ws/dem`, `/internal/dem/patch`): LVD1 `DEM_FULL` (whole grid) or
  `DEM_PATCH` (rectangle) with origin, resolution, width/height, rectangle,
  nodata and a little-endian float32 payload. A PATCH without a preceding FULL
  is rejected (the worker then resends FULL). Any reset (new SLAM session,
  `MAP_RESET`, loop-closure correction) clears the grid.

---

## 9. Dashboard

Three camera views (FRONT/BACK/LEFT/RIGHT), an overhead TOP view with 5 m range
rings, and a FREE orbit view. Colour modes: Height, Intensity, Distance
(smoothed 99th-percentile range). Wheel zoom: FOV in the fixed perspective
views, `zoom` in TOP, OrbitControls in FREE VIEW. The DSM tab shows the height
map from `/ws/dem` and skips quads whose corner difference exceeds
`maxStep` (1.5 m) so a no-data edge cannot stretch into a spike.

### 9.1 Serving cost (measured)

The backend is IO-bound, not CPU-bound: on a 4-core laptop, with the real
protocols fed at live rates (19,968-point scans at 10 Hz, 2,000 map points/s,
the real DSM worker running), the Flask process used **7.2 % of one core with
all three WebSockets and the 1 Hz status poll connected**. Per endpoint
(cumulative, % of one core):

| Consumer added | before | after |
| --- | ---: | ---: |
| ingest only | 4.0 | 3.4 |
| + `/api/status` @ 1 Hz | 8.9 | 4.7 |
| + `/ws/dem` | 9.7 | 4.6 |
| + `/ws/map` | 15.9 | 6.6 |
| + `/ws/points` | **101.2** | **7.2** |

Two things dominated, both fixed in `webapp/`:

* `/ws/points` busy-waited. `FrameHub.wait_for_frame` skipped its condition
  wait whenever a frame was already held — true for every client after its
  first frame — so the socket thread spun for the rest of every 100 ms scan
  interval. A connected browser kept a whole core busy.
* `/api/status` took 17.5 ms because `frame_hub` scanned `/proc` twice per
  request (once for `rviz`, once for `cloudflared`, ~7 ms per scan). One cached
  scan (2 s TTL) serves all of them; the call is now **2.1 ms**.

Also bounded/cheapened: the map and DSM event logs are now `deque(maxlen=…)`
(they grew for the whole session before, keeping every payload alive), and a
`/ws/map` snapshot reuses the already-encoded tile messages instead of re-packing
the whole map on every connect (**0.1 ms instead of 27 ms** for a 2 M-point
map), and the GeoTIFF raster is copied under the grid lock but encoded and
written outside it, so an export cannot stall the DSM worker.

### 9.2 Estimator lag (`lag_s`) and input queues

`/api/status` keeps `slam.pose_age_s` (wall-clock age of the last odometry
message) and adds:

* `slam.lag_s` = newest `/livox/lidar` header stamp − newest `/Odometry` header
  stamp, both ROS time. Positive means the estimator is still processing data
  older than the newest scan; **0.1 s is healthy**, **> 1 s raises
  `lag_warning`**. It is not derived from arrival times, so a bag played at
  0.6x is not reported as lagging.
* `slam.lag_state` (`ok` | `behind` | `unknown`) and `lag_reason`
  (`missing_timestamp` | `timestamp_reset`). A bag loop or ROS clock jump makes
  the difference huge; that is reported as `unknown`, not as a warning.

The SLAM card shows the value as **Estimator lag** and switches its badge to
`LAGGING` past the threshold.

FAST-LIO2's subscriber queues are now separate and configurable
(`lidar_queue_size`, `imu_queue_size`, default 200000 each):

* **live** (`start_all.sh --live`) passes a LiDAR queue of **3**. A full queue
drops the *oldest* scans (ROS behaviour) instead of holding ~1.4 GB of stale
`CustomMsg`; the estimator logs the shortfall.
* **bag playback** keeps 200000 so every recorded scan can still be processed.
  To give a slow host more time instead of dropping, slow the bag:
  `BAG_RATE=0.6 ./scripts/start_all.sh --bag <bag>` (or `BAG_RATE=0.6` with
  `play_bag.sh`). 0.6x is a starting point, not an optimum.
* The **IMU** queue is deliberately not lowered: dropping IMU samples corrupts
  the pre-integration interval. It is configurable but stays large.

The subscriber queue is **not** what bounds staleness. FAST-LIO2's callbacks
return after preprocessing and put the scan in an internal list, so the node
falls behind in that list even when the ROS queue is small. The list is now
bounded by `lidar_buffer_size` (`common/lidar_buffer_size`, patch
`patches/fastlio_lidar_buffer_cap.patch`): **live 3**, **bag 0 = off**;
override with `LIDAR_BUFFER_SIZE`. A full list drops the *oldest* scan and logs
it. Measured on the Jetson Nano with a 967 s bag: queue 3 + no cap left the map
293 s behind; queue 3 + buffer 3 kept lag ≤ 0.4 s, used 434 MB instead of
1,013 MB, and mapped the whole bag with 72 % of the scans. Details in
`report_nano.md`.

### 9.3 TOP view point size

TOP uses an `OrthographicCamera`, and three.js r128 applies `sizeAttenuation`
only for perspective cameras. With the world-size material (`0.075 m`, `0.11 m`)
TOP therefore rendered `gl_PointSize = 0.075` *pixels*, clamped to the 1-pixel
minimum, which made the same cloud look far sparser than in FREE view. TOP now
uses a fixed unattenuated **2 px** size for both the live cloud and the global
map; every perspective view keeps its original world-size, attenuated points.

---

## 10. Tests, benchmarks and DSM evaluation

```bash
# DSM pipeline, exporter voxel index, evaluation metrics (Python 3)
python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm tests.test_status_lag -v
python3 -m py_compile webapp/*.py tools/eval_dsm.py
node --check webapp/static/js/app.js && node --check webapp/static/js/dem_view.js

# pose-graph back end (optional, Python 2)
python2 tests/test_loop_closure.py -v

# converter byte-equality and priority (Python 2 + ROS, workspace sourced)
source /opt/ros/melodic/setup.bash
source ~/pdal_dem/fastlio_ws/devel/setup.bash
python2 tests/test_converter.py -v
python2 -m py_compile slam_ws/src/lidar_slam_bridge/scripts/*.py
bash -n scripts/*.sh
```

Benchmarks:

```bash
python2 tools/bench_converter.py                    # reference vs fast serializer
python3 tools/bench_voxel.py --existing 2000000 --impl previous
python3 tools/bench_voxel.py --existing 2000000 --impl current
```

DSM evaluation on a saved map (see `tools/eval_dsm.py --help`):

```bash
# 1. save a map + trajectory from a finished replay (while it is still running)
curl -o map.pcd http://127.0.0.1:5000/api/map/export.pcd
curl -o traj.csv http://127.0.0.1:5000/api/map/export.trajectory

# 2. corrected configuration (defaults: min-cell-hits 1, no jump gate)
python3 tools/eval_dsm.py map.pcd --trajectory traj.csv \
        --label corrected --out dsm_eval

# 3. previous configuration of the same map, for comparison
python3 tools/eval_dsm.py map.pcd --trajectory traj.csv --legacy \
        --min-cell-hits 2 --max-jump 3.0 --label previous --out dsm_eval
```

Note `--trajectory` also accepts a FAST-LIO2 `Log/mat_pre.txt`
(`--trajectory-format matpre`). The default fitted ground plane is the one for
`recording_204159`; override with `--plane-normal` / `--plane-point`.

What the primary numbers mean:

| Metric | Definition | Pass |
| --- | --- | --- |
| `plane.below_1m_pct` | valid cells more than 1 m **below** the fitted ground plane | < 0.5 % |
| `trajectory.ground_like_p90` | P90 of the signed offset from the **estimated ground level**, over ground-like cells | ≤ 0.3 m |
| `trajectory.ground_like_abs_p90` | P90 of \|offset\|, same cells | ≤ 0.3 m |
| `cells_beyond_corridor_bound` | published cells farther than `corridor_radius + corridor_cell·√2` from the path | must be 0 |
| `ghost_cells_far` | same count using `--ghost-distance` (default `auto` = that bound) | 0 |

The ground level is estimated from the data, not hardcoded: the peak of the
near-path |DSM − trajectory| histogram inside a plausible sensor-height window
(0.2–3.0 m). A cell counts as **ground-like** when it is within
`--ground-band` (default 0.5 m) of that level; canopy (> 2 m above the path),
low vegetation/walls above the band and ghost surfaces below it are reported
separately (`canopy_cells`, `above_band_cells`, `below_ground_cells`).

`ghost_cells_far` defaulting to the corridor bound matters: scoring an exact
30 m distance against a cell-granular 30 m corridor labelled 1,413 real
surface cells (all at 30.0–36.9 m) as ghosts on `recording_204159`. Pass
`--ghost-distance 30` to reproduce that number; `--ground-band`,
`--ground-height` and `--ghost-distance` are the knobs.

---

## 11. Troubleshooting

### 11.1 The map looks like a spinning tornado

A "tornado" is an accumulation-frame problem, not a FAST-LIO2 registration
failure. The live scan stays centred and correct while the **global map** and
trajectory wind around, because every new scan is being placed with a slowly
rotating/drifting pose.

Confirmed causes, in order of likelihood:

1. **Wrong SLAM backend.** Running `./scripts/start_all.sh --bag <bag>` without
   `SLAM_BACKEND=fastlio2` starts the bundled ICP odometry (`builtin`). It has
   no IMU/gravity constraint and no loop closure, so over a multi-minute walk
   its yaw drifts continuously and the accumulated map spirals. Use
   `SLAM_BACKEND=fastlio2`.
2. **Looping a stateful SLAM backend.** `BAG_LOOP=--loop` replays the same bag;
   header stamps jump backwards and a tightly IMU-coupled backend integrates a
   negative dt, producing an upward corkscrew. Never loop with FAST-LIO2 alive;
   run `NO_SLAM=1` to loop, or restart `laserMapping` per pass.
3. **Two publishers of the same topics.** A second `rosbag play`, a leftover
   `laserMapping`/`slam_web_bridge`, or a driver plus a bag both feeding
   `/livox/lidar` interleave two different timelines. Check and kill them (see
   the diagnostic block below) before starting.
4. **RViz fixed frame set to `body`/`livox_frame`.** `/cloud_registered`,
   `/Odometry` and `/path` are in **`camera_init`** (TF: `camera_init` →
   `body`). Viewing them with the fixed frame set to the sensor frame makes the
   whole world rotate around the sensor. Set RViz *Fixed Frame* to
   `camera_init`.

Diagnostics (each command's expected output shown). Source ROS in every
terminal first:

```bash
source /opt/ros/melodic/setup.bash
```

```bash
# only these three nodes should exist for the FAST-LIO2 stack
rosnode list
#   /laserMapping  /livox_pc2_to_custom  /slam_web_bridge

# exactly one publisher per topic
rostopic info /livox/lidar
rostopic info /Odometry
#   "Publishers:" must list ONE node (the driver/rosbag, laserMapping)

# nothing left over from earlier runs
pgrep -af "rosbag play|laserMapping|ros_play|slam_web_bridge"
#   empty, or only the nodes of the run you just started

# the pose must return near the start, not drift or climb
rostopic echo -n 1 /Odometry/pose/pose/position
```

`BAG_LOOP` is honoured only when set explicitly; `play_bag.sh` prints
`playing once` when it is not, so read its first three lines.

#### Canonical single command (correct backend)

```bash
cd /home/rajesh/rviz_web_app
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag /path/to/session.bag
# or a recorded session folder
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --file ~/sensor_recording/2026-12-08/recording_204159
```

Open `http://127.0.0.1:5000`, and set RViz *Fixed Frame* to **`camera_init`**
if you also view the topics there. Everything stops automatically when the bag
ends.

#### Reproducing the `builtin` tornado (A/B, five terminals)

This is the controlled way to see the failure; it is deliberately **not** the
default. Terminal order matters.

```bash
# 1) master
roscore

# 2) dashboard
./scripts/start_web.sh

# 3) live cloud bridge
./scripts/start_bridge.sh

# 4) WRONG backend on purpose (bundled ICP odometry, no IMU/gravity)
SLAM_BACKEND=builtin ./scripts/start_slam.sh

# 5) replay (once; never add BAG_LOOP here)
./scripts/play_bag.sh /path/to/session.bag
```

While it runs, in a sixth terminal:

```bash
source /opt/ros/melodic/setup.bash
# z of the registered world pose: it climbs/rotates over a multi-minute walk
watch -n 5 'rostopic echo -n 1 /Odometry/pose/pose/position'
# global map point count keeps growing in the drifting frame
rostopic hz /cloud_registered
```

In RViz add `/cloud_registered` and `/path`, set *Fixed Frame* to
**`camera_init`** (not `body`, not `livox_frame`). The tornado is the global map
and trajectory winding while the live, single scan looks correct.

Then stop it and restart with the correct backend:

```bash
# stop the replay first, then the SLAM half
pkill -INT -f 'rosbag [p]lay'
rosnode kill /laserMapping /livox_pc2_to_custom /slam_web_bridge /lidar_web_bridge 2>/dev/null
# if a roslaunch parent is still alive
pkill -INT -f 'roslaunch lidar_slam_[b]ridge'
pkill -INT -f 'roslaunch lidar_web_[b]ridge'
# dashboard, if you started it separately
pkill -INT -f 'webapp/app[.]py'
# and roscore when you are done
pkill -INT -f '[r]oscore'
```

Then run the canonical command above. If you only want to loop a bag, do it
**without** SLAM (`NO_SLAM=1`) or the next pass starts from a stale estimator
state.

### 11.2 The SLAM backend is offline

`SLAM_BACKEND` unset means `builtin`; `fastlio2` needs a built workspace
(`scripts/fastlio2_ws.sh` searches `FASTLIO_WS`, `LIVOX_WS`, `slam_ws`,
`~/mx_ws`, `~/ws_livox`, then any workspace with
`devel/lib/fast_lio/fastlio_mapping`). If the binary is missing,
`start_slam.sh` prints every path it checked and exits 2; `start_all.sh` then
reports that SLAM exited during startup.

### 11.3 Live mode shows no frames

`scripts/start_live.sh` configures the NIC (`nmcli device set <iface> managed
no`, `ip addr replace 10.77.77.5/24`), pings the sensor, runs the SDK discovery
broadcast self-test and waits for one real message. Check its output; restore
normal wired management with
`sudo nmcli device set enp0s31f6 managed yes`. Only one client may talk to the
sensor — close Livox Viewer and any second driver.

### 11.4 Python 3 packages break ROS

If `roscore`/`rosbag` die with a `SyntaxError` from `rospkg`/`yaml`, a Python 3
`PYTHONPATH` is active. All scripts call `ros_py2_sanitize`
(`scripts/ros_py2_env.sh`) first; if you run `rosrun`/`roslaunch` by hand,
source it yourself.

### 11.5 DSM stays empty or `has_grid: false`

The DSM needs the trajectory first (the corridor filter) and the map stream
second. On a fresh start give it a few seconds; `/api/status` reports
`dem.status`, `batches`, `dsm_cells` and `error`. `geotiff_error` reports a
failed GeoTIFF write instead of failing silently.

---

## 12. Known limitations

* No loop closure by default. FAST-LIO2 is odometry; `LOOP_CLOSURE=1` adds a
  pose-graph back end, but a correction rebuilds the map and resets the DSM.
* The DSM is a surface model: roofs and tree crowns are kept, ground under
  canopy is not modelled. Absolute accuracy is unverified (no survey/GNSS).
* The exporter's voxel capacity is finite (default 4,000,000); on very long
  recordings the map stops growing (with a warning) unless `max_voxels` is
  raised.
* `baseline`/`builtin` backend drifts; it exists as a zero-build fallback.
* The dashboard has no authentication. Bind it to loopback
  (`LIDAR_WEB_HOST=127.0.0.1`) or use a trusted network only.
* The DSM tab renders at display refresh rate while it is the active tab (the
  surface itself is only rebuilt for dirty 32×32 blocks). That is browser CPU,
  not server CPU, and it does not poll.
* `ghost_cells_far` is a distance-to-path count: it says nothing about whether
  a cell is geometrically correct, only that it is where the sensor could see
  it. Use `plane.below_1m_pct` and `ground_like_p90` for surface quality.
* Absolute DSM accuracy remains unverified (no survey/GNSS reference).

---

## 13. GPS / GNSS — satellites, signal strength and SBAS

Notes from the 2026-12-16 u-blox 7 check. Full measurements, raw output and the
complete investigation are in **`sbas.md`**. This section is the "what do I
type" version.

**Receiver in use:** `1546:01a7` u-blox 7 on `/dev/ttyACM0`
(SW `1.00 (59842)`, HW `00070000`, PROTVER `14.00`, capabilities
`GPS;SBAS;GLO;QZSS`). Ask any u-blox who it is with:

```bash
gpsctl -i -t /dev/ttyACM0
```

### 13.1 Start gpsd correctly first

gpsd only takes a port from a udev hotplug event. If gpsd was restarted while
the receiver was already plugged in, it comes up with **no device** and every
client sees an empty satellite list:

```bash
sudo gpsdctl add /dev/ttyACM0            # attach the existing port now
gpspipe -w | grep -m1 '"class":"DEVICE"' # must list /dev/ttyACM0
```

Make it survive restarts (recommended):

```bash
sudo sed -i 's|^DEVICES=""|DEVICES="/dev/ttyACM0"|' /etc/default/gpsd
sudo systemctl restart gpsd
```

### 13.2 Satellites, signal strength, SBAS — one command

```bash
python3 tools/sbas_status.py            # ~4 s, no root needed
python3 tools/sbas_status.py --seconds 15
```

It reads gpsd's JSON (`SKY`, `TPV`) and the NMEA stream, and prints:

| Printed | Meaning |
| --- | --- |
| `satellites: N in view, M used` | total tracked vs. actually in the solution |
| `snr` column | **C/N0 in dB-Hz** (the NMEA `GSV` SNR field) — signal strength |
| `used` column | yes/no — contributing to the fix |
| `SBAS: <operator>` | PRN decoded to operator + satellite + orbital slot |
| `GGA fix quality` | `1` autonomous, **`2` SBAS/DGPS corrections applied**, `4`/`5` RTK |

Stock alternatives, if you prefer no script:

```bash
gpsmon                                   # TUI; SKY pane has el/az/SS/Used
cgps -s                                  # same data, curses
gpspipe -w | grep '"class":"SKY"' | tail -1
```

Raw NMEA straight from the receiver (root or `dialout`; stop gpsd first):

```bash
sudo systemctl stop gpsd.socket gpsd
sudo cat /dev/ttyACM0 | grep -E 'GSV|GGA' | head
sudo systemctl start gpsd
```

```text
$GPGSV,3,3,10,30,66,001,40,42,19,099,40*74
                      ^PRN ^el ^az ^snr   <- PRN 42 = SBAS PRN 129 (NMEA adds 87)
```

### 13.3 Which SBAS is that? (PRN → operator)

SBAS satellites live in the PRN range 120–158, so any PRN above 32 in the
satellite list is an augmentation satellite:

| PRN | System | Satellite / slot |
| --- | --- | --- |
| **127 / 128 / 132** | **GAGAN (India)** | GSAT-8 55 °E, GSAT-10 83 °E, GSAT-15 93.5 °E |
| 129 / 137 / 139 | MSAS (Japan) | QZS-6 90.5 °E, QZS-3 127 °E, QZS-7 175 °W |
| 131 / 133 / 135 / 138 | WAAS (USA) | 117 °W, 129 °W, 125 °W, 107.3 °W |
| 120 / 121 / 123 / 126 / 136 | EGNOS (Europe) | 5 °W … 64 °E |
| 122 / 124 | SPAN (AU/NZ) | 143.5 °E, 178 °E |
| 130 | BDSBAS (China) | 140 °E |
| 134 | KASS (Korea) | 91.5 °E |

The **authoritative** system identifier is the `sys` byte of `UBX-NAV-SBAS`
(`0`=WAAS, `1`=EGNOS, `2`=MSAS, `16`=GPS). `ubxtool` does **not** exist on
Ubuntu 18.04 (gpsd 3.17), so use u-center, or the raw UBX poll in `sbas.md` §9.
For a Japanese GAGAN-less fix such as the one measured here, `sys` reads `2`.

### 13.4 Why does it lock MSAS (PRN 129) and not GAGAN?

This receiver was tracking SBAS PRN 129 at 19 ° el / 099 ° az / 40 dB-Hz with
`GGA` quality `1`, i.e. **tracking but not applying corrections**. GAGAN's own
PRNs were never seen. Reasons, most likely first:

1. **GAGAN is not on u-blox 7's validated list.** The u-blox 7 datasheet lists
   *WAAS, EGNOS, MSAS* only; the protocol spec calls GAGAN *"in test mode …
   being tested and planned"*. The engine can decode it, but nothing promises it.
2. **Test-mode (MT 0) messages.** GAGAN has historically been flagged as a test
   signal. u-blox discards SBAS satellites that broadcast MT 0 unless
   **`CFG-SBAS` "use test mode" is enabled** — the single most common reason
   older u-blox 6/7 units "never see GAGAN".
3. **Only three SBAS channels + default PRN mask.** The engine latched onto the
   first usable SBAS it found and never scanned 127/128/132. The PRN mask has to
   be set explicitly.
4. **It is not a visibility problem.** From Hyderabad the GAGAN GEOs sit 60–70 °
   above the horizon; the satellite it did track is only 19 ° up.
5. A tracked GEO whose correction service area is Japan cannot legally be used
   over India, so even a "locked" PRN 129 would be ignored for the fix.

Force GAGAN with the mask and test-mode flag set:

```bash
sudo systemctl stop gpsd.socket gpsd
# u-center: View -> Configuration view -> SBAS
#   [x] Enable SBAS   [x] Use test mode
#   [x] Apply SBAS corrections   [x] Use SBAS integrity
#   PRN mask: 127, 128, 132     (clear the others)   -> Send
sudo systemctl start gpsd && sudo gpsdctl add /dev/ttyACM0
python3 tools/sbas_status.py            # expect PRN 127/128/132 and quality 2
```

Without u-center (root, gpsd stopped) — read the current config, edit the mask,
write it back:

```bash
sudo python3 - <<'EOF'
import serial, time
def frame(c, m, p=b""):
    b = bytes([c, m]) + len(p).to_bytes(2, "little") + p
    a = k = 0
    for x in b:
        a = (a + x) & 0xFF; k = (k + a) & 0xFF
    return b"\xb5\x62" + b + bytes([a, k])
s = serial.Serial("/dev/ttyACM0", 57600, timeout=2)
s.write(frame(0x06, 0x32)); time.sleep(1)          # poll CFG-SBAS
cur = s.read(64)
print("current:", cur.hex())                        # mode/usage/maxSBAS/scanmode1/2
# enable + test mode, corrections + integrity, mask = GAGAN 127/128/132
mask1 = (1 << (127 - 120)) | (1 << (128 - 120)) | (1 << (132 - 120))
payload = bytes([0x03, 0x07, 0x00]) + mask1.to_bytes(4, "little") + b"\x00\x00\x00\x00"
s.write(frame(0x06, 0x32, payload)); time.sleep(1)  # write CFG-SBAS
s.write(frame(0x06, 0x32)); time.sleep(1)
print("now    :", s.read(64).hex())
EOF
```

Then let it run **≥ 10 minutes** with a clear sky view: a full SBAS correction
set takes that long to download, and `GGA` quality only flips to `2` once it is
in use.

### 13.5 Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| `no SKY report from gpsd yet` | gpsd has no device attached | `sudo gpsdctl add /dev/ttyACM0` (§13.1) |
| `?DEVICES;` → `"devices":[]` | same — gpsd started after the port existed | same, or replug the receiver |
| Satellite table but **no** `GGA fix quality` line | module left in UBX/binary mode | `sudo systemctl stop gpsd.socket gpsd; sudo gpsctl -f -n /dev/ttyACM0; sudo systemctl start gpsd` |
| SBAS PRN present, quality stays `1` | wrong-region GEO, `usage` not set, or correction set still downloading | §13.4, then wait ≥ 10 min outdoors |
| gpsd answers `?VERSION;` but nothing else | daemon wedged on a dead fd (happens if the receiver re-enumerates) | `sudo systemctl restart gpsd` |

### 13.6 What SBAS can and cannot do here

* SBAS buys roughly **1–2 m** (u-blox 7 datasheet: 2.5 m autonomous → 2.0 m
  SBAS). It is a small free bonus, not a georeferencing solution.
* **This receiver cannot do RTK or PPK**: u-blox 7 has no raw carrier-phase
  output (`UBX-RXM-RAWX`) and no RTK engine. cm-level absolute accuracy for the
  DSM needs a different receiver (u-blox M8P / F9P + base station or NTRIP/PPK).
* Nothing in the pipeline has to change: `recording_scripts/record_sensors.sh`
  records the raw NMEA stream, so a corrected fix simply arrives with `GGA`
  quality `2` and slightly better numbers.
* Absolute DSM accuracy in §12 stays **unverified** either way — SBAS is not a
  survey reference.
