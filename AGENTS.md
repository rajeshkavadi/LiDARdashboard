# Project context — LiDAR web dashboard (Livox Mid-360)

Snapshot of the work done on this repo so far. Written 2026-11-18.

> **CURRENT IMPLEMENTATION — 2026-12-10 (read this first; it supersedes any
> older section below that still mentions PDAL, SMRF, DTM or ground
> classification).**
>
> **The laptop is the reference implementation.** `~/pdal_dem/fastlio_ws`
> (x86-64, FAST-LIO2 Release, `livox_ros_driver`) is what all 2026-12-09/10
> numbers were produced with; `scripts/fastlio2_ws.sh` also accepts `<repo>/slam_ws`,
> `~/mx_ws` and `~/ws_livox`. The Nano (`~/mx_ws`, `livox_ros_driver2`,
> `OPENBLAS_CORETYPE=ARMV8`, venv `~/venvs/mx`) is **not** validated against
> these results — do not carry laptop performance claims over to it.
>
> **Runtime defaults, do not change without a measurement:**
> `DSM_RESOLUTION=0.5`, `DSM_FLUSH_S=2`, `DSM_CORRIDOR_M=30`,
> `--batch-points 20000`, NumPy-only accumulation, loop closure **off**.
>
> **Acceptance for the DSM** (`tools/eval_dsm.py`): plane violation
> `below_1m_pct` (< 0.5 %), `trajectory.ground_like_p90` / `ground_like_abs_p90`
> (<= 0.3 m), and `cells_beyond_corridor_bound` == 0. `ghost_cells_far`
> defaults to the corridor's real admission bound
> (`radius + cell*sqrt(2)` = 37.07 m), **not** 30 m: the corridor keeps whole
> 5 m cells, so an exact 30 m count labelled 1,413 real surface cells
> (30.0-36.9 m) as ghosts. `--ghost-distance 30` reproduces the old number.
>
> **Backend serving cost is measured, and was fixed on 2026-12-10:**
> Flask used 101 % of one core with a browser attached (busy-wait in
> `FrameHub.wait_for_frame`) and 8.9 % with only a 1 Hz `/api/status` poll
> (two `/proc` scans per request). Both are fixed — 7.2 % and 4.7 %
> respectively. Keep WebSocket loops condition-waiting, keep `/api/status`
> O(1), and keep the event logs bounded (`deque(maxlen=...)`).
>
> * The surface product is a **DSM only**. `webapp/dem_service.py` uses NumPy
>   only: trajectory corridor → 0.3 m voxel neighbourhood noise filter → 3rd
>   highest z per 0.5 m cell per batch → **rolling median of the last three
>   independent observations**, published after the **first** batch
>   (`--min-cell-hits 1`). There is **no** PDAL, SMRF, `GroundClassifier`,
>   halo, `pdal_failures` gate or `ground_points.pcd`. Do not reintroduce them.
> * `--max-jump` is **0 (off)** by default. A surface may rise without limit
>   (wall → roofline); if set, it only rejects implausible *downward* steps.
>   `--pit-depth`/`--spike-height` are supplementary diagnostics, not
>   acceptance metrics — use `tools/eval_dsm.py` (ground-plane violation,
>   trajectory height, ghost field) for acceptance.
> * The exporter stores each 20 m tile as a **sorted int64 array** of packed
>   voxel keys (`slam_voxel.VoxelIndex`, `searchsorted` + `np.insert`), not a
>   Python set. Capacity `~max_voxels` defaults to **4,000,000** (~32 MB); on
>   reaching it the node logs a warning once and stops adding voxels (bounded,
>   never silent).
> * `livox_pc2_to_custom.py` publishes **pre-serialized** CustomMsg bytes via
>   `rospy.AnyMsg` (19 bytes/point, numpy), validated byte-for-byte against the
>   generated genpy serializer (`tests/test_converter.py`). It falls back to
>   the per-point path if the imported message layout is not the known one.
>   Advertised type/md5 stay `livox_ros_driver/CustomMsg`; `xfer_format=0` is
>   unchanged.
> * FAST-LIO2's Release build fix is tracked as
>   `patches/fast_lio_release.patch` (upstream `7cc4175`), because
>   `slam_ws/src/FAST_LIO` is not a submodule of this repo.
> * Canonical run: `SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag <bag>`
>   (or `--file <session-folder>`, or `sudo ./scripts/start_all.sh --live`).
>   Without `SLAM_BACKEND=fastlio2` the drifting `builtin` ICP backend runs,
>   which is the documented cause of a "tornado" map (README §11.1).
> * Frames: `/cloud_registered`, `/Odometry`, `/path` are in **`camera_init`**
>   (TF `camera_init` → `body`). RViz *Fixed Frame* must be `camera_init`.
> * Tests: `python3 -m unittest tests.test_dsm tests.test_slam_voxel
>   tests.test_eval_dsm -v`, `python2 tests/test_converter.py -v` (ROS +
>   workspace sourced), `python2 tests/test_loop_closure.py -v`.
> * GeoTIFF: `tifffile==2020.9.3` (pinned in `requirements.txt`; last version
>   that supports Python 3.6). Export failures are logged and exposed as
>   `dem.geotiff_error` in `/api/status`, never swallowed.
> * Bytecode is untracked (`*.pyc` removed from the index; `vendor/py2/**` is
>   exempt so the vendored scipy wheel stays intact).

## What this project is

A **read-only** web dashboard for a Livox Mid-360 LiDAR:

- **RViz** stays the ground-truth viewer and is left untouched.
- A **ROS Python 2 bridge** (`ros_pkg/lidar_web_bridge/scripts/ros_bridge.py`)
  subscribes to `/livox/lidar` (`sensor_msgs/PointCloud2`) and streams binary
  frames over TCP to the Flask backend.
- **Flask** backend (`webapp/app.py`) relays those frames over a **binary
  WebSocket** to the browser and serves the UI.
- **Three.js** front end (`webapp/static/js/viewer.js`, `app.js`) renders the
  cloud with three fixed camera views and a free orbit view.
- Optional Cloudflare Tunnel proxies **only the web app**.
- Explicit non-goals: object detection / ML, modifying RViz, text/JSON point
  transport (binary only).

Project root: `/home/rajesh/rviz_web_app` (not a git repo).

## How to run everything

Four terminals:

1. `roscore`
2. `./scripts/start_web.sh` — Flask on `http://127.0.0.1:5000`
3. `./scripts/start_bridge.sh` — ROS bridge, TCP ingest on `127.0.0.1:8765`
4. `./scripts/play_bag.sh` — plays `20261030_221123_mid360s.bag` on loop

Then open `http://127.0.0.1:5000` and hard-refresh (**Ctrl+Shift+R**) after
front-end edits. Full details (including tunnel setup and tests) are in
`README.md` §5.0 and §7.

## Files that matter

| File | Role |
| --- | --- |
| `webapp/static/js/viewer.js` | All rendering: cameras, views, point buffers, colour modes, range rings, wheel zoom. |
| `webapp/static/js/app.js` | UI state, view buttons, legend, WebGL fallback, HUD stats, WebSocket handling. |
| `webapp/templates/index.html` | View buttons (FRONT/BACK/LEFT/RIGHT/TOP/FREE VIEW), colour select, max-points select, `legend-title`. |
| `webapp/static/css/style.css` | Layout; `.view-buttons { flex-wrap: wrap }` so six buttons fit. |
| `ros_pkg/lidar_web_bridge/scripts/ros_bridge.py` | Extracts `x, y, z, intensity`; clips intensity to 0–255; optional `~point_stride` / `~max_points`. |
| `README.md` | Full documentation: quick start, architecture, protocol, views, colour semantics, zoom, tests. |

## Features implemented in this session

### TOP view (overhead map)

- Orthographic camera looking straight down (−Z); **+X up the screen, +Y to the
  left**.
- Concentric **distance rings every 5 m** (5 … 40 m) drawn as `THREE.Line`
  loops at z = 0, with canvas-sprite labels at 45° between the axes.
- Rings and labels are visible **only in TOP**.
- `TOP_HALF = 6` (ortho half-height in metres): the **default framing fits the
  5 m ring**, per request. Wider rings are off-screen until the user zooms out.
- `grid` is a 120 × 60 `GridHelper` (2 m cells), rotated into the XY plane.

### Distance colour mode

- Added "Distance" beside Height and Intensity.
- Value = true 3-D range `√(x² + y² + z²)`.
- Scaled to a **smoothed 99th-percentile range** computed from a 1 m histogram,
  so a handful of stray long returns cannot flatten the ramp.
- Legend switches to `DISTANCE`, 0 m → current max range (~40 m typical).
- Height mode: `z` relative to sensor, adaptive min/max smoothed at 0.12.
- Intensity mode: `intensity / 255`, no legend (raw value).

### Wheel zoom in fixed views

- Wheel listener on the canvas. **FREE VIEW is untouched** (OrbitControls dolly).
- **FRONT / BACK / LEFT / RIGHT**: zoom by narrowing the perspective FOV.
  `BASE_FOV = 72`; camera stays exactly at the LiDAR origin.
- **TOP**: scales `topCamera.zoom`.
- `ZOOM_MIN = 0.15` → TOP half-height 40 m, enough to frame the entire ring set.
- `ZOOM_MAX = 8` → TOP half-height 0.75 m.
- Every `setView()` resets zoom to 1, so switching views returns to the default
  framing.
- Ring labels are rescaled as `1.7 / zoom` by `0.85 / zoom` so they keep a
  **constant on-screen size** at all zoom levels.
- View subtitles end with "· scroll to zoom" for all five fixed views.

## Colour / data semantics (answers given to the user)

- **Intensity is not computed by this app.** The Livox driver publishes a
  per-point `intensity` (reflectivity code, ~0–255). The bridge clips it with
  `np.clip(intensity, 0, 255)` and the viewer colours `intensity / 255`.
  It is raw echo strength, not calibrated surface reflectance — it falls off
  with range and grazing incidence, so it is not a material constant.
- **Max points** (50k / 120k / 250k / Unlimited) is a **browser-side per-frame
  cap** (`viewer.setMaxPoints`). Larger frames are decimated by stride before
  the GPU buffers are filled; HUD "pts" shows the rendered count. The test bag
  yields ~20k points/frame, below every option, so changing it makes no visible
  difference. It matters only for denser clouds (multiple sensors, higher
  rates, Unlimited recordings).

## Verification performed

- `node --check` on both JS files after every edit.
- Live end-to-end test with the bag replaying in headless Firefox on CDP 9234:
  - TOP wheel: `topCamera.zoom` 1 → 1.54 after two notches; clamps at 0.4 (now
    0.15) and 8; resets to exactly 1 on view switch.
  - FRONT wheel: FOV 72° → 60.7° after one notch, camera still at origin.
  - Default TOP screenshot: 5 m ring fills the frame, ~20k points, ~16 FPS.
  - After zooming fully out: all rings 5–40 m visible and labelled, ~7–8 FPS.
  - Rings stay circular at every zoom; labels readable and constant-sized.
- No console errors; ~19.9k–20.3k points per frame.

## Testing gotchas (reusable knowledge)

- Firefox here is a **snap** with a polluted environment. Clean launch:
  ```bash
  mkdir -p /home/rajesh/rviz_web_app/fftest_profile
  env -u LIBGL_DRIVERS_PATH -u LD_LIBRARY_PATH -u LIBVA_DRIVERS_PATH \
      -u __EGL_VENDOR_LIBRARY_DIRS MOZ_HEADLESS=1 \
      firefox -headless -no-remote \
      -profile /home/rajesh/rviz_web_app/fftest_profile \
      --remote-debugging-port 9234 http://127.0.0.1:5000
  ```
  (Snap Firefox cannot create profiles under `/tmp` or hidden directories.)
- Use the Python `websocket-client` helper against `http://127.0.0.1:9234/json`,
  with `suppress_origin=True`, and enable `Runtime` + `Page`.
- **`Input.dispatchMouseEvent` with `mouseWheel` does not reach the page** in
  this Firefox CDP build. Dispatch a DOM event instead:
  ```js
  document.getElementById('cloud-canvas').dispatchEvent(
    new WheelEvent('wheel', {deltaY: -120, deltaMode: 0, bubbles: true, cancelable: true}));
  ```
- The viewer instance is module-local (`var viewer`), so it cannot be read from
  the console. To inspect camera state, monkey-patch `THREE` prototypes at
  runtime, e.g. record `this.zoom` inside
  `THREE.OrthographicCamera.prototype.updateProjectionMatrix`, or `this.fov`
  inside the `PerspectiveCamera` equivalent.
- The page must be reloaded with `Page.reload {ignoreCache: true}` after JS
  edits; otherwise the old script stays cached in the running tab.
- Click the **VIEW** tab before clicking a `[data-view=...]` button, and allow
  time for boot.
- Backgrounding with `(cmd &)` inside a SYNC call gets killed by tool cleanup;
  use `process_type: BACKGROUND`.
- When stopping test processes, avoid `pkill -f` patterns that also match the
  shell running the command (the shell's own command line contains the
  pattern). Use PID files / `ss -tlnp` PIDs, or bracket tricks such as
  `rosbag [p]lay`.
- Screenshots: `/tmp/top5_default.png` (5 m framing), `/tmp/top5_zoomout.png`
  (full ring set), `/tmp/d_top_zoom2.png` (zoomed with constant-size labels).

## Current state

- All requested features are implemented and verified; test services have been
  stopped and the Firefox test profile removed.
- `README.md` documents the TOP default framing (5 m), the 0.15×–8× zoom range,
  colour-mode semantics, and the max-points control.
- This file is a working-context snapshot, not user-facing documentation.

## Possible next steps (not done)

- Persist zoom level per view instead of resetting on every switch.
- On-screen +/− zoom buttons and double-click-to-reset.
- Drag-to-pan in TOP when zoomed in.
- Show pre-decimation frame size next to the rendered point count in the HUD.

---

# 2026-11-23 — SLAM backend, global map, trajectory, incremental DEM

## Why this change

The previous attempt "hung": the documented bag and the bridge's default topic
did not exist in this checkout, so no frames ever reached the dashboard, and
DEM patches were rejected with HTTP 400. Also, the old pipeline assumed a
pre-built FAST-LIO2, which is a long network build that does not exist on a
fresh Ubuntu 18.04 machine. Goal: stop depending on FAST-LIO2 specifically,
make SLAM pluggable, and make the whole thing start with one command.

Root causes found and fixed:

1. `scripts/play_bag.sh` defaulted to `20261030_221123_mid360s.bag` (absent).
   It now auto-finds a `.bag` in the repo root.
2. `ros_bridge.py`/`slam_web_bridge.py` defaulted to topics that this bag does
   not publish (`/livox/lidar` vs the real `/mid360/livox/lidar`). Both now
   auto-detect, and a missing topic exits with a clear error instead of
   silently showing a frozen dashboard.
3. No DEM process existed at all. `webapp/dem_service.py` is new.
4. Every DEM PATCH failed with 400 because a lost FULL grid left `dem_hub`
   without a grid. The patch endpoint now answers 409 (`need_full`) so the
   service resends a FULL grid; `/internal/map/stream` is the new loopback feed.
5. A restarted SLAM exporter could never append trajectory/tiles again
   (index mismatch against stale backend state). A new exporter session now
   resets the map (and the DEM) on both sides, and the exporter replays its
   voxel map. The first pose also seeds the trajectory (it previously returned
   early, so the path stayed empty forever).

## Architecture

- `slam_ws/src/lidar_slam_bridge/scripts/slam_core.py` — portable ICP odometry
  core (numpy/scipy only): voxel downsample, Umeyama best-fit, local voxel map,
  deskew from per-point timestamps + IMU gyro.
- `.../lidar_odometry.py` — Python 2 rospy node. Auto-detects LiDAR/IMU topics,
  publishes `/Odometry`, `/cloud_registered`, `/path`, optional TF.
- `.../slam_web_bridge.py` — backend-agnostic exporter (auto-detects odometry
  and registered-cloud topics, reports its `backend` label in the handshake).
- `webapp/dem_service.py` — new Python 3 worker: tile batches → PDAL SMRF →
  per-cell minimum → LVD1 FULL/PATCH, exports GeoTIFF/PCD/JSON.
- `webapp/app.py` — `/internal/map/stream` (loopback LVM1 byte stream), 409 on
  PATCH without a grid, map reset on new SLAM session.
- `webapp/protocol.py` — `MapStreamDecoder` for incremental stream framing.
- `webapp/map_ingest.py` — reset-on-hello session semantics.

## Commands

```bash
./scripts/start_all.sh              # backend+tunnel+bridge+SLAM+DEM
./scripts/start_all.sh --bag        # plus bag replay
SLAM_BACKEND=external SLAM_NAME=fast-lio2 ./scripts/start_slam.sh
./scripts/start_dem.sh --resolution 0.5
./scripts/play_bag.sh               # auto-finds the bag
```

## Tests actually run (2026-11-23)

- `tools/odometry_eval.py` on `OutdoorRoad_cut1.bag`: 453 frames, 41.7 fps
  offline, 0 rejected, path 49.9 m, net displacement 28.2 m.
- Repeatability: same scan 30× → 1.3 mm drift.
- Live: roscore + `rosbag play --loop` + `lidar_odometry.py` + exporter +
  Flask. `/Odometry` at 10.07 Hz, live WS 10 fps / 20,064 points from
  `/mid360/livox/lidar` (auto-detected).
- Map: 800k+ voxel points, 160+ tiles, 400+ trajectory points after ~60 s.
- DEM: `has_grid: true`, grid ~170×170 @0.5 m, 122k ground points, elevation
  span −6.03…1.63 m, `error: null`; `current.tif` is a valid little-endian
  GeoTIFF (205 KB), `ground_points.pcd` 2.5 MB, `dem_meta.json` written.
- Ground classification sanity check on synthetic data: PDAL kept 85% of the
  true ground surface and 0% of the +1.5–3 m layer; numpy fallback kept the
  ground layer only.
- `py_compile` on all Python 2 nodes (win) and Python 3 web modules; `bash -n`
  on all scripts.

## Bugs fixed during verification

- `_match_ground` searched a key set that contained the query points, so every
  point was "ground" (max elevation 54 m). Now only ground keys are searched.
- numpy 1.13 `savetxt` refuses a float format when given an open file object →
  binary PLY for PDAL input, temp-file spill for the ASCII PCD.
- `grid.update()` returned a 2-tuple when the grid grew, crashing the DEM status loop.
- `pkill -f dem_service.py` killed the shell that was starting it (same command
  line); use PIDs.

## Limitations / pending

- Bundled odometry has no loop closure → drift on long loops. FAST-LIO2 is the
  recommended production backend and remains drop-in (`SLAM_BACKEND=external`).
- `/gnss_pose` in this bag is static (~1e-7 m per message), so trajectory
  accuracy is NOT validated against ground truth.
- SMRF runs per 20 m tile with a 3×3 halo: tile seams may differ on steep
  terrain. A global re-classification pass is not implemented.
- GeoTIFF is rewritten in full every `--export-interval` (20 s); fine for the
  45 s bag, slow for very large maps.
- The map/DEM state is in memory only; exports are the only persistence.
- Cloudflare Quick Tunnel URL was not exercised in this environment
  (`cloudflared` is not installed); the tunnel code paths are unchanged.

## 2026-11-23 (follow-up) — UnicodeEncodeError in the startup banner

Reported from a real run: `./scripts/start_all.sh` printed the banner and then
died with

```
UnicodeEncodeError: 'ascii' codec can't encode character '\u2026'
  File "webapp/app.py", line 306, in print_banner
```

Cause: the banner used `"starting…"`, and `tunnel.status()` reports
`enabled: true` whenever the tunnel is not disabled — including when
`cloudflared` is not installed (`installed: false`, `state: unavailable`). So
the `starting…` branch was taken on a root shell whose locale is POSIX/C, where
Python 3.6 encodes stdout as ASCII. One non-ASCII glyph killed the Flask
process before it bound port 5000; the bridge, SLAM and DEM processes then
logged "Connection refused" forever, which looked like the pipeline hanging.

Fixes:
- `print_banner` now has three explicit branches: disabled → `disabled`,
  cloudflared missing → `unavailable (cloudflared not installed)`, otherwise the
  URL or `starting...`. All banner text is ASCII.
- New `_ascii_safe_stdout()` re-wraps `sys.stdout`/`sys.stderr` as UTF-8 with
  `errors="replace"` at startup (Python 3.6 has no `reconfigure()`), so any
  later non-ASCII output (paths, cloudflared text) degrades instead of killing
  the backend.
- `scripts/start_all.sh` now waits up to 15 s for `/api/status`, aborts watch if
  the backend process exits, and prints
  `[start_all] ERROR: the web backend never answered on <url>` and exits 1
  instead of starting three components against a dead backend.

Verified: backend started with `LC_ALL=POSIX LANG= PYTHONIOENCODING=ascii`
answers `/api/status` with 200 in both the `--no-tunnel` (DISABLED) and the
cloudflared-missing (CLOUDFLARED NOT INSTALLED) cases; the banner prints
`unavailable (cloudflared not installed)`; `start_all.sh` with a deliberately
invalid port exits 1 with the new error and starts nothing else.

## 2026-11-23 (follow-up) — bag path argument for start_all.sh

`./scripts/start_all.sh <file.bag>` now replays that bag (previously the path
after `--bag` was ignored and always fell back to the first `.bag` in the repo
root). Accepted forms: bare path, `--bag=<path>`, `--bag` (default bag),
`-h/--help`. Relative paths resolve against the repository root, `~/` expands,
and a missing file exits 2 with `start_all: bag not found: <path>` before any
component starts. The resolved path is forwarded to `play_bag.sh`.

Bug found while adding it: every `scripts/*.sh` sources
`/opt/ros/melodic/setup.bash`, and ROS's `setup.sh` runs
`_setup_util.py "$@"` and sources the result. Script arguments were therefore
handed to the ROS setup — `--help` made `_setup_util.py` print its own usage
text, which was then sourced (`/tmp/setup.sh.*: line 1: usage:: command not
found`, exit 127). All four scripts now save, clear and restore `"$@"` around
the `source` call.

Verified: `--help`/`-h` exit 0 and print the usage block; a missing bag exits 2;
`NO_TUNNEL=1 NO_DEM=1 NO_SLAM=1 ./scripts/start_all.sh OutdoorRoad_cut1.bag`
logged `play_bag: /home/LiDARdashboard/OutdoorRoad_cut1.bag` and the dashboard
reported 9.97 fps / 20,064 pts / 129 frames; `bash -n` clean on all scripts.

## 2026-11-24 — second dataset (`/workspace/datasets/demo1.bag`) did not work

Reported symptom: the dashboard stayed empty for a bag whose topics/fields
differ from `OutdoorRoad_cut1.bag`.

Bag facts: 10 s, 101 frames, `sensor_msgs/PointCloud2` only, single topic
`/livox/lidar`, frame `livox_frame`, 167,616 points/frame, `point_step` 32,
fields `x,y,z,rgb` (packed colour float at offset 16), **no `intensity`**, no
per-point `timestamp`, **no IMU**.

Root causes (in the order they bit):

1. **Every live frame was rejected** —
   `bad frame: 'names', 'formats', 'offsets', and 'titles' dict entries must
   have the same length` in `ros_bridge._extract`. Python 2 leaks comprehension
   variables, so `formats = ["<f4" for _ in ONLY_FIELDS if name in fields]`
   used the *last* value of `name` from the previous comprehension: with
   `x,y,z,intensity` present it accidentally matched the names list, which is
   why the Mid-360 bag worked and this one did not.
2. **No intensity field** — colour modes would have shown zeros.
3. **Topic resolution was a single guess** — with several registered topics
   (a stale publisher, or a bag with Avia/Mid-360/Ouster) the node could pick a
   topic that never publishes; `_lidar_topic:=` values also persist in the ROS
   parameter server, so an old override kept pinning a dead topic.
4. **Bundled ICP could not keep up** — 167k points/frame at stride 1 ran at
   1.6 frames/s, so the map looked frozen.
5. **Startup order** — SLAM and the bridge started before the bag advertised
   its topics.

Fixes:

- `_extract` builds one ordered list of names/formats/offsets from the real
  `PointField` datatypes (int/uint/float32/float64, `count > 1` supported).
- `_intensity()` falls back to `intensity`/`intensities`/`reflectivity`/
  `reflectance`/`refl`/`power`/`i`, and to packed `rgb`/`rgba` luminance, with
  0..1 and 0..65535 ranges normalised to 0..255.
- Wide candidate lists plus keyword and message-type fallbacks in
  `ros_bridge.py`, `lidar_odometry.py` and `slam_web_bridge.py`; every plausible
  topic is subscribed and the first one that really delivers is used. An
  explicit `~topic`/`~lidar_topic` is tried first but not exclusive, and a
  better-ranked topic may take over within the first 5 frames (multi-LiDAR
  bags), after which the extra subscriptions are dropped.
- `slam_core.IcpOdometry(process_stride=0)` decimates dense scans to
  `target_points_per_frame` (12,000) before ICP; `~process_stride` accepts an
  explicit value.
- `start_all.sh` starts bag playback before SLAM/bridge.
- `play_bag.sh` derives its topic list from the bag itself (all
  `sensor_msgs/PointCloud2` + `sensor_msgs/Imu` topics), playing the whole bag
  if none are found; `BAG_TOPICS` still overrides.

Verified:

- `tools/odometry_eval.py /workspace/datasets/demo1.bag --topic /livox/lidar`:
  101 frames, 9.46 frames/s, 0 rejected, 188.23 m path / 188.07 m net, 97%
  inliers (was 1.57 frames/s, identical path within 0.5 m).
- `tools/odometry_eval.py OutdoorRoad_cut1.bag`: unchanged — 453 frames,
  36.78 frames/s, 0 rejected, 49.88 m path (was 49.9 m).
- Full stack on demo1 (`NO_TUNNEL=1 ./scripts/start_all.sh
  /workspace/datasets/demo1.bag`): LIVE 10.04 fps / 152,400 pts, map 1.07M
  points over 644 tiles, 169 trajectory points, DEM `has_grid: true`
  1180x168 with 12,159 ground points, `error: null`, all exports written.
- Full stack on the original bag: live 10.0 fps / 19,968 pts
  (`mid360_frame`), odometry locked `/avia/livox/lidar` then switched to the
  preferred `/mid360/livox/lidar`, 99 frames in 10 s, map 351k points.
- `python2 -m py_compile` and `bash -n` clean on every touched file.

---

# 2026-11-29 — multi-clip replay: LiDAR "spirals upward", map looks like voxels

## Reported symptom

Replaying several 10 s bags/folder clips one after another: the first clip is
fine, then the LiDAR cloud **spirals upward** and the accumulated point cloud
turns blocky, "like a voxel". The user asked whether this is a FAST-LIO2 defect
and whether switching the SLAM backend would fix it.

## Short answer

**No — this is not a FAST-LIO2 bug, and upgrading, rebuilding or replacing it
will not fix it.** FAST-LIO2 (and Point-LIO, LIO-SAM, DLIO, anything tightly
coupled to the IMU) requires a *continuous, monotonic* sensor timeline. The
clips are being replayed in a way that breaks that timeline. The bundled ICP
backend would look less catastrophic here, but that only hides the problem.

## Mechanism

FAST-LIO2 pre-integrates IMU samples between lidar scans and propagates
gravity/velocity over that interval. Two replay patterns break it:

1. **Clip-by-clip playback, or `--follow`, with a dead time at the seam.**
   Each boundary is a publisher gap, and for recordings made by the *old*
   per-segment recorder it is also ~1.7 s of motion that was never written to
   disk. FAST-LIO2 must propagate over that hole using stale IMU rates: the EKF
   covariance blows up, the attitude/gravity estimate tilts, and every
   subsequent scan is registered at a growing offset. Hence "fine for clip 1,
   wrong from clip 2 onwards".
2. **Looping (`BAG_LOOP=--loop`).** `rosbag play` restarts the bag, so header
   stamps jump *backwards* by the whole session length. FAST-LIO2 handles an
   IMU loop-back by clearing its IMU buffer but **does not reset its state**;
   the next scan is propagated with a negative dt, the `-g` term integrates the
   wrong way, and the trajectory corkscrews upward — exactly "after the first
   pass it spirals".

Both are timeline bugs, not estimator bugs. The state that diverges is never
recovered, even if the map/exporter is restarted: `slam_web_bridge` resetting
its session only clears the web map and DEM. FAST-LIO2's ikd-tree and EKF state
survive, so the output keeps being wrong. Only restarting `laserMapping`
clears it.

The "voxel" look is downstream and not a rendering mode: the exporter
voxelises the registered cloud (`voxel_size` 0.15 m, 20 m tiles), so once scans
pile up at divergent poses the map becomes blocky clusters and the LIVE cloud's
registered points look faceted.

## What the repo already does about it

`tools/stitch_clips.py` merges clips into **one bag on a single increasing
timeline**: the same offset is added to `header.stamp`, the Livox `timebase`,
and the float64 per-point `timestamp`, and the inter-clip dead time is replaced
by a 20 ms seam. That is the default for a finished folder:

```bash
./scripts/start_all.sh --file ~/sensor_recording/2026-11-27
```

which should log `one continuous timeline (no clip boundaries, no dead time)`.
So a spiral means one of these is true:

- `BAG_STITCH=0` (clip-by-clip) was used, or `--follow` was selected —
  `play_bag.sh` auto-selects follow mode when a clip's mtime is younger than
  `LIDAR_FOLLOW_WINDOW` (default 120 s), which is easy to trigger on a freshly
  copied folder;
- the clips came from the **old** per-segment recorder, so even stitched there
  is missing motion at the seam (the stitch log shows
  `dead time 1.68 s -> 0.02 s`). Stitching then removes the *dead time* but not
  the *missing motion*: expect a positional jump at the seam, not a spiral.
  Re-record with the current `recording_scripts/record_sensors.sh`, which uses
  one `rosbag record --split` session and has ~5 ms seams;
- `BAG_LOOP=--loop` was used while FAST-LIO2 stayed alive.

Check seam quality without starting the dashboard:

```bash
BAG_STITCH_FORCE=1 ./scripts/start_all.sh --file <clipdir>   # read the log
python2 tools/stitch_clips.py --force <clipdir>/*.bag         # or run directly
```

Every clip should report a dead time of ~0.00x s.

## Recommended procedure

1. Replay a finished folder in the default **stitched** mode. Never
   `BAG_STITCH=0` for old recordings.
2. **Do not use `BAG_LOOP` with a stateful SLAM backend.** To loop, run with
   `NO_SLAM=1`, or restart `laserMapping` for each pass. Restarting only the
   exporter is not enough.
3. In `--follow` mode (live uploads), only use clips from the new split
   recorder; otherwise FAST-LIO2 must be restarted at each boundary.

Diagnostics if it still misbehaves: `rosbag info` each clip for start/end
stamps, watch `/Odometry` z growing steadily, and check the FAST-LIO2 console
for time-sync / IMU-gap warnings.

## Backend comparison

- **Upgrading/replacing FAST-LIO2: no effect.** Any IMU-coupled backend fails at
  a time discontinuity.
- **`SLAM_BACKEND=builtin` would stop the spiral.** `slam_core` uses the IMU
  only as a per-scan gyro prior for deskew (0.2 s lookback) and runs
  scan-to-map ICP from the last pose, so a gap becomes a position jump instead
  of a gravity integration blow-up. That is masking the timeline problem, and
  you keep the existing limits (drift, no loop closure).

## Open items (not implemented)

- `play_bag.sh` / `start_all.sh` print no warning when `BAG_LOOP` is set while
  a stateful SLAM backend runs; `README.md` advertises looping a stitched
  session without that caveat.
- Follow mode does not restart FAST-LIO2 at clip boundaries.
- There is no tool that validates a clip set or merged bag for monotonic
  stamps and reports seam gaps.
- `slam_ws/src/FAST_LIO/` is empty in this checkout (it was built on the
  office machine), so the exact FAST_LIO log lines could not be confirmed here.

---

# 2026-12-02 — backend Q&A: robot_localization, LIO-SAM, FAST-LIO, CuPy

Analysis only (no code changed). Answers to "can we use X here / which backend
is best", grounded in this checkout rather than in general.

## Verified scenario facts

| Fact | Value | Consequence |
| --- | --- | --- |
| ROS | `melodic`, Ubuntu 18.04.6 | C++ backends must target Melodic/PCL 1.8 |
| Python | 2.7 for all ROS nodes, numpy **1.13.3** | no modern GPU stack |
| LiDAR / IMU | `/mid360/livox/lidar` + `/mid360/livox/imu`, 10 Hz | single 360° sensor is enough for FAST-LIO2 |
| IMU axes | **6** — `orientation` is `(0,0,0,0)`, `orientation_covariance[0] = 0.0` | 9-axis backends must be reconfigured or reject it |
| GNSS | `/gnss_pose` present but **static** (~1e-7 m/msg) | no global correction, no `navsat_transform`, no ground truth |
| GPU | none (`nvidia-smi` not found) | GPU acceleration is not an option |
| Bag length | `OutdoorRoad_cut1.bag`, 45.3 s, 29,815 msgs | no revisit → loop closure untestable |
| `cupy` | referenced nowhere in the repo | would be a new dependency, not existing usage |

## `robot_localization`

EKF/UKF **sensor-fusion** package only. It fuses existing pose/velocity/IMU
estimates into one smooth `nav_msgs/Odometry` + TF; it does **not** do scan
matching, mapping or loop closure, so it cannot fix drift. On this bag its
usual killer feature (GNSS + `navsat_transform`) is dead because `/gnss_pose`
is static.

Verdict: usable only as a *downstream* layer, e.g. fuse FAST-LIO2's `/Odometry`
with the Mid-360 gyro to smooth orientation and publish TF. With a 6-axis IMU
the IMU input must be configured `imu0_config` with orientation/yaw-absolute
flags cleared (`vyaw` + accel only, `_differential` for roll/pitch), otherwise
it double-counts orientation. No wiring exists today, but it needs no code:
`slam_web_bridge.py` line 66 already lists `/odometry/filtered` as an odometry
candidate, so a `robot_localization` node publishing that topic is picked up
automatically.

## LIO-SAM

Technically drop-in (`/lio_sam/mapping/odometry` and
`/lio_sam/mapping/cloud_registered` are already candidates at lines 63 and 68),
but a poor fit:

- requires a **9-axis IMU** (it builds an IMU preintegration factor with
  orientation, and its `imuPreintegration` node pulls `/imu/data` with
  orientation); this bag has a 6-axis IMU, so the IMU factor is either dropped
  or degraded to yaw from raw gyro;
- its value is **loop closure + GPS factor** — with a static GNSS and a 45 s
  never-revisited path there is nothing for either to close;
- heaviest build of the group on Melodic (GTSAM + `utility.h` PCL fork).

Verdict: **no** — all cost, none of the benefit here.

## FAST-LIO family — naming, because the names are confusing

| Name | What it is | Status here |
| --- | --- | --- |
| FAST-LIO **v1** | feature extraction + iterated EKF on features | obsolete, don't use |
| **FAST-LIO2** (repo `fast_lio`, node `laserMapping`) | direct registration of **raw** points into an **ikd-Tree**, ESIKF, `r3live`-era; needs only gyro+accel | the right backend; already referenced by `mid360_slam_web.launch:32` |
| **FAST_LIO_SLAM** | FAST-LIO2 + SC-PGO (Scan Context loop closure) | same estimator plus a loop-closure layer; not a different algorithm |
| Point-LIO | point-by-point update, handles aggressive motion / degenerate IMU | the alternative if motion is violent |

FAST-LIO2 already appears integrated on paper: the launch file starts
`pkg="fast_lio" type="fastlio_mapping" name="laserMapping"`, and the exporter
already lists `/fast_lio/odometry`, `/point_lio/odometry`,
`/dlio/odom_node/odom`. What is missing is only the **build**:
`slam_ws/src/FAST_LIO/` is empty in this checkout (built on another machine).

## Verdict

1. **FAST-LIO2** for this scenario: 6-axis-IMU compatible, direct raw-point
   registration suits the dense Mid-360 cloud, lowest latency of the viable
   options, and the repo is already wired for it. **Point-LIO** if motion is
   aggressive or the IMU is unreliable.
2. **LIO-SAM: no** (9-axis IMU requirement, no loop/GNSS value on this data).
3. **FAST-LIO1: no** (superseded). **FAST_LIO_SLAM** only if a longer,
   revisiting dataset is recorded — its SC-PGO is what would actually reduce
   drift.
4. **Bundled `lidar_odometry.py`** stays the working default until FAST-LIO2 is
   built here; it is correct but drifts (no loop closure).
5. **`robot_localization`: optional add-on**, not a SLAM fix.
6. **Don't swap algorithms to fix the 2026-11-29 spiral** — that is a
   timeline/stitching bug (see that section), and every IMU-coupled backend
   fails the same way at a time discontinuity.

## CuPy

`cupy` is NumPy's API on the GPU (same `ndarray` calls, memory lives in VRAM,
kernels are compiled on first call). It is a *drop-in for array maths*, not a
SLAM library.

Not usable here, on four independent counts:

1. **No GPU** on this machine (`nvidia-smi` not found) — CuPy would refuse at
   import-time device selection.
2. **Python 2.7** — CuPy dropped Python 2 after the 7.x series, and the ROS
   nodes (`slam_core.py`, `lidar_odometry.py`) are Python 2.
3. **The hot loop has no CuPy equivalent.** `slam_core` is dominated by
   `scipy.spatial.cKDTree` nearest-neighbour queries (tree built at line 159)
   and `np.linalg.svd` (Umeyama). CuPy has no `cKDTree`; the GPU route is
   cuML/cuVS or a hand-written GPU voxel hash, i.e. a rewrite, not a port.
4. **There is no bottleneck to remove.** The pipeline is sensor-bound: 10 Hz
   live, and `tools/odometry_eval.py` already runs the 45 s bag at ~41.7 fps
   (36.8 fps on the dense `demo1.bag` after decimation). Cheaper CPU wins
   exist first: lower `target_points_per_frame`, coarser `voxel_size`, KD-tree
   reuse, or OpenMP/PCL (`ndt_omp`-style) in a C++ node.

If GPU acceleration is ever wanted, it belongs to the **DEM** side
(`webapp/dem_service.py`, Python 3, grid-minimum + SMRF mask) on a machine
with a GPU — not to the odometry node.

---

# 2026-12-03 — replace plain FAST-LIO2 with FAST_LIO_SLAM (FAST-LIO2 + SC-PGO)

## Why

The previous backend was either the bundled ICP odometry (`builtin`) or a
plain FAST-LIO2 node started externally. Neither closes loops, so the
dashboard's `GLOBAL MAP` drifts on any recording that revisits a place.
FAST_LIO_SLAM (gisbi-kim) is FAST-LIO2 with **SC-PGO**: Scan Context place
recognition plus a GTSAM iSAM2 pose graph. That is the smallest change that
adds loop closure to the existing Mid-360 workflow.

Source: https://github.com/gisbi-kim/FAST_LIO_SLAM (checked out as reference at
`/tmp/opencode/fastlio_slam/FAST_LIO_SLAM-main`).

The integration does **not** replace the local FAST-LIO2 front-end. The repo's
`slam_ws/src/FAST_LIO` is newer than the copy vendored by FAST_LIO_SLAM, so the
existing front-end stays and only the SC-PGO package is added. FAST_LIO_SLAM is
by definition "FAST-LIO2 + SC-PGO", so this is the same stack with the better
front-end.

## Architecture

```
/livox/lidar  (sensor_msgs/PointCloud2, per-point float64 timestamp)
      │
      ▼
livox_pc2_to_custom.py            livox_ros_driver/CustomMsg
      │                           (/livox/lidar_custom)
      ▼
FAST-LIO2 front-end  (fast_lio / fastlio_mapping)
      │  /Odometry
      │  /cloud_registered_body        (IMU/body frame)
      │  /cloud_registered_lidar       (LiDAR frame; new publisher)
      ▼
SC-PGO  (aloam_velodyne / alaserPGO)
      │  Scan Context loop detection + GTSAM iSAM2 pose graph
      │  /aft_pgo_odom, /aft_pgo_path, /aft_pgo_map
      ▼
slam_web_bridge.py  → dashboard GLOBAL MAP / trajectory / DEM
```

FAST-LIO still publishes its live diagnostics (`/Odometry`, `/cloud_registered`,
`/path`), but the exporter deliberately subscribes to SC-PGO's outputs so the
map shown is the loop-closed one.

## Files added / changed

| File | Change |
| --- | --- |
| `slam_ws/src/SC-PGO/` | New package, copied from FAST_LIO_SLAM (include, src, launch, rviz_cfg, config). Package name `aloam_velodyne`, executable `alaserPGO`. |
| `slam_ws/src/SC-PGO/CMakeLists.txt` | Rewritten: GTSAM is required; Ceres/OpenCV are optional and only build the legacy A-LOAM nodes. |
| `slam_ws/src/SC-PGO/config/mid360.yaml` | New SC-PGO config for the Mid-360. |
| `slam_ws/src/SC-PGO/launch/fastlio_mid360.launch` | New launch: loads `mid360.yaml`, remaps FAST-LIO topics, starts `alaserPGO`. |
| `slam_ws/src/FAST_LIO/config/mid360_slam.yaml` | New FAST-LIO front-end config for the `CustomMsg` Livox path. |
| `slam_ws/src/FAST_LIO/src/laserMapping.cpp` | Added `publish_frame_lidar()` and a `/cloud_registered_lidar` publisher. |
| `slam_ws/src/lidar_slam_bridge/launch/mid360_fastlio_slam.launch` | New canonical full stack: converter + FAST-LIO + SC-PGO + exporter. |
| `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch` | Rewritten as a compatibility wrapper (old entry point still works). |
| `slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py` | Added optional `~path_topic` + `nav_msgs/Path` trajectory tracking; `/aft_pgo_*` candidates; larger cloud queue. |
| `scripts/start_slam.sh` | Default `SLAM_BACKEND=fastlio_slam`; sources the catkin workspace; checks the binaries and prints build instructions; launches the combined stack. |
| `scripts/build_fastlio_slam.sh` | New builder; optional `--with-gtsam` builds GTSAM 4.0.2 into `~/.local/gtsam-4.0.2`, `--clean` removes build/devel. |
| `README.md`, `requirements.txt`, `rewards.md` | FAST_LIO_SLAM is documented as the default; build/GTSAM instructions and new env vars added. |
| `webapp/static/js/app.js`, `webapp/static/js/viewer.js` | User-facing "FAST-LIO2" wording changed to "SLAM"/"SLAM backend" where it described the running process. |
| `webapp/map_ingest.py`, `webapp/map_hub.py` | Docstrings updated from "FAST-LIO2 web exporter" to "SLAM web exporter". |
| `context.md` | This section: rationale, architecture, file inventory, config, commands, installed artefacts, verification and limitations. |

## Mid-360 configuration

There is no `mid360.yaml` upstream, so both halves got one.

`slam_ws/src/FAST_LIO/config/mid360_slam.yaml`:

- `preprocess/lidar_type: 1` selects the Livox `CustomMsg` path.
- `preprocess/scan_line: 4` for the Mid-360's four laser lines.
- `blind: 0.5`, `point_filter_num: 3`.
- `extrinsic_T: [-0.011, -0.02329, 0.04412]` — the Mid-360 manual places the
  IMU at `(+11.0, +23.29, -44.12) mm` in LiDAR coordinates; FAST-LIO wants the
  LiDAR position in the IMU frame, hence the negation.
- `scan_bodyframe_pub_en: true` so `/cloud_registered_body` is published.

`slam_ws/src/SC-PGO/config/mid360.yaml`:

- `keyframe_meter_gap: 1.0`, `keyframe_deg_gap: 10.0`.
- `sc_dist_thres: 0.25` (strict enough to avoid false loops).
- `sc_max_radius: 80.0` (lower to 40 for indoor-only recordings).
- `mapviz_filter_size: 0.2` for the re-published `/aft_pgo_map`.
- `scan_line`, `minimum_range`, `mapping_*` are kept for the optional A-LOAM
  nodes but do not affect the FAST-LIO + SC-PGO path.

## Exporter / topic changes

- `slam_web_bridge.py` now accepts `~path_topic` (any `nav_msgs/Path`). When
  present, the trajectory is built from newly stamped path poses instead of
  sampling the latest odometry pose. SC-PGO republishes the full path, so a
  monotonically increasing `last_path_stamp` marks which vertices are new.
- Candidate lists now try `/aft_pgo_odom`, `/aft_pgo_path` and `/aft_pgo_map`
  first, then the old FAST-LIO / LIO-SAM / Point-LIO / DLIO names.
- The registered-cloud subscriber queue was enlarged and `buff_size` raised to
  `2**26`, because `/aft_pgo_map` is a large accumulated cloud.
- `mid360_fastlio_slam.launch` pins `odom_topic=/aft_pgo_odom`,
  `path_topic=/aft_pgo_path`, `cloud_topic=/aft_pgo_map`; auto-detection still
  works for other backends.

## Commands

```bash
# one-time build (no sudo needed for GTSAM)
./scripts/build_fastlio_slam.sh --with-gtsam

# default: FAST_LIO_SLAM
./scripts/start_slam.sh
./scripts/start_all.sh --bag

# zero-build fallback
SLAM_BACKEND=builtin ./scripts/start_slam.sh

# exporter only, against a backend you started
SLAM_BACKEND=external SLAM_NAME=fast-lio2 ./scripts/start_slam.sh
```

`start_slam.sh` resolves `/livox/lidar` and `/livox/imu` from the bag, checks
`slam_ws/devel/lib/fast_lio/fastlio_mapping` and
`slam_ws/devel/lib/aloam_velodyne/alaserPGO`, and exits with the build command
if either is missing.

## Installed / downloaded artefacts (no sudo)

Nothing was installed system-wide. `dpkg -l` still shows **no** `gtsam` or
`ceres` package, and there are no `/usr/include/gtsam` or `/usr/include/ceres`
headers. The stack uses a private GTSAM build instead.

Already present on the machine (not installed by this change): PCL, Eigen3,
Boost 1.65, OpenMP, OpenCV (via ROS), `libboost-all-dev`. Ceres is absent and is
not needed; it only gates SC-PGO's legacy A-LOAM binaries.

Downloaded / created:

| Path | Size (approx) | What it is |
| --- | --- | --- |
| `~/.cache/fastlio_slam/gtsam-4.0.2.tar.gz` | 26 MB | GTSAM 4.0.2 release tarball downloaded from GitHub |
| `~/.cache/fastlio_slam/gtsam-4.0.2/` | 84 MB | extracted GTSAM source |
| `~/.cache/fastlio_slam/gtsam-4.0.2/build/` | 31 MB+ | in-tree GTSAM build objects (CMake 3.10 style) |
| `~/.local/gtsam-4.0.2/` | see below | installed private GTSAM (`lib/libgtsam.so`, `include/gtsam/...`, CMake config) |
| `slam_ws/build/` | 14 MB+ | catkin build tree (contains pre-existing tracked files too) |
| `slam_ws/devel/` | 0.5 MB+ | catkin devel space with `fast_lio` / `aloam_velodyne` executables and setup files |
| `/tmp/opencode/fastlio_slam/FAST_LIO_SLAM-main` | reference only | extracted upstream FAST_LIO_SLAM snapshot used to copy SC-PGO and compare topics; not part of the repo |

The upstream reference checkout came from
`https://github.com/gisbi-kim/FAST_LIO_SLAM` (main branch, downloaded
2026-12-03). Only `SC-PGO/` was copied into the workspace; its `FAST-LIO/`
copy was deliberately not used because the local `slam_ws/src/FAST_LIO` is
newer.

These are outside the repository except `slam_ws/build` and `slam_ws/devel`.
They are safe to delete and rebuild:

```bash
rm -rf ~/.cache/fastlio_slam ~/.local/gtsam-4.0.2
./scripts/build_fastlio_slam.sh --clean --with-gtsam
```

Environment wiring added so the private library is found:

- `build_fastlio_slam.sh` prepends `$GTSAM_PREFIX` to `CMAKE_PREFIX_PATH` and
  `$GTSAM_PREFIX/lib` to `LD_LIBRARY_PATH` before `catkin_make`.
- `start_slam.sh` prepends `~/.local/gtsam-4.0.2/lib` to `LD_LIBRARY_PATH`
  before `roslaunch`, so `alaserPGO` can load `libgtsam.so` without a system
  install.
- `GTSAM_JOBS` can cap the GTSAM compile parallelism (default `nproc`).

## Verification

Checked here:

- `bash -n scripts/start_slam.sh scripts/build_fastlio_slam.sh` — clean.
- `python2 -m py_compile slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py`
  — clean.
- All three launch files parse as XML.
- The bag's `/livox/lidar` really does carry `x, y, z, timestamp` fields, which
  is what `livox_pc2_to_custom.py` requires.
- SC-PGO's actual subscriptions/outputs were checked in
  `laserPosegraphOptimization.cpp`: it consumes `/velodyne_cloud_registered_local`
  (remapped to `/cloud_registered_body`) and `/aft_mapped_to_init` (remapped to
  `/Odometry`), and publishes `/aft_pgo_odom`, `/aft_pgo_path`, `/aft_pgo_map`.
- Our `publish_frame_lidar()` matches upstream FAST-LIO_SLAM byte-for-byte
  except that it does not decrement `publish_count` (upstream decrements it in
  both body and lidar publishers, which double-counts).
- `build_fastlio_slam.sh` was fixed for CMake 3.10.2 (Ubuntu 18.04): it does
  not use `cmake -S/-B` or `cmake --install` (both post-3.10); it configures
  in-tree and runs `make install` instead. It also prepends the private GTSAM
  prefix to `CMAKE_PREFIX_PATH` instead of replacing it (catkin still needs
  `/opt/ros/melodic`), and both the build and `start_slam.sh` add
  `~/.local/gtsam-4.0.2/lib` to `LD_LIBRARY_PATH`.
- The first full GTSAM link failed with `Point2.cpp.o: file not recognized:
  file truncated`. The cause was a zero-length object left by an interrupted
  build (server restart), not a compiler error. `build_fastlio_slam.sh` now
  deletes zero-length `*.o` files before `make`, so interrupted builds resume
  instead of failing at link time.
- SC-PGO `laserPosegraphOptimization.cpp` included `<ceres/ceres.h>` but never
  used Ceres symbols; on this machine Ceres is not installed. The include was
  removed so `alaserPGO` builds in the GTSAM-only configuration we actually
  ship. Legacy A-LOAM nodes (`laserOdometry`, `laserMapping`,
  `scanRegistration`, `kittiHelper`) still need Ceres/OpenCV and remain gated
  off in `CMakeLists.txt`.
- The bag's `timestamp` field was sampled: values are absolute nanoseconds
  (`~1.793378484466e18`), spanning ~100.6 ms per scan, so the converter's
  `header_ns` subtraction and the `CustomPoint.offset_time` mapping are valid.

## Limitations

- GTSAM 4.x is not installed system-wide here, and there is no sudo password.
  The supported path is `./scripts/build_fastlio_slam.sh --with-gtsam`, which
  builds a private GTSAM. A full end-to-end run is therefore only possible
  after that build completes.
- SC-PGO's `launch/fastlio_ouster64.launch` remaps `/cloud_for_scancontext` to
  `/cloud_registered_lidar`, but this SC-PGO revision never subscribes to
  `/cloud_for_scancontext`; it uses the body cloud. The remap is kept for
  upstream compatibility and `/cloud_registered_lidar` is still published.
- The exporter appends new path poses; a loop closure that changes *old* poses
  updates the map but does not retract trajectory vertices already sent to the
  browser.
- `slam_ws/src/FAST_LIO` is a git submodule. `laserMapping.cpp` is now modified
  inside it; committing that change requires a commit in the submodule as well
  as the parent repo.

---

# 2026-12-03 (later) — reverted FAST_LIO_SLAM; back to plain FAST-LIO2

## Decision

The SC-PGO / FAST_LIO_SLAM experiment (the entry above) is **cancelled**. The
dashboard is to run on **plain FAST-LIO2 only**. Every code, config, launch and
documentation change from that experiment has been reverted; the working tree is
back to commit `96293c1` ("all the things done"). The only file that differs
from that commit is this `context.md` (this section and the retained one above).

Rationale: loop closure was only worth its cost if the stack ran; FAST-LIO2 is
already the right estimator for the 6-axis Mid-360 setup (see the 2026-12-02
backend Q&A), and the SC-PGO layer added GTSAM, a second C++ package and topic
plumbing for a benefit that this 45 s never-revisited bag cannot demonstrate.

## What was reverted / deleted

Restored to HEAD with `git checkout HEAD -- .` (everything except `context.md`):

- `scripts/start_slam.sh` — `SLAM_BACKEND` default is `builtin` again; the
  `fastlio_slam` branch, the devel/`LD_LIBRARY_PATH` sourcing and the binary
  checks are gone; `external` starts only `slam_web_bridge.py`, as before.
- `scripts/play_bag.sh` — back to the plain `follow_loop` (no `--stream`, no
  `tools/stream_clips.py` hand-off).
- `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch` — original
  FAST-LIO2 launch again: `livox_pc2_to_custom.py` + `fast_lio/fastlio_mapping`
  (`laserMapping`) + `slam_web_bridge.py` on `/Odometry` / `/cloud_registered`.
- `slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py` — `/aft_pgo_*`
  candidates, `~path_topic` and `nav_msgs/Path` trajectory tracking removed.
- `slam_ws/src/FAST_LIO` (submodule) — `src/laserMapping.cpp` back to upstream
  `7cc4175` (the extra `/cloud_registered_lidar` publisher is gone) and the new
  `config/mid360_slam.yaml` deleted.
- `README.md`, `requirements.txt`, `rewards.md` — FAST_LIO_SLAM is no longer
  the documented default; the docs match the `builtin` / `external` backends.
- `webapp/map_hub.py`, `webapp/map_ingest.py`, `webapp/static/js/app.js`,
  `webapp/static/js/viewer.js` — the "SLAM backend" wording reverted to the
  original FAST-LIO2 wording.
- `slam_ws/build/`, `slam_ws/devel/` — catkin files restored to HEAD.

Deleted (were untracked, created only by that experiment):

- `slam_ws/src/SC-PGO/` (whole package: SC-PGO, Scan Context, mid360 config,
  `fastlio_mid360.launch`).
- `slam_ws/src/lidar_slam_bridge/launch/mid360_fastlio_slam.launch`.
- `scripts/build_fastlio_slam.sh`.
- `tools/stream_clips.py` (+ `.pyc`) — was only used by play_bag's `--follow`.
- SC-PGO build/devel artefacts: `slam_ws/build/SC-PGO/`,
  `slam_ws/devel/share/aloam_velodyne/`, `slam_ws/devel/lib/pkgconfig/aloam_velodyne.pc`,
  and the stray `slam_ws/build/CMakeFiles/Progress/*` files.

Left on disk **outside** the repo (harmless, not used by anything now; safe to
delete):

```bash
rm -rf ~/.cache/fastlio_slam ~/.local/gtsam-4.0.2
```

## Current state / how to run FAST-LIO2

The canonical FAST-LIO2 path is unchanged from before the experiment:

```bash
# build the front-end once (Melodic, PCL 1.8)
cd slam_ws && source /opt/ros/melodic/setup.bash && catkin_make && source devel/setup.bash

# exporter only, against a FAST-LIO2 node you started yourself
SLAM_BACKEND=external SLAM_NAME=fast-lio2 ./scripts/start_slam.sh

# or the full FAST-LIO2 web stack (converter + laserMapping + exporter)
roslaunch lidar_slam_bridge mid360_slam_web.launch input_topic:=/mid360/livox/lidar

# zero-build fallback
SLAM_BACKEND=builtin ./scripts/start_slam.sh
```

Note: `slam_ws/devel/lib/fast_lio/` is **empty in this checkout** (the binary
was always built on another machine / not committed), so FAST-LIO2 must be
built with `catkin_make` before `mid360_slam_web.launch` will run. The source
and the Mid-360 config that shipped with HEAD are present; nothing
experiment-specific is needed.

Consequence of dropping SC-PGO: no loop closure, so `GLOBAL MAP` still drifts
on recordings that revisit a place. That is the known, accepted limitation
documented in README §13.7 for the FAST-LIO2 setup.

## Verification of the revert

- `git status --porcelain -uall` shows only ` M context.md` (plus the
  pre-existing untracked `tools/stitch_clips.pyc`); the FAST_LIO submodule is
  clean.
- `bash -n` clean on `start_slam.sh`, `play_bag.sh`, `start_all.sh`;
  `python2 -m py_compile slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py`
  clean.
- `grep -rI 'SC-PGO|aft_pgo|fastlio_slam|build_fastlio_slam'` over the repo
  (excluding `.git`, `context.md`, `build`, `devel`) returns nothing.
- No live ROS run was performed for this revert; it restores exactly the
  previously documented and tested HEAD state.

---

# 2026-12-03 (later still) — dashboard reachable over the LAN

## Why

Until now the Flask backend bound `127.0.0.1`, so the dashboard could only be
opened on the machine running it. Request: with the laptop and the Jetson Nano
on the same network, opening `http://<machine-lan-ip>:5000` from the other
machine must show the dashboard — either direction, no tunnel.

## What changed

- `webapp/app.py`
  - `--host` default is now `0.0.0.0` (still overridable with
    `LIDAR_WEB_HOST` / `--host`), so Flask listens on every interface.
  - New `_lan_ip()` helper (UDP socket, no packets sent, falls back to
    `gethostbyname`) used for the startup log and banner.
  - `print_banner(port, host, tunnel)` gained a **NETWORK ACCESS** block with
    the LAN URL. On a loopback-only bind it prints
    `(loopback only; use --host 0.0.0.0)` instead.
- `scripts/start_web.sh` — default `HOST=0.0.0.0`; prints both the local and
  the LAN URL (`hostname -I`). `LIDAR_WEB_HOST=127.0.0.1` restores the old
  local-only behaviour.
- `scripts/start_all.sh` — after the existing local URL it prints
  `dashboard: http://<lan-ip>:<port>/ (same LAN)`. Its readiness probe still
  uses `127.0.0.1`, so startup checks are unchanged.
- `README.md` — §5.0 documents the LAN URL and the new default bind.

Nothing else moved: the ROS bridge ingest port (8765), the SLAM/map ingest port
(8766) and the DEM worker connection all stay on loopback, and the Cloudflare
tunnel still fronts `127.0.0.1:<port>`.

## Security note

Binding `0.0.0.0` exposes the dashboard to every device on the LAN. The
`/internal/*` map-stream endpoints are guarded by `_local_request()` and still
answer only loopback clients (verified: DEM still PATCHes over 127.0.0.1).
There is no authentication on the public dashboard pages/WebSockets, so only
use this on a trusted network.

## Verified

- `python3 -m py_compile webapp/app.py`, `bash -n` on `start_web.sh` and
  `start_all.sh` — clean.
- Live run on port 5099: `ss -tlnp` shows `0.0.0.0:5099`; `/api/status`
  returns 200 from both `127.0.0.1` and the machine's LAN address
  (`192.168.1.101` in this test); banner prints both URLs.
- Not verified: an actual request from a second physical machine (no Jetson on
  this network during the test), and no `ufw`/firewall check was performed.

## If the other machine still cannot connect

1. `sudo ufw status` — allow the port if a firewall is active:
   `sudo ufw allow 5000/tcp`.
2. Confirm both machines are on the same subnet (`ip addr` / `hostname -I`).
3. Check `ss -tlnp | grep 5000` on the host shows `0.0.0.0:5000`, not
   `127.0.0.1:5000`.
4. On the Jetson, make sure the URL uses the *host's* IP, not `localhost`
   (which always means the Jetson itself).

---

# 2026-12-04 — audit of what the cancelled FAST_LIO_SLAM attempt left installed

The FAST_LIO_SLAM experiment stays **cancelled** (see the 2026-12-03 "later"
section). Nothing below re-enables it. This is the inventory requested after the
revert: what was downloaded/installed, what is still on disk, and how to remove
it.

## Repo state (verified 2026-12-04)

- Working tree is at `dfc94d9` ("same network visibility"); apart from this
  `context.md` audit, everything is clean and the revert to plain FAST-LIO2 is
  intact.
- No `slam_ws/src/SC-PGO/`, no `scripts/build_fastlio_slam.sh`, no
  `mid360_fastlio_slam.launch`, no `fastlio_slam` branch in
  `scripts/start_slam.sh` (default is still `SLAM_BACKEND=builtin`).
- `slam_ws/src/FAST_LIO` submodule is clean (no `/cloud_registered_lidar`
  patch, no `config/mid360_slam.yaml`; the shipped `config/mid360.yaml` is
  there).
- `slam_ws/devel/lib/fast_lio/` is empty: the FAST-LIO2 binary was never built
  in this checkout.
- One leftover from the abandoned build was found and removed:
  `slam_ws/devel/lib/aloam_velodyne/` (empty directory, no binaries, no git
  content).
- No `SC-PGO`/`aloam`/`GTSAM` strings remain in `slam_ws/build` or
  `slam_ws/devel`, and `git status --porcelain -uall` shows only `context.md`
  modified.

## Installed outside the repo

| Path | Size | Contents / status |
| --- | --- | --- |
| `~/.local/gtsam-4.0.2/` | 9.0 MB | **Complete** GTSAM 4.0.2 install: `lib/libgtsam.so.4.0.2` (4.7 MB), `lib/libmetis.so`, `lib/libCppUnitLite.a`, `include/gtsam/...`, `lib/cmake/GTSAM/GTSAMConfig.cmake`, `bin/wrap` |
| `~/.cache/fastlio_slam/gtsam-4.0.2.tar.gz` | 26 MB | GitHub release tarball (`borglab/gtsam`, tag `4.0.2`) |
| `~/.cache/fastlio_slam/gtsam-4.0.2/` | 84 MB | extracted GTSAM source |
| `~/.cache/fastlio_slam/gtsam-4.0.2/build/` | 39 MB | in-tree build objects (included in the 84 MB above) |
| `~/.cache/fastlio_slam/` (total) | 148 MB | tarball + source + build cache |

GTSAM build settings used (for reproducibility):
GTSAM 4.0.2, Release, `CMAKE_INSTALL_PREFIX=~/.local/gtsam-4.0.2`,
`GTSAM_BUILD_TESTS=OFF`, `GTSAM_BUILD_EXAMPLES_ALWAYS=OFF`,
`GTSAM_BUILD_UNSTABLE=OFF`, `GTSAM_BUILD_PYTHON=OFF`,
`GTSAM_USE_SYSTEM_EIGEN=ON`, `GTSAM_WITH_TBB=OFF`, `-j2` (Boost 1.65.1,
Eigen 3.3.4; MKL, GeographicLib and Doxygen were absent but are not needed).
CMake 3.10.2 does not support `cmake -S/-B` or `cmake --install`, so the build
was configured in-tree and installed with `make install`.

The GTSAM install works: a throwaway program including
`gtsam/geometry/Pose2.h` and `gtsam/nonlinear/ISAM2.h` compiled, linked and
ran. Note that `libmetis.so` is a *transitive* dependency of `libgtsam.so`, so
link-time RPATH alone is not enough at runtime; `LD_LIBRARY_PATH` must include
`~/.local/gtsam-4.0.2/lib` (this is why the deleted build/start scripts exported
it). If the install is ever reused, set:

```bash
export CMAKE_PREFIX_PATH="$HOME/.local/gtsam-4.0.2:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$HOME/.local/gtsam-4.0.2/lib:${LD_LIBRARY_PATH:-}"
```

## Installed system-wide

**Nothing.** In particular:

- No `apt`/`dpkg` packages were installed (no `gtsam`, no `ceres`).
- No `/usr/include/gtsam`, `/usr/include/ceres`, `/usr/local/lib/libgtsam.so`
  or `/opt/ros/melodic/lib/libgtsam.so`.
- `ldconfig -p` has no GTSAM entry; no `ld.so.conf.d` file was added.
- No changes to `~/.bashrc`, `~/.profile` or system environment files.
- No services, udev rules or firewall changes.

Already present before the attempt and still unchanged: PCL, Eigen3 3.3.4,
Boost 1.65.1, OpenMP, OpenCV (via ROS). **Ceres is still not installed**;
SC-PGO's `alaserPGO` never built because the attempt was interrupted, and the
Ceres include removal made during the attempt no longer exists after the
revert.

## What the interruption left behind

- The GTSAM build/link was interrupted once by a server restart, leaving a
  zero-length `Point2.cpp.o`. Deleting zero-length `*.o` files fixed the link.
- `slam_ws` catkin got as far as compiling `alaserPGO` and
  `fastlio_mapping`, but no executable was produced before the revert.
- The only repo-side residue was the empty `slam_ws/devel/lib/aloam_velodyne/`
  directory removed above.

## Cleanup (frees ~157 MB, no repo impact)

```bash
rm -rf ~/.cache/fastlio_slam ~/.local/gtsam-4.0.2
```

That removes the only things this experiment installed outside the repository.
The repo is already clean and needs no further revert.

## If FAST_LIO_SLAM is ever retried

The full procedure, file list, topic contract and verification notes are in the
retained 2026-12-03 section above. The deleted pieces (SC-PGO package,
`build_fastlio_slam.sh`, `mid360_fastlio_slam.launch`, bridge path support)
would have to be recreated. The GTSAM install in `~/.local/gtsam-4.0.2` can be
reused as-is; only the two environment variables above are required. Do not
reuse it while the plain-FAST-LIO2 decision stands.

---

# 2026-12-04 (later) — FAST-LIO2 build fallback: this checkout first, then ~/ws_livox

## Why

The PC and the Jetson Nano do not keep the FAST-LIO2 build in the same place.
On the PC the build can live inside the repository (`slam_ws/build`,
`slam_ws/devel`); on the Nano the working build lives in `~/ws_livox`. Until now
`SLAM_BACKEND=fastlio2` did not exist: FAST-LIO2 had to be started by hand from
whichever workspace happened to be sourced, and pointing it at the wrong one
either failed with `[fastlio_mapping] is neither a launch file ... nor a node`
or ran a foreign-architecture binary.

Request: when the webapp uses FAST-LIO2, use the build inside this checkout if
it is present, otherwise fall back to `~/ws_livox`.

## What changed

- New `scripts/fastlio2_ws.sh` (sourceable, not executed) — the single place that
  resolves a FAST-LIO2 workspace. A candidate only counts when both
  `devel/lib/fast_lio/fastlio_mapping` is executable and `devel/setup.bash`
  exists, so an empty/source-only checkout cannot hide a working backup.
  Order:
  1. `$FASTLIO_WS` — explicit override.
  2. `$LIVOX_WS` — Livox workspace override.
  3. `<repo>/slam_ws` — the build inside this checkout.
  4. `$HOME/ws_livox` — backup / the Nano's normal location.

  Exported helpers: `fastlio2_workspace_candidates`, `fastlio2_has_build`,
  `fastlio2_find_workspace`.

- `scripts/start_slam.sh`
  - New backend `SLAM_BACKEND=fastlio2` (aliases `fast-lio2`, `fast_lio`,
    `fastlio`). It resolves the workspace with the helper above, sources that
    workspace's `devel/setup.bash`, and launches
    `lidar_slam_bridge mid360_slam_web.launch` (converter + `laserMapping` +
    exporter on 8766). `LIDAR_TOPIC` is forwarded as `input_topic:=...`;
    `LIDAR_MAP_PORT` is forwarded as `map_port:=...`, and `SLAM_NAME` (default
    `fastlio2`) as `backend_name:=...` for the dashboard label.
  - `mid360_slam_web.launch` gained the `backend_name` argument (default
    `fastlio2`) so the exporter no longer reports the old `generic` label.
  - `catkin`'s `setup.bash` rewrites `ROS_PACKAGE_PATH`, which would drop this
    checkout. `start_slam.sh` puts `<repo>/slam_ws/src` back after sourcing the
    selected workspace, so the launch file and exporter always come from this
    repository even when the FAST-LIO2 binary comes from `~/ws_livox`.
  - If no candidate has a build, it lists every path it checked and prints the
    `catkin_make` commands, then exits 2. `FASTLIO_WS` can point it at another
    workspace.
  - `builtin` (default) and `external` are unchanged. `external` still starts
    only the exporter, for a FAST-LIO2/Point-LIO/LIO-SAM/DLIO node the user
    started themselves.
  - Header/environment docs updated.

- `README.md` §13.1/§13.2/§13.3 — FAST-LIO2 table row, the
  `SLAM_BACKEND=fastlio2` command, `FASTLIO_WS`, and the precedence.

- `fastlio2_guide.md` §7 Path A — documents the automatic workspace selection in
  addition to the manual `source slam_ws/devel/setup.bash` + `roslaunch` path.

## Commands

```bash
# the webapp's SLAM entry point; no need to source the workspace first
SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh

# same, as part of the whole stack
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag

# force a workspace instead of the automatic order
FASTLIO_WS=~/another_ws SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh

# still supported: attach the exporter to a node you launched yourself
SLAM_BACKEND=external SLAM_NAME=fast-lio2 ./scripts/start_slam.sh
```

## Verified

- `bash -n scripts/start_slam.sh scripts/fastlio2_ws.sh` — clean.
- Resolver unit check with a throwaway workspace: `FASTLIO_WS=<tmp> ...` returns
  that workspace when `devel/lib/fast_lio/fastlio_mapping` is executable and
  `devel/setup.bash` exists.
- In this checkout the resolver reports no build (`slam_ws/devel/lib/fast_lio/`
  is empty and the checked `~/ws_livox` here has no `fastlio_mapping`), so
  `SLAM_BACKEND=fastlio2` exits 2 with the checked paths and build instructions
  instead of starting a half-working stack.
- Not run live: no FAST-LIO2 binary or sensor was available in this environment;
  the launch path is the already-documented `mid360_slam_web.launch`, only the
  workspace sourcing/selection is new.

---

# 2026-12-04 (Nano) — actual workspace, message package, venv and OpenBLAS

The `~/ws_livox` assumption above was wrong for this Nano. `~/ws_livox` only
contains `livox_ros_driver2`; the working FAST-LIO2 build is
`~/mx_ws/devel/lib/fast_lio/fastlio_mapping` (ARM aarch64), built from
`~/mx_ws/src/FAST_LIO` and patched to use `livox_ros_driver2/CustomMsg`.
The repo converter was publishing `livox_ros_driver/CustomMsg`, so even after
finding the binary FAST-LIO2 would not receive its input. Two more issues only
appeared with the documented workflow (`source ~/venvs/mx/bin/activate` and then
`start_all.sh`): the venv's Python 3 hijacked the ROS Python-2 node shebangs,
and the webapp's OpenBLAS build died with `SIGILL` unless
`OPENBLAS_CORETYPE=ARMV8` was set.

## What changed

- `scripts/fastlio2_ws.sh`
  - Candidate order is now explicit `FASTLIO_WS`, `LIVOX_WS`,
    `<repo>/slam_ws`, `~/mx_ws`, `~/ws_livox`.
  - New `fastlio2_msg_package` helper: reads the selected binary (falling back
    to its `FAST_LIO/package.xml`/`CMakeLists.txt`) and reports
    `livox_ros_driver2` or `livox_ros_driver`.
- `scripts/start_slam.sh`
  - Detects the message package for the selected workspace and passes
    `custom_msg_pkg:=...` to the launch.
  - Sets `OPENBLAS_CORETYPE=ARMV8` on `aarch64`/`arm64` (harmless elsewhere) so
    Python nodes do not hit OpenBLAS `SIGILL` on the Nano.
- `scripts/start_all.sh` — the same ARM-only OpenBLAS default, so the webapp
  starts correctly even when launched from a non-interactive shell.
- `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch` — new
  `custom_msg_pkg` argument (default `livox_ros_driver`), forwarded to the
  converter.
- `slam_ws/src/lidar_slam_bridge/scripts/livox_pc2_to_custom.py` — imports
  either `livox_ros_driver.msg` or `livox_ros_driver2.msg` at runtime based on
  `~custom_msg_pkg`; publishes the exact type the selected FAST-LIO2 binary
  subscribes to.
- All ROS Melodic Python-2 scripts now use `#!/usr/bin/env python2` instead of
  `#!/usr/bin/env python`:
  `ros_pkg/lidar_web_bridge/scripts/ros_bridge.py`,
  `slam_ws/src/lidar_slam_bridge/scripts/lidar_odometry.py`,
  `livox_pc2_to_custom.py`, `slam_web_bridge.py`,
  `tools/odometry_eval.py`, `tools/stitch_clips.py`.
  An activated Python 3 venv can no longer make `rosrun`/`roslaunch` start these
  nodes under the wrong interpreter.
- `README.md`/`fastlio2_guide.md` — workspace order, message-package selection,
  manual launch argument, and troubleshooting rows for the venv/OpenBLAS/message
  failures.

## Verified on the Nano

- Resolver selects `/home/nvidia/mx_ws` and reports
  `livox_ros_driver2` (`slam_ws` has no FAST-LIO2 binary; `~/ws_livox` has only
  the driver).
- Controlled bag test (10 s Mid-360 clip, temporary roscore, bag, FAST-LIO2,
  exporter): `/livox/lidar_custom` is `livox_ros_driver2/CustomMsg`,
  `/Odometry` and `/cloud_registered` are published, exporter voxel/trajectory
  counters rise, logs show `IMU Initial Done`, no import/crash errors.
- Full user-path test with the venv active and `start_all.sh`:
  `/api/status` reached `slam.status=mapping`, `slam.connected=true`,
  `map.points=4297`, `map.tiles=8`, `map.trajectory=3`, pose age ~0.13 s.
- All temporary processes stopped; ports 5000/8765/8766/11311 free; temporary
  test scripts/logs removed.

## Commands

```bash
source ~/venvs/mx/bin/activate
cd ~/sayooj/LiDARdashboard

# whole dashboard + FAST-LIO2
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --file ~/sayooj/sensor_recording/2026-11-27/

# only the SLAM half, if the webapp is already running
SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh

# force a workspace if needed
FASTLIO_WS=$HOME/mx_ws SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh
```

## Rollback

The pre-fix copies of the touched files are in `~/fastlio2_fix_backup/` on the
Nano. The repo changes are uncommitted, so `git diff` shows exactly what changed.

The backup directory contains `fastlio2_ws.sh`, `start_slam.sh`, `start_all.sh`,
`mid360_slam_web.launch`, `livox_pc2_to_custom.py` (plus the generated
`livox_pc2_to_custom.py.new`), `lidar_odometry.py`, `slam_web_bridge.py`,
`ros_bridge.py`, `odometry_eval.py` and `stitch_clips.py`. To roll a file back,
copy it over the repo path and rebuild/restart nothing else — these are scripts,
launch files and docs, not compiled binaries.

## Environment and evidence (verified 2026-12-04)

```
host        Ubuntu 18.04.6 LTS, aarch64
ros         melodic
python2     Python 2.7.17 (/usr/bin/python2)
venv        source ~/venvs/mx/bin/activate
            (under it: python = 3.6, python2 = /usr/bin/python2)
repo        /home/nvidia/sayooj/LiDARdashboard
workspace   /home/nvidia/mx_ws
msg package livox_ros_driver2
```

Resolver output on the Nano:

```bash
$ source scripts/fastlio2_ws.sh
$ ws="$(fastlio2_find_workspace "$PWD")"; echo "$ws"
/home/nvidia/mx_ws
$ echo "$(fastlio2_msg_package "$ws")"
livox_ros_driver2
```

FAST-LIO2 binary identity:

```
$ file /home/nvidia/mx_ws/devel/lib/fast_lio/fastlio_mapping
ELF 64-bit LSB shared object, ARM aarch64, version 1 (GNU/Linux),
dynamically linked, interpreter /lib/ld-linux-aarch64.so.1,
for GNU/Linux 3.7.0, BuildID[sha1]=f39bef912d728f430b95a87089843aab473e6ea6,
with debug_info, not stripped
```

SHA-256 of the touched files, identical in the repo working tree and on the
Nano (`/home/nvidia/sayooj/LiDARdashboard`) after the final sync:

```
78944cde5febfad09133dcfca709a2c5cb3968d9720f502111c058674db89f23  scripts/fastlio2_ws.sh
842bae7c7b389fba9a799c6be6508ee097949029ab48b045353dd0b6e6872966  scripts/start_slam.sh
577cb80f4eeed162c9c21c5719c9f0d58723cdacdcc96a7abdb1774b72500458  scripts/start_all.sh
8b176452e84593f46cc04520e68357b47885345a3121f60d26f138361c1f2e54  slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch
a87b922e67254e8ead0cd9b8f69202eace0ae126a34996b28e8e712309c95b4b  slam_ws/src/lidar_slam_bridge/scripts/livox_pc2_to_custom.py
333e3c0845c91d4452601a67a9f7ada339f8ef23f1f435f5cb535685d99fb073  slam_ws/src/lidar_slam_bridge/scripts/lidar_odometry.py
e0400c1d5605ba6fa46c91ea5e2c3b651747f7a9ac613ee2095c9ee4522d9862  slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py
d26c57a94347985b6644673c2c8502ad00003bd2ecd7a10b9b0210e4d1abf7e4  ros_pkg/lidar_web_bridge/scripts/ros_bridge.py
6d81ea21def4e249beab9296ac1cafaf65ef8812d72c5c2bc02b8574335ac612  tools/odometry_eval.py
ef93af0b9cf8060fc54f25095a3b28a4783c457d01912e2865a0161f57712093  tools/stitch_clips.py
32ad14b3317a8cb008f3aaaa03873e2e67e9bf2a30e180c5175bd49b6e92be5f  README.md
326728044a5d11d9e49537f188d660ea550cf4dfe17230ed961b6b78f4cdf9bd  fastlio2_guide.md
```

(The `context.md` hash changes whenever this section is edited; it is a doc, so
it is not part of the runtime fix.)

## Notes / constraints honoured

- No packages were installed on the Nano; only existing workspaces, the venv and
  environment variables were used.
- No OS or boot configuration was changed; all edits are inside the repo plus
  the `~/fastlio2_fix_backup/` copies.
- No services or ROS nodes were left running: ports 5000/8765/8766/11311 were
  confirmed free and temporary test scripts/logs were removed.
- Changes remain uncommitted in both the local repo and the Nano repo, so
  `git diff` / `git status` is the authoritative list of what the fix touched.

---

# 2026-12-07 — `--live` direct MID-360S mode, and why it first produced no frames

## Goal

Add `./scripts/start_all.sh --live` so the dashboard consumes the LiDAR/IMU
directly from the Livox MID-360S instead of replaying a `.bag`. The sensor moved
to a new address (`10.77.77.193`); the host laptop uses `10.77.77.5/24` on the
dedicated Ethernet port (`enp0s31f6`). Existing bag/folder playback must keep
working unchanged.

## What `--live` does

- `scripts/start_all.sh --live` starts the normal stack (Flask, roscore, DEM,
  SLAM, bridge) and additionally launches
  `scripts/start_live.sh` before the bridge/SLAM.
- A bare `./scripts/start_all.sh` still means "a driver is already running";
  `--live` explicitly starts the Livox driver.
- `scripts/start_live.sh`:
  1. auto-detects the Ethernet interface (fallback `enp0s31f6`);
  2. brings it up and assigns `LIVOX_HOST_CIDR` (`10.77.77.5/24`);
  3. writes a runtime config for `LIVOX_IP` (`10.77.77.193`) from
     `ros_pkg/lidar_web_bridge/config/livox_MID360s_live.json`;
  4. launches `ros_pkg/lidar_web_bridge/launch/livox_mid360s_live.launch`
     with `xfer_format=0`, so the driver publishes
     `sensor_msgs/PointCloud2` on `/livox/lidar` and `sensor_msgs/Imu` on
     `/livox/imu`, with no RViz.
- Defaults can be overridden with `LIVOX_IP`, `LIVOX_HOST_IP`,
  `LIVOX_HOST_CIDR`, `LIVOX_IFACE`, `LIVOX_SETUP_NET`, `LIVOX_START_DRIVER`,
  `LIVOX_CONFIG_TEMPLATE`, `LIVOX_WS_SETUP`, `LIVOX_LAUNCH`,
  `LIVOX_NM_UNMANAGE`, `LIVOX_READY_TIMEOUT` and `LIVOX_READY_CHECK`.
- `scripts/start_all.sh` kill logic is now recursive (`kill_tree`): roslaunch's
  child nodes were being orphaned on Ctrl-C and holding sockets/ROS names.
- The external driver config
  `~/ws_livox/src/livox_ros_driver2/config/MID360s_config.json` was updated to
  `host 10.77.77.5` / `lidar 10.77.77.193`; the old file is backed up beside it
  as `MID360s_config.json.bak-20261207`. `recording_scripts/record_sensors.sh`
  defaults were updated to the same addresses.
- New/changed files:
  - `scripts/start_live.sh` (new)
  - `ros_pkg/lidar_web_bridge/launch/livox_mid360s_live.launch` (new)
  - `ros_pkg/lidar_web_bridge/config/livox_MID360s_live.json` (new template with
    `__HOST_IP__` / `__LIDAR_IP__`)
  - `scripts/start_all.sh`, `README.md`, `recording_scripts/record_sensors.sh`,
    `ros_pkg/lidar_web_bridge/CMakeLists.txt`

## Incident: driver initialized but no `/livox/lidar` or `/livox/imu`

Symptom from a real `sudo ./scripts/start_all.sh --live` run: network setup and
ping to `10.77.77.193` succeeded, the driver printed
`Init livox lidars succ.` / `Init lds lidar successfully!`, but no topics
appeared and it logged every second:

```
[2026-12-07 16:07:59.791] [console] [info] Detection lidars failed, Send to lidar failed. [device_manager.cpp] [Detection] [447]
```

The dashboard and SLAM therefore ran correctly against topics that never
existed (`frames=0`, `map_voxels=0`).

### Investigation

- The error comes from `Livox-SDK2/sdk_core/device_manager.cpp:Detection()`:
  the SDK sends its discovery request with
  `sendto(detection_socket_, ..., 255.255.255.255:56000)`. `byte_send < 0` is
  the only condition that logs it, i.e. the **send itself failed**, it is not
  "LiDAR did not answer".
- `sendto` to `255.255.255.255` returns `ENETUNREACH` when the source interface
  has lost its address or is down (reproduced in a network namespace: removing
  the host address makes the same broadcast send fail with errno 101). It is
  not an `SO_BROADCAST` problem; the SDK sets that correctly.
- `ufw` is disabled (`/etc/ufw/ufw.conf` `ENABLED=no`), so a firewall was not
  the cause.
- The SDK config was not the cause either: the `lidar_configs` array is parsed
  by the ROS driver for extrinsics/`pcl_data_type` only. The SDK reads the
  `Mid360s` object and discovers the sensor by broadcast; official MID-360S
  configs (driver and SDK samples) have exactly the same shape as ours. Adding
  `lidar_ip` does not remove the need for detection.
- `journalctl -u NetworkManager` for the run showed the real cause:

  ```
  16:07:13  carrier connected; auto-activating 'Wired connection 1' (DHCP)
  16:07:53  DHCPDISCOVER ... interval 14        <- ping still worked
  16:07:59  dhcp4 request timed out
  16:07:59  state change: ip-config -> failed (ip-config-unavailable)
  16:07:59  state change: failed -> disconnected; auto-activating again
  ```

  NetworkManager manages `enp0s31f6` with a default DHCP profile. When its DHCP
  transaction timed out (45 s), NM moved the interface through `failed` and
  re-activation, which flushed the manually added `10.77.77.5/24`. The driver
  started its discovery at the same instant (`16:07:59.791`) and its broadcast
  send failed with `ENETUNREACH`; NM then repeated the DHCP cycle every 45 s.
  So the address was present during the ping and gone when the driver needed
  it.

### Fix (committed as `bb1a39b`, "live part working")

`scripts/start_live.sh` no longer lets NetworkManager reconfigure the sensor
port:

- Before configuring the interface it runs
  `nmcli device set <iface> managed no` (unless `LIVOX_NM_UNMANAGE=0`), so NM
  cannot deactivate the link or flush the static address.
- Uses `ip addr replace` instead of `ip addr add`, then re-checks one second
  later that the address is still present and aborts with a clear message if
  it vanished.
- Pings with `-I <iface>` so the check cannot silently go out over Wi-Fi.
- Reproduces the SDK's discovery broadcast in a small Python check and reports
  the real errno (`ENETUNREACH`, etc.) before the driver starts, instead of
  discovering it from a late driver log line.
- After `roslaunch`, a background readiness check waits
  `LIVOX_READY_TIMEOUT` (25 s) and reports whether `/livox/lidar` is actually
  publishing a frame. If not, it prints `ip addr`, `ip route get`, `ip neigh`,
  and a ping on the interface, plus the usual causes (power/cable, another
  Livox Viewer/SDK/driver, NM removing the address). `LIVOX_READY_CHECK=0`
  disables it.
- `start_all.sh` and `README.md` document the new environment variables and
  the NetworkManager restore command.

NM management is not restored automatically (the script `exec`s roslaunch); the
interface stays unmanaged so a restart of the live stack is not raced by DHCP.
Restore normal wired behaviour with:

```bash
sudo nmcli device set enp0s31f6 managed yes
```

## Commands

```bash
# start the driver and the whole dashboard from the physical sensor
sudo ./scripts/start_all.sh --live

# driver only (same network/config logic)
./scripts/start_live.sh
./scripts/start_live.sh --dry-run
./scripts/start_live.sh --no-net          # interface already configured

# explicit addresses / interface
LIVOX_IP=10.77.77.193 LIVOX_HOST_IP=10.77.77.5 LIVOX_IFACE=enp0s31f6 \
  ./scripts/start_all.sh --live

# leave NetworkManager alone (only if it is not managing the sensor port)
LIVOX_NM_UNMANAGE=0 ./scripts/start_all.sh --live
```

Expected successful live startup includes:

```
[live] NetworkManager no longer manages enp0s31f6
[live] enp0s31f6 configured with 10.77.77.5/24
[live] LiDAR reachable at 10.77.77.193
[live] discovery broadcast from 10.77.77.5 works
[live] launching livox_mid360s_live.launch ...
[live] /livox/lidar is publishing frames
```

## Verification performed

- `bash -n` clean on `start_all.sh` and `start_live.sh`; `--dry-run` resolves
  the expected interface, addresses, config, launch and topics.
- The network block was exercised end to end in an isolated network namespace
  (`unshare -rn`, dummy `enp0s31f6`), including the address-persistence check
  and the broadcast self-test.
- The discovery-broadcast Python check succeeds on a working host address and
  fails with the expected errno when the address is absent.
- The original driver launch (before the NM fix) was observed to initialize the
  SDK correctly and then log the detection `sendto` failure; the journal
  correlation above is from the user's actual run.
- Not verified in this environment: a full run against the physical sensor
  (it was disconnected during development). The readiness report now makes that
  run self-diagnosing.

## If live mode still shows no frames

1. Check the readiness output: does it say `/livox/lidar` is publishing?
2. `ip -br addr show enp0s31f6` must show `10.77.77.5/24` while the stack runs;
   `ip route get 10.77.77.193` must use `enp0s31f6`.
3. `ip neigh show dev enp0s31f6` and `ping -I enp0s31f6 10.77.77.193` must work.
4. Make sure no Livox Viewer, `livox_lidar_quick_start`, or a second driver is
   already connected to the sensor; only one client should own it.
5. Re-check `journalctl -u NetworkManager` for `enp0s31f6` address/DHCP changes.
6. `rostopic hz /livox/lidar` in a second sourced terminal distinguishes
   "topic registered but silent" from "topic missing".

## Current state

- Live mode, the NetworkManager fix and the readiness diagnostics are committed
  in `bb1a39b` ("live part working").
- Bag and folder playback are untouched: `./scripts/start_all.sh`,
  `--bag`, `--file` and `--follow` behave as documented above.
- The LiDAR address is `10.77.77.193`; host address `10.77.77.5/24`; interface
  `enp0s31f6`.

---

# 2026-12-08 — four offline diagnostics on the corrected map

Analysis only. No repository code, FAST-LIO2 config, DEM parameter or dataset
was modified or committed. The answer file is `claude_answers.md` §11; plots and
JSON are in `~/lidar_dem_diagnostics/`.

## Inputs and how the trajectory was recovered

- `/tmp/bag_map_fixed.pcd`: 138,305-point FAST-LIO2 global map (2,213,074 B)
  from the corrected live bag run. The file was present when the map-level pass
  ran; `/tmp` was later cleared. Map statistics are from the cached artefacts
  produced from that exact file, and the ground set/trajectory were re-read and
  re-analysed for this report.
- `~/lidar_dem_bag_fixed_offline/ground_points.pcd`: 20,391 classified ground
  points.
- `~/pdal_dem/fastlio_ws/src/FAST_LIO/Log/mat_pre.txt`: 214 FAST-LIO2 state
  rows from the same bag run. Columns (confirmed in `laserMapping.cpp:939`):
  time, Euler(3), position(3), extrinsic Euler(3), `T_L_I`(3), velocity(3),
  gyro bias(3), accel bias(3), gravity(3). First row is at the origin, last
  row ends at `(23.547, -5.984, 6.486)`, matching the live end pose. This is
  how the real trajectory was obtained without re-running FAST-LIO2.
- IMU: 9,055 samples at 200 Hz over 45.27 s from `/mid360/livox/imu` in
  `OutdoorRoad_cut1.bag`.

## Results

### Corridor (±30 m)

Trajectory: 214 poses, 48.45 m XY, 50.70 m 3D, XY extent 24.9 x 14.3 m, z
-0.630..+6.486 m (climb 0.135 m/m, 7.7 deg).

| set | n | min | median | max | std |
| --- | ---: | ---: | ---: | ---: | ---: |
| map all | 138,305 | -34.858 | 0.885 | 82.343 | 5.498 |
| map corridor | 133,484 | -34.858 | 0.776 | 37.007 | 4.465 |
| map outside | 4,821 | -25.690 | 17.902 | 82.343 | 12.567 |
| ground all | 20,391 | -14.633 | -0.126 | 42.190 | 4.882 |
| ground corridor | 19,795 | -12.843 | -0.232 | 16.957 | 4.462 |
| ground outside | 596 | -14.633 | 2.681 | 42.190 | 11.257 |

Corridor holds 96.5 % of map points and 97.1 % of ground points. Outside spread
is 2.5x larger but only 3.5 % of data. 30 m restriction removes the +82 m map
and +42 m ground outliers but leaves a 29.8 m ground range and a 72 m map range.

Tiles (20 m, ground median): all ground 32 tiles, 43 pairs, median 3.17 m,
p90 9.34 m, max 26.80 m, 83.7 % >1 m; corridor 17 tiles, 25 pairs, median
2.56 m, p90 6.65 m, max 9.87 m. **Caveat found in this pass:** the tile-median
metric is inflated by real slope. Local 1 m strips either side of a tile
boundary give median 0.37 m, p90 0.97 m, p99 3.49 m, max 3.83 m (47 strips,
11 % >1 m). So hard seams exist but are not the main cause of the spread.

Sparse tiles: 15/32 all-ground tiles <20 points, 2 <5; corridor 4/17 <20.
Almost all very sparse tiles are 25-80 m from the path. Worst: (0,4) 1 pt
z=-12.54 at 74.6 m; (2,-1) 3 pts z=8.27; (2,-2) 5 pts z=10.38; (1,-3) 6 pts;
(2,0) 8 pts; (4,-1) 11 pts z=31.18 at 61.5 m; (5,-1) 11 pts z=36.54 at
77.8 m; (4,-2) 34 pts z=30.49, max 42.19 at 59 m. Median near-path tile has
532 ground points, so sparsity is non-uniform, not global.

### Gravity / frame

- The Livox driver publishes acceleration in **g** (`lidar_imu_data_queue.h`
  says `Unit:g`; `lddc.cpp` copies it into `sensor_msgs/Imu.linear_acceleration`
  unchanged). Whole-bag mean `(0.032, 0.001, 1.011)` has norm 1.012 (1 g), but
  this moving average is not gravity and was not used as such.
- FAST-LIO2 `MAX_INI_COUNT = 10`, so gravity is initialized from only the first
  ~10-20 IMU samples. That window is highly dynamic: first 10 samples mean
  `(-0.368, +0.498, +1.437)` g, norm 1.565, tilt 23.3 deg, mean gyro
  1.47 rad/s, |a| up to 5.7 g; first 20 samples mean `(-0.112, -0.133, +1.254)`
  g, norm 1.266, tilt 7.9 deg, mean gyro 1.48 rad/s, |a| 1.39-6.25 g.
- FAST-LIO2 normalizes accel with `9.81 / mean_acc.norm()`. With the dynamic
  startup norm 1.27-1.56 this is 6.3-7.8 m/s² per g instead of 9.81
  (21-36 % low). Gravity magnitude is still 9.81, so propagation is
  inconsistent from scan 1.
- `mat_pre` gravity: first `(0.488,-0.630,-9.777)` (4.66 deg from -z), mean
  `(2.077,-1.023,-9.482)` (13.72 deg), last `(3.059,-1.447,-9.207)`
  (20.18 deg); drift 2.76 m/s² / 16.2 deg.
- FAST-LIO2 initializes `rot=I` (the gravity-alignment rotation is commented
  out), so the map frame is the initial IMU/body frame, not gravity-aligned by
  construction.
- Extrinsic `T=[-0.011,-0.02329,0.04412]` m, `R=I` (`mid360_web.yaml`),
  consistent with the Mid-360 manual; 1-4 cm translation cannot cause a 21 deg
  tilt.
- Robust plane fits: all ground / corridor / within 10 m / within 5 m /
  15 m+dz<2 m / 1 m cell minima all give **20.8-21.8 deg from map z** and
  **7.3-8.2 deg from perpendicular to the filter's mean gravity**, residual
  std 0.04-0.32 m. Local 5 m fits give 15.0-23.2 deg from map z, 2.7-9.9 deg
  from gravity.
- Interpretation: map z is not gravity-aligned. Rotating map z to the fitted
  ground normal needs ~21 deg; to the filter's mean gravity ~13.7 deg; residual
  ground-vs-gravity ~7-8 deg. Do not apply a hand-tuned rotation; fix/validate
  the IMU startup and units first.

### Density (occupied 1 m x 1 m cells, not bbox average)

| set | cells | min | p25 | median | mean | p75 | max | <5 | <10 | <20 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| map all | 4,501 | 1 | 3 | 10 | 30.73 | 26 | 984 | 1,543 | 2,226 | 3,038 |
| map corridor | 3,509 | 1 | 5 | 14 | 38.04 | 34 | 984 | 835 | 1,358 | 2,092 |
| ground corridor | 1,889 | 1 | 2 | 6 | 10.48 | 13 | 188 | 814 | 1,183 | 1,647 |
| ground all | 2,136 | 1 | 2 | 5 | 9.55 | 12 | 188 | 1,029 | 1,422 | 1,893 |

Corridor ground: 43 % <5, 63 % <10, 87 % <20 points per occupied cell. The
dense core has 50-984 points/cell and the median near-path 20 m tile has 532
points, so it is non-uniform under-sampling rather than empty data. The old
0.004 points/m² bbox average was misleading.

### Z vs trajectory distance

Ground z vs distance: r=0.803, slope +0.223 m/m, +10.79 m over 48.45 m; the
trajectory itself only climbs 6.49 m. Ground relative to trajectory at nearest
pose: median -2.10 m, p01/p99 -8.29/+4.44 m, min/max -12.80/+10.47 m, std
2.94 m; 51.9 % >2 m below, 11.8 % >2 m above, 17.7 % |dz|>5 m. Largest 2 m bin
jumps: **+8.08 m at s=34**, -4.40 m at s=32, +2.76 m at s=18 and s=30, -2.52 m
at s=28. The s~32-34 region has multiple ground layers at the same distance.

Extremes: map high +82.343 at (38.27,48.42), 42.7 m off path; ground high
+42.190 at (97.76,-28.58), 77.6 m off path; map low -34.858 at (8.87,-11.00),
only 10.2 m off path; ground low -14.633 at (-30.10,-5.23), 30.5 m off path.
The 117.2 m extent is `(-34.858..+82.343)`; map p01-p99 is only 27.8 m, and the
+82 m point is outside 30 m. So 117 m is outlier-driven, not terrain relief, but
the outliers are a genuine mapping problem. Root cause is primarily the SLAM
map (ghost clusters, near-path -34.9 m outlier, tilted/distorted surface,
gravity/IMU startup), amplified by DEM classification (far clusters labelled
ground, multiple layers, unstable SMRF minimum on sparse cells) and by
non-uniform density.

## Artefacts

`~/lidar_dem_diagnostics/`: `diagnostics.json`, `p1_corridor.png`,
`p1_tiles.png`, `p2_imu_init.png`, `p2_plane.png`, `p5_plane_robust.png`,
`p3_density_hist.png`, `p3_density_map.png`, `p4_z_vs_distance.png`,
`p6_height_profile.png`. Temporary read-only analysis scripts are in `/tmp`
(`imu_diag.py`, `diag_extra.py`, `tiles_all.py`, `tiles_corridor.py`,
`density_seams.py`, `local_planes.py`). No repo code or data was changed.


---

# 2026-12-08 — single-bag recording, `--lidar` mode, and live-mode LiDAR IP

## New LiDAR IP (verified, not assumed)

The live pipeline moved the Livox MID-360S to `10.77.77.193`, with the host
laptop at `10.77.77.5/24` on the dedicated Ethernet port `enp0s31f6`. This is
the same pair used by `scripts/start_live.sh`,
`ros_pkg/lidar_web_bridge/config/livox_MID360s_live.json`,
`~/ws_livox/src/livox_ros_driver2/config/MID360s_config.json`, and
`new_ip.md`. The old `192.168.1.193` / `192.168.1.50/24` pair is gone from the
recording defaults.

`recording_scripts/record_sensors.sh` therefore defaults to:

| item          | value                                  |
|---------------|----------------------------------------|
| LiDAR IP      | `10.77.77.193`                         |
| host IP/CIDR  | `10.77.77.5/24`                        |
| interface     | `enp0s31f6`                            |
| topics        | `/livox/lidar` + `/livox/imu`          |
| driver launch | `lidar_web_bridge/livox_mid360s_live.launch` |

The script writes a runtime config (replacing `__LIDAR_IP__` / `__HOST_IP__`)
from `ros_pkg/lidar_web_bridge/config/livox_MID360s_live.json`, exactly like
`start_live.sh`, so the driver always sees the live-mode addresses.

## `--lidar` semantics

`sudo bash recording_scripts/record_sensors.sh --lidar` records the Livox only:

- starts the MID-360S driver and records **both** `/livox/lidar` and
  `/livox/imu` (FAST-LIO2 needs LiDAR **and** IMU);
- does not look for `/dev/ttyACM0`, does not start gpsd, does not wait for
  NMEA, and does not record any GPS topic;
- cannot fail because the u-blox receiver is unplugged.

`--lidar` and `--no-gps` are compatible (both mean LiDAR/IMU only);
`--lidar --no-lidar` is rejected as contradictory. GPS-enabled recording is
unchanged: run without `--lidar`/`--no-gps` (u-blox must be present).

## One continuous bag

The old behaviour (`rosbag record --split --duration=10`) is removed. A single
`rosbag record -O <session>/lidar_data/livox_<stamp>.bag /livox/lidar /livox/imu`
runs for the whole session, so:

- one `.bag` file per recording session, no 10-second segments;
- original ROS message timestamps are preserved;
- there is no seam/dead time at a split boundary;
- Ctrl+C sends SIGINT to rosbag, which finalises `<name>.bag.active` to
  `<name>.bag` before the script exits.

GPS (when enabled) is likewise one continuous `gps_data/gps_<stamp>.txt` per
session, not one file per segment.

## Duration and output directory

- `--duration SEC` (`-d`) is now the **total** session length. `0` or omitting
  it means "record until Ctrl+C".
- Each run gets its own folder, so a folder only ever holds the current
  recording:

```
~/sensor_recording/<YYYY-MM-DD>/recording_<HHMMSS>/
  lidar_data/livox_<YYYYMMDD_HHMMSS>.bag
  gps_data/gps_<YYYYMMDD_HHMMSS>.txt      # GPS mode only
  MID360s_config.json                     # driver runtime config
  recording_<HHMMSS>.csv                  # session manifest
  recording_<HHMMSS>.log
```

- `--output-dir DIR` uses `DIR` as the session folder directly. It refuses a
  non-empty existing folder unless `--force` is given.
- `--dry-run` prints the resolved IPs, topics, duration, output folder and the
  exact `rosbag record` command without touching hardware.

## Commands

```bash
# Livox only (LiDAR + IMU), until Ctrl+C
sudo bash recording_scripts/record_sensors.sh --lidar

# Livox only, exactly 10 minutes
sudo bash recording_scripts/record_sensors.sh --lidar --duration 600

# Livox only into a chosen folder
sudo bash recording_scripts/record_sensors.sh --lidar --output-dir ~/runs/test1

# LiDAR + GPS (existing behaviour)
sudo bash recording_scripts/record_sensors.sh --duration 600

# GPS only
sudo bash recording_scripts/record_sensors.sh --no-lidar

# show the resolved configuration only
sudo bash recording_scripts/record_sensors.sh --lidar --duration 600 --dry-run
```

Replay the recorded session (one continuous run):

```bash
# point at the session folder (or its lidar_data/ subfolder)
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --file \
  ~/sensor_recording/2026-12-08/recording_174501

# or a specific bag file
./scripts/start_all.sh ~/sensor_recording/2026-12-08/recording_174501/lidar_data/livox_20261208_174501.bag
```

Note: because each run is its own `recording_<HHMMSS>/` folder, a bare
`./scripts/start_all.sh --file` cannot guess the session; pass the session
folder explicitly as above.

## Verification in this change

- `bash -n recording_scripts/record_sensors.sh` clean.
- `--lidar --dry-run` resolves LiDAR `10.77.77.193`, host `10.77.77.5/24`,
  topics `/livox/lidar /livox/imu`, no GPS, and shows
  `rosbag record -O .../livox_<stamp>.bag /livox/lidar /livox/imu` with no
  `--split`.
- `--lidar --duration 600 --output-dir /tmp/opencode/rec_test --dry-run`
  resolves a 600 s session and one target bag file.
- `--lidar --no-lidar` and a non-numeric `--duration` are rejected.

### Follow-up: empty-bag test run (`recording_171854`)

A 54 s test recorded a 4 KB bag with zero messages. The log showed ping to
`10.77.77.193` succeeding, then the driver logging
`Detection lidars failed, Send to lidar failed.` the whole time: NetworkManager
had flushed `10.77.77.5/24` after the ping (same failure as the 2026-12-07 live
incident). The recorder now mirrors `start_live.sh`:

- `nmcli device set <iface> managed no` before configuring the port;
- `ip addr replace` (no `flush`/`add`), then re-checks the address after 1 s;
- pings with `-I <iface>` and runs the SDK discovery-broadcast self-test;
- waits for one real message on **each** topic (`rostopic echo -n 1`) and
  aborts instead of starting a bag if the sensor is not publishing.

If a run ends like `recording_171854` again, it is a sensor/network failure,
not a playback problem; delete that session folder and re-record.

FAST-LIO2, its configuration, DEM processing and the rest of the pipeline were
not modified.

---

# 2026-12-08 — FAST-LIO2 loop-closure / pose-graph back end

## Problem

FAST-LIO2 is LiDAR-inertial **odometry**, not a loop-closing SLAM. On a loop
the estimate drifts, and because the dashboard's global map is simply the
accumulation of `/cloud_registered` in that drifting world frame, revisiting a
room produced two offset copies (double walls/corners). The live view stayed
consistent because it only shows the current scan registered into the local
map.

## What was added

A dependency-light back end that leaves FAST-LIO2 and its configuration
untouched:

- `slam_ws/src/lidar_slam_bridge/scripts/loop_closure.py`
  - builds keyframes from the registered scans (world scan transformed back to
    the body frame) every `lc_keyframe_distance` (default 0.8 m) or
    `lc_keyframe_angle`;
  - finds revisited keyframes within `lc_search_radius` (default 4 m) and
    verifies them with point-to-point ICP using the vendored scipy cKDTree;
  - adds verified loop edges to an SE(3) pose graph and optimises it with a
    hand-written Levenberg-Marquardt Gauss-Newton (no g2o/GTSAM dependency);
  - exposes corrected keyframe poses, corrected trajectory and a rebuilt map.
- `slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py`
  - optional `~loop_closure` mode: corrects outgoing poses, stores keyframes,
    and on loop closure resets the map and replays the pose-graph-corrected
    map/trajectory to the web ingest;
  - stats line now reports `keyframes=... loops=...`.
- `webapp/map_ingest.py`
  - honours `MAP_RESET` from the exporter, so a corrected map replaces the
    drifted tiles instead of being appended to them (also re-runs the
    `on_new_session` DEM reset hook).
- `ros_pkg`/launch integration:
  - `mid360_slam_web.launch` gained `loop_closure` (default `true`),
    `lc_keyframe_distance` and `lc_search_radius` args;
  - `scripts/start_slam.sh` gained `LOOP_CLOSURE=1|0` (default `1` for the
    `fastlio2` backend).
- `tests/test_loop_closure.py` — synthetic rectangular-room regression test:
  drifting odometry around a loop must be detected and corrected.

## Behaviour and caveats

- The front end is still FAST-LIO2; its map is corrected only when a loop is
  actually detected and ICP-verified. A single pass through a new area with no
  overlap cannot be corrected by any loop-closure back end.
- Loop closure does **not** prevent drift during the run; it retroactively
  corrects the global map when a revisit is accepted.
- False loops are possible in repetitive geometry. Thresholds are conservative
  (ICP inlier ratio ≥ 0.55, fitness ≤ 0.30, bounded correction), but tune
  `lc_*` if needed.
- After a correction the map is rebuilt from keyframes (not every 10 Hz frame),
  which is slightly sparser than the live incremental map but globally
  consistent.
- The pose graph is small (one node per keyframe) and optimised on the ROS
  callback thread. A loop with hundreds of keyframes can pause cloud handling
  for a few seconds on the Nano.

## Commands

```bash
# normal: FAST-LIO2 + loop closure
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag /path/to/session.bag
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --live

# components
LOOP_CLOSURE=1 SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh

# disable, to compare against the raw FAST-LIO2 map
LOOP_CLOSURE=0 SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh
```

Tune the launch args directly when testing:

```bash
roslaunch lidar_slam_bridge mid360_slam_web.launch \
  loop_closure:=true lc_keyframe_distance:=0.6 lc_search_radius:=5.0
```

Regression test (Python 2, vendored scipy):

```bash
python2 tests/test_loop_closure.py -v
```

## Verification performed

- `python2 -m py_compile` clean for `loop_closure.py` and
  `slam_web_bridge.py`; `python3 -m py_compile` clean for `map_ingest.py`.
- `roslaunch --nodes lidar_slam_bridge mid360_slam_web.launch` resolves the
  three nodes; launch XML valid.
- Synthetic loop test passes: 41 keyframes, loop detected, mean corrected
  translation error ~0.08 m and rotation error ~0.009 rad (vs ~0.5 m and
  ~0.08 rad of injected odometry drift).
- Not verified on hardware here: no sensor/ROS runtime with a real bag. The
  regression test exercises the ICP + pose graph; map replay is exercised only
  by code inspection.

## Detailed architecture

```
FAST-LIO2 front end (unchanged)
  /livox/lidar_custom  ->  laserMapping
                              |  /Odometry          (drifting world pose)
                              |  /cloud_registered   (current scan in world)
                              v
slam_web_bridge.py  (same ROS node as before)
  - optional LoopClosure object
  - world cloud -> body cloud using the current /Odometry pose
  - keyframe store / loop detection / pose graph
  - corrected pose + corrected cloud -> existing tiling code
                              |
                              |  LVM1 tile/pose/trajectory messages
                              v
webapp/map_ingest.py (tcp 127.0.0.1:8766)
  - MAP_TILE_ADD / MAP_POSE / MAP_TRAJECTORY as before
  - MAP_RESET now clears the hub and fires the DEM reset hook
                              |
                              v
webapp/map_hub.py -> /ws/map -> Three.js GLOBAL MAP
```

The important property is that **FAST-LIO2, its config, the Livox driver, the
bridge, the DEM worker and the browser protocol are unchanged**. The only new
work is inside the exporter plus a reset message that the ingest already had
defined.

## Keyframe and loop-detection details

- A keyframe is created when the corrected pose has moved more than
  `lc_keyframe_distance` (default 0.8 m) **or** rotated more than
  `lc_keyframe_angle` (default 0.35 rad) from the previous keyframe.
- The keyframe cloud is the registered scan already in world coordinates,
  transformed back into that keyframe's body frame:
  `p_body = R^T (p_world - t)`, then voxel-downsampled.
- Candidate loops are earlier keyframes at least `lc_min_gap` keyframes back
  (default 8) and within `lc_search_radius` (default 4.0 m).
- Up to three nearest candidates are tried. Each candidate is verified with
  point-to-point ICP, initialised from the current odometry relative pose.
- A loop is accepted only when:
  - ICP inlier ratio at that distance is at least 0.55;
  - mean inlier fitness is at most 0.30 m;
  - the ICP correction is at most 1.2 m / 0.45 rad away from odometry
    (guards against a false match in repetitive geometry).
- Accepted pairs are recorded so the same keyframe pair is not optimised
  repeatedly.

## Pose-graph details

- Each keyframe is a node `T_i` (world <- body, 4x4).
- Odometry edges use the raw FAST-LIO2 relative pose
  `Z_ij = T_i_raw^-1 T_j_raw`.
- Loop edges use the ICP result `Z_ij` (current cloud -> old cloud frame).
- Residual for an edge:
  `e_ij = Log( Z_ij^-1 T_i^-1 T_j )`, six numbers `[translation, rotation]`.
- Translation and rotation residuals are scaled by `1/sigma_t` and
  `1/sigma_r` (`sigma_t = 0.10 m`, `sigma_r = 0.03 rad`); loop edges get
  weight 0.7 versus 1.0 for odometry.
- Node 0 is pinned to its original pose as a gauge prior, so the optimiser
  cannot slide the whole map.
- Jacobians are computed numerically per edge (12 small perturbations per
  edge), not by scipy's global finite differences. Normal equations are solved
  densely for up to 1200 parameters and sparsely above that, with
  Levenberg-Marquardt damping and a backtracking line search.
- Three optimisation rounds are the default; a loop normally takes about
  1-3 s on a laptop-class CPU. On the Nano it can be slower and briefly pauses
  cloud callbacks.
- After optimisation the exporter rebuilds the map from all keyframe clouds
  using the corrected poses, resets the ingest, and replays the corrected
  tiles and trajectory.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `loop_closure` | `true` | enable the back end in the exporter |
| `lc_keyframe_distance` | `0.8` m | distance between keyframes |
| `lc_keyframe_angle` | `0.35` rad | rotation between keyframes |
| `lc_search_radius` | `4.0` m | loop-candidate search radius |
| `lc_min_gap` | `8` | keyframes to skip before a loop is considered |
| `lc_voxel` | `0.2` m | keyframe voxel size |
| `lc_icp_max_corr` | `0.9` m | ICP correspondence gate |
| `lc_max_keyframes` | `1500` | bounded keyframe memory |
| `LOOP_CLOSURE` env | `1` | `start_slam.sh`: on/off switch |

Only `loop_closure`, `lc_keyframe_distance`, `lc_keyframe_angle` and
`lc_search_radius` are exposed as launch arguments today. The others can be set
with `rosparam` or by editing the node parameters.

## Exact files changed

- `slam_ws/src/lidar_slam_bridge/scripts/loop_closure.py` — new back end.
- `slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py` — optional
  integration, corrected pose/cloud path, map reset/replay, stats.
- `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch` — new args and
  parameters.
- `slam_ws/src/lidar_slam_bridge/CMakeLists.txt` — installs
  `loop_closure.py` alongside the other scripts.
- `scripts/start_slam.sh` — `LOOP_CLOSURE=1|0`, passed to the launch.
- `webapp/map_ingest.py` — handle `MAP_RESET` from the exporter.
- `tests/test_loop_closure.py` — new synthetic regression test.
- `README.md` — backend note, commands, known limitations.
- `context.md` — this record.

FAST-LIO2 source/configuration, `recording_scripts/record_sensors.sh`, the DEM
worker and the bridge were not modified for this feature.

## How to verify on the recorded bag

The bag should contain `/livox/lidar` and `/livox/imu`. Play it with FAST-LIO2
and loop closure (on by default):

```bash
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag \
  /home/rajesh/sensor_recording/2026-12-08/recording_172825/lidar_data/livox_20261208_172825.bag
```

In the SLAM log look for:

```
[slam_web_bridge] loop closure enabled (keyframe 0.80 m, search 4.0 m)
[slam_web_bridge] voxels=... tiles=... trajectory=... dropped=... queue=...
                  keyframes=... loops=...
[slam_web_bridge] loop closure applied: keyframes=... loops=...; map rebuilt
```

A loop is only expected if the bag actually revisits a previously mapped area
with overlapping geometry. A single pass through a corridor has nothing to
close.

Disable it for an A/B comparison:

```bash
LOOP_CLOSURE=0 SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag <bag>
```

Unit test:

```bash
python2 tests/test_loop_closure.py -v
```

Expected: one test, loop detected, mean translation error below 0.6 m and mean
rotation error below 0.10 rad.

## Failure modes and tuning

- **No loop found**: the bag never returns near an old keyframe, or the
  search radius is too small for the drift. Increase `lc_search_radius` or
  lower `lc_keyframe_distance`.
- **False loop / warped map**: repetitive or symmetric geometry. Lower
  `lc_search_radius`, raise the ICP inlier ratio threshold (edit
  `loop_closure.py`) or disable with `LOOP_CLOSURE=0`.
- **Slow playback after a loop**: the optimiser runs on the callback thread.
  Reduce `lc_max_keyframes`, reduce `rounds` in `PoseGraph.optimize`, or
  disable loop closure on the Nano.
- **Map becomes sparse after correction**: the rebuilt map uses keyframes, not
  every 10 Hz scan. Lower `lc_keyframe_distance` for denser keyframes.
- **No correction on disjoint areas**: expected; loop closure needs overlap.
  Carry the sensor continuously through a connecting path, or map the areas as
  separate sessions.

## Current status

- Code complete and unit-tested synthetically.
- Not yet exercised against a physical sensor or the user's `recording_172825`
  bag in this environment (no FAST-LIO2 binary in this checkout).
- Changes are uncommitted in the working tree (`git status` shows the files
  listed above plus the new `loop_closure.py` and test).

---

# 2026-12-08 (later) — `SLAM_BACKEND=fastlio2` showed the backend offline

## Symptom

```
SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag \
  /home/rajesh/sensor_recording/2026-12-08/recording_172825/lidar_data/livox_20261208_172825.bag
```

The dashboard started, the live cloud was fine, but the SLAM backend read
**offline** (`slam.status: offline`, `slam.connected: false`, no map/pose).

## Cause

Not the new loop-closure code and not FAST-LIO2 itself. `scripts/start_slam.sh`
exited 2 before launching anything, because `scripts/fastlio2_ws.sh` could not
find a FAST-LIO2 build. Its fixed candidate list was
`<repo>/slam_ws`, `~/mx_ws`, `~/ws_livox`; the real build on this PC is
`~/pdal_dem/fastlio_ws/devel/lib/fast_lio/fastlio_mapping` (x86-64, built
against `livox_ros_driver`). `start_all.sh` did not notice that the SLAM child
had exited, so the only visible result was the dashboard saying "offline".

## Fix

- `scripts/fastlio2_ws.sh` — new `fastlio2_discover_workspaces` helper. After
  the known locations, a shallow `find` (`-maxdepth 6`, pruning `.git`/`.cache`/
  `node_modules`/`snap`) collects every `*/devel/lib/fast_lio/fastlio_mapping`
  under `$HOME` and appends those workspace roots to the candidate list, sorted
  for determinism. `fastlio2_has_build` still requires both the executable and
  `devel/setup.bash`, so an empty or source-only tree is ignored, and
  `FASTLIO_WS` / `LIVOX_WS` still take precedence.
- `scripts/start_all.sh` — after starting SLAM it waits 2 s and, if the child
  already exited, prints
  `[start_all] ERROR: the SLAM process exited during startup, so the dashboard
  will show the SLAM backend as offline.` instead of leaving the reason buried
  in the startup output.
- `README.md` — workspace order updated in the backend table, the
  `SLAM_BACKEND=fastlio2` example and the environment table.

## Verified on this machine

Resolver now returns the real workspace in ~0.06 s:

```
$ source scripts/fastlio2_ws.sh && fastlio2_workspace_candidates "$PWD"
/home/rajesh/rviz_web_app/slam_ws
/home/rajesh/mx_ws
/home/rajesh/ws_livox
/home/rajesh/pdal_dem/fastlio_ws
$ fastlio2_find_workspace "$PWD"
/home/rajesh/pdal_dem/fastlio_ws
```

Full user-path run with no `FASTLIO_WS` override and no tunnel/DEM:

```
SLAM_BACKEND=fastlio2 NO_TUNNEL=1 NO_DEM=1 ./scripts/start_all.sh --bag \
  /home/rajesh/sensor_recording/2026-12-08/recording_172825/lidar_data/livox_20261208_172825.bag
```

- log: `[slam] backend: FAST-LIO2 (workspace: /home/rajesh/pdal_dem/fastlio_ws)`
  and `FAST-LIO2 message package: livox_ros_driver`;
- `/api/status`: `slam.status: mapping`, `slam.connected: true`,
  `slam.meta.backend: fastlio2`, pose age ~0.01 s, map points climbing
  (17k+ points, 9 tiles, 37 trajectory points after ~25 s);
- exporter log: `loop closure enabled (keyframe 0.80 m, search 4.0 m)` and
  `loop closure applied: keyframes=25 loops=45; map rebuilt`, i.e. the
  2026-12-08 loop-closure back end works with this build;
- no `Traceback`/`ERROR` in the run log.

Checks: `bash -n` clean on `fastlio2_ws.sh`, `start_slam.sh`, `start_all.sh`.

## Notes

- The new `[start_all] ERROR` SLAM branch was not reproducible end to end in a
  sandbox (a fake build made `roslaunch` keep running after one node died, so
  the parent was still alive after 2 s); the branch itself is a plain
  `kill -0` check and was only reviewed, not triggered.
- Discovery is shallow and read-only; it never builds anything. If several
  workspaces under `$HOME` contain a build, set `FASTLIO_WS` to choose one
  explicitly.
- `slam_ws/devel/setup.bash` was briefly removed while testing the failure path
  and was restored with `git checkout --`; `git status` is back to only the
  intended changes.

---

# 2026-12-08 (again) — FAST-LIO2 still offline: Python 3 packages on PYTHONPATH

## Symptom

`SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag <bag>` showed the dashboard
and live cloud, but the FAST-LIO2 card stayed **Offline**
(`slam.connected: false`). The resolver itself was fine: it selected
`/home/rajesh/pdal_dem/fastlio_ws` with `livox_ros_driver`.

## Cause

The shell had a Python 3 environment on `PYTHONPATH` (here
`/home/rajesh/.local/lib/python3.6/site-packages`, the same class of problem as
a `~/venvs/mx` activation). ROS Melodic tools are Python 2, so roscore / rosnode
/ roslaunch / rospy imported Python 3 packages and died at parse time:

```
File ".../.local/lib/python3.6/site-packages/rospkg/rospack.py", line 76
  raise InvalidManifest(...) from e
SyntaxError: invalid syntax
```

`/tmp/lidar_roscore.log` contained exactly that traceback. The exporter never
came up, so the dashboard (python3, unaffected) correctly reported the backend
as offline. A clean-shell run of the same command worked, which is why the
earlier workspace-discovery fix did not cover it.

## Fix

- `scripts/ros_py2_env.sh` (new, sourceable): `ros_py2_clean_pythonpath` prints
  `PYTHONPATH` with entries containing `python3` removed;
  `ros_py2_sanitize` exports it.
- Called before ROS is sourced in `start_all.sh`, `start_slam.sh`,
  `start_bridge.sh`, `play_bag.sh` and `start_live.sh`, so roscore, rosbag,
  rospy nodes and roslaunch all see a Python 2-only path. Python 3 still finds
  its own user site / venv normally, so the Flask backend is unaffected.

## Verified

- Before the call: `env PYTHONPATH=<py3 site> ... rosnode list` fails with the
  `yaml`/`rospkg` SyntaxError; `roscore` fails the same way (matches the log).
- After sourcing the helper: the same poisoned shell lists ROS nodes normally.
- Full stack with the poisoned `PYTHONPATH` set explicitly:
  `env PYTHONPATH=/home/rajesh/.local/lib/python3.6/site-packages NO_TUNNEL=1
  NO_DEM=1 NO_BRIDGE=1 SLAM_BACKEND=fastlio2 ./scripts/start_all.sh --bag
  /home/rajesh/sensor_recording/2026-12-08/recording_172825/lidar_data/livox_20261208_172825.bag`
  → `/api/status`: `slam.connected: true`, `status: mapping`, `backend:
  fastlio2`, map points/tiles/trajectory rising.
- `bash -n` clean on the helper and the five scripts.
- Test processes stopped; ports 5000/8765/8766 free. Untracked `.pyc` files
  created by the verification imports were removed.

---

# 2026-12-08 (night) — `recording_204159` loop diagnostic: partial results

Status: **in progress**. Stage 1-5 and the DEM statistics are measured; the
ground-plane/trajectory script was interrupted and the plots + final report are
not written yet. Work continues tomorrow.

## Input (the ONLY bag used)

`/home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag`
(4.8 GB, 967.5 s, one continuous recording). `OutdoorRoad_cut1.bag` was not used.

Output directory (permanent): `~/lidar_dem_diagnostics/loop1/`
- `mat_pre.txt`, `mat_out.txt` — copied from FAST-LIO2 `Log/` immediately after replay
- `bag_map.pcd` — 1,474,701-point map from `/api/map/export.pcd` at bag time ~930 s
- `bag_map_end.pcd` — **truncated** (download died with the stack); do not use
- `dem_live/` — copied live DEM exports (`current.tif`, `dem_meta.json`; the live `ground_points.pcd` is 0 B because teardown interrupted the write)
- `dem_offline/` — offline DEM through the real `DemService` (`current.tif`, `ground_points.pcd` 68,839 pts, `dem_meta.json`)
- `logs/` — `start_all_loop1.log`, `status_timeline.log`, `stage1_bag_imu.json`, `stage78.json`, `stage78_run.log`, analysis scripts (`analysis_lib.py`, `stage456_gravity_traj_plane.py`, `stage78_dem_tiles.py`, `stage9_plots.py`), `api_status_near_end.json`
- `plots/` — **empty so far**

## Stage 1 — recording inspection (verified)

| item | value |
| --- | --- |
| duration | 967.52 s (16:07) |
| start/end | 1796742742.44 / 1796743709.96 |
| topics | `/livox/lidar` 9,675 PointCloud2 (9.99 Hz), `/livox/imu` 193,505 Imu (201.7 Hz) |
| GPS topics | **none** (as intended) |
| IMU gaps > 0.05 s | 0 |
| LiDAR max dt | 0.107 s (no gaps) |
| points/frame | median 19,968 (17,280–22,848) |
| lidar vs imu start | LiDAR starts 0.083 s before the first IMU message |

Recording conditions: stationary at least the first 20 s (gyro never exceeds
0.0144 rad/s in any 0.5 s window 0–20 s); no separate 10 s final-stationary
guarantee was checked yet beyond the return-to-start window. The recording is
**16 minutes**, not a 50–100 m / ~1–2 min loop: path length 255.1 m, XY extent
55.0 × 39.4 m. Treat "walking loop of 50–100 m" as **not matched**.

## Stage 2 — IMU startup (verified)

- first 20 samples: mean acc `(0.01115, 0.00166, 0.99502)` (driver units are
  **g**), |a| = **0.9951 g**, std |a| 0.0158 g; mean gyro
  `(0.00386, -0.00107, -0.00213)` rad/s, max |gyro| **0.01236 rad/s**.
- first 1 s (200 samples): |a| 0.9955 g, max |gyro| 0.01426 rad/s.
- first 10 s (2,000 samples): |a| 0.9952 g, max |gyro| 0.01444 rad/s.
- All 1 s windows 0–20 s: |a| 0.9946–0.9957 g, max gyro ≤ 0.0144 rad/s.
- **PASS** on both startup criteria (|a| 1.00 ± 0.02 g, gyro < 0.05 rad/s).
- FAST-LIO2 source in this checkout: `MAX_INI_COUNT (10)` in
  `slam_ws/src/FAST_LIO/src/IMU_Processing.hpp`; it averages only the IMU
  messages received with the **first LiDAR frame**, sets
  `grav = -mean_acc/|mean_acc| * 9.81`, and scales accel by
  `9.81 / mean_acc.norm()` (line 266). With |a| = 0.995 g the scale is
  **9.86 m/s² per g**, i.e. correct (the old 6.3–7.8 m/s² problem does not
  occur here).

## Stage 3 — replay

Command actually used (isolated master because 11311 is a stale root-owned
`rosmaster` that cannot be killed without sudo, and `~/.ros/log/<root-run>` is
root-owned):

```bash
# one background master on 11312 (roscore wrapper refuses, run rosmaster directly)
python2 /opt/ros/melodic/bin/rosmaster --core -p 11312 -w 3 __log:=.../logs/roslog/ms12/master.log

ROS_MASTER_URI=http://127.0.0.1:11312 \
ROS_LOG_DIR=~/lidar_dem_diagnostics/loop1/logs/roslog \
LOOP_CLOSURE=0 SLAM_BACKEND=fastlio2 NO_TUNNEL=1 \
./scripts/start_all.sh <bag>
```

`LOOP_CLOSURE=0` (existing switch, no file changed) was chosen so the map, DEM
and `mat_pre.txt` all stay in the raw FAST-LIO2 frame; loop closure would
correct the map into a different frame and hide return-to-start drift.
Workspace selected automatically: `/home/rajesh/pdal_dem/fastlio_ws`,
message package `livox_ros_driver`.

Important limitation measured: FAST-LIO2 processed **2,163 states over 964 s
= 2.24 Hz** (median dt 0.200 s, max gap 1.5 s), while the bag has 9,675 scans at
10 Hz. ~78 % of scans were not registered by FAST-LIO2 in real time on this
4-core host. The map/trajectory are therefore decimated; the live cloud
(19,968 pts, 10 fps) is unaffected.

## Stage 4 — gravity from `mat_pre.txt` (2,163 states, 25 columns)

Columns confirmed in `laserMapping.cpp` (time, euler, pos, ext euler, T_L_I,
vel, bg, ba, grav).

| item | value |
| --- | --- |
| first state | t = 0.900 s, g = `(-0.11651, 0.01118, -9.8083)` |
| last state | t = 964.0 s, g = `(-0.16284, -0.08840, -9.80725)` |
| magnitude | 9.80900 → 9.80900 m/s² |
| initial→final angle | **0.642°** (target < 1°) → **PASS** |
| tilt from map −Z | 0.684° initial, 1.082° final |
| first state time vs startup | 0.90 s, inside the stationary window → **PASS** |

## Stage 5 — return to start (10 s averaged windows)

| item | value |
| --- | --- |
| start mean | `(0.0052, -0.0239, -0.0156)` m |
| end mean | `(0.0669, -0.0135, 0.0792)` m |
| ΔX / ΔY / ΔZ | 0.0617 / 0.0104 / 0.0949 m |
| horizontal error | **0.063 m** (target < 1.0) → **PASS** |
| vertical error | **0.095 m** (target < 0.3) → **PASS** |
| 3-D error | **0.114 m** |
| raw last pose − first pose | same order (0.11 m) |

This is a large improvement over `OutdoorRoad_cut1.bag` (which had 6.49 m of z
climb and a ~21° tilted ground). Trajectory z range is only 1.51 m
(−0.750..+0.763), i.e. the walk was essentially level. Path 255.1 m, mean speed
0.26 m/s.

## Stage 7/8 — DEM (offline through the real `DemService`)

Offline input `bag_map.pcd` (1,474,701 pts), same defaults (0.5 m cells, 20 m
tiles, PDAL 1.6.0 SMRF, numpy fallback on failure):

- classified 1,474,578 pts, ground **68,839 (4.67 %)**, 47 tiles, PDAL failures 1
- grid 327 × 358, valid cells 10,682, elevation −26.58 .. +26.25 m
- DEM cells within 10 m of trajectory: 3,919 valid
  - p1 −11.11 m, p50 −1.19 m, p99 +0.014 m
  - spread p99−p1 **11.12 m**, std 1.82 m → **FAIL** the < 0.3 m target
  - min −25.15 m, max +10.86 m (ghost/low clusters dominate the tails)
- stacked ground layers (>0.5 m gap in a 0.5 m cell): **3 / 3,987 cells (0.08 %)**
- ground points within 10 m of trajectory: 38,684; 30.1 pts per occupied 1 m cell
- tile boundaries: 13 tiles with ≥20 ground pts, 17 tile-median pairs
  - tile-median diff: median 0.298 m, p90 0.633 m, max 0.670 m, 0 pairs >1 m
  - local 1 m strip diff (same methodology as the earlier diagnostic):
    median **0.089 m**, p90 0.214 m, max 0.266 m, 0 pairs >1 m
    → local-strip median **PASS** (<0.1 m); tile-median metric inflated by real slope

Live DEM block (`/api/status` at bag ~930 s, preserved in
`logs/api_status_near_end.json`): `status ready`, 150 batches, 32 tiles,
**144,527 ground points**, grid 288 × 282, elevation **−6.15 .. +10.19 m**,
`error: null`, `reset_count: 1`, PDAL 1.6.0. The live ground count is higher
than the offline 68,839 because the live path classifies with a 3×3 halo as
tiles stream; the offline pass classifies each tile once without a halo.

Note: the DEM tails are still dominated by low outliers (min −25 m). Ground
classification is the weak link, not tile seams (local strip median 0.089 m).

## Status: completed 2026-12-09

Stages 4, 5, 6 and 9 were finished the next day; the full 12-item report with
PASS/FAIL per item and the A–J conclusions is in `claude_answers.md` §12. See
the 2026-12-09 section at the end of this file for the final numbers.

---

# 2026-12-09 — loop1 diagnostic finished (12/12 items, plots, report)

Completion of the `recording_204159` diagnostic that was left mid-stage on
2026-12-08. **No project code, config, launch file, FAST-LIO2/DEM parameter or
dataset was modified, built or installed.** Only documentation changed in the
repo (`claude_answers.md` §12 and this file); everything else is generated
artefacts under `~/lidar_dem_diagnostics/loop1/`. The 2026-12-08 replay (isolated
ROS master on port 11312, `LOOP_CLOSURE=0`, workspace
`~/pdal_dem/fastlio_ws`, message package `livox_ros_driver`) is the data
source; it was not re-run.

## Tooling note

The diagnostic helper `logs/analysis_lib.py` had a bug in `robust_plane` (the
subset mask was applied to a full-length array), which is why Stage 4–6 had
aborted the previous night. Fixed in that helper only; Stage 4–6 then ran
(`stage456_run.log`) and produced `stage456.json`.

## Final numbers (all from `logs/*.json`)

Recording (item 1): 967.52 s, 9,675 `/livox/lidar` (9.99 Hz), 193,505
`/livox/imu` (201.7 Hz), no GPS topics, median 19,968 pts/frame
(17,280–22,848), no IMU gap > 0.05 s. Still for the first ~30 s (motion onset
in the 30–40 s window); the **last 10 s are not still** — a 4.96 rad/s gyro spike
sits at t ≈ −5 s, so only the **final ~4.2 s** are static.

IMU init (item 2): first 20 samples mean acc `(0.011, 0.002, 0.995)` g,
|a| 0.9951 g, max gyro 0.0124 rad/s; 1 s and 10 s windows stay within
0.9946–0.9957 g and ≤0.0144 rad/s → **PASS**. FAST-LIO2 `MAX_INI_COUNT (10)`
scales by `9.81/|mean_acc|` = 9.86 m/s²/g here (correct).

Replay / first state (item 3): 2,163 FAST-LIO2 states over 964 s = **2.24 Hz**
(median dt 0.200 s), first state at **0.900 s**, inside the stationary
window → **PASS**; ~78 % of 10 Hz scans were not registered on this 4-core
host.

Gravity (item 4): first `(−0.1165, 0.0112, −9.8083)`, last
`(−0.1628, −0.0884, −9.8073)`; magnitude 9.8090 m/s² at both ends;
initial→final **0.642°**, worst-vs-first 0.808°; tilt from map −Z 0.684° →
1.082° → **PASS**.

Return-to-start (item 5): start mean `(0.0052, −0.0239, −0.0156)`, end mean
`(0.0669, −0.0135, 0.0792)`; Δ 0.0617/0.0104/0.0949 m → horizontal
**0.063 m**, vertical **0.095 m**, 3-D **0.114 m**. Last-4.2 s only:
0.083/0.018/0.085 m. Raw endpoint − first pose = 0.106 m → **PASS**
(targets 1.0 m horizontal, 0.3 m vertical).

Ground plane (item 6): normal `(0.0283, 0.0009, 0.9996)`, 33,891 inliers
(87.6 %), RMS 0.103 m, tilt **1.62°** from map Z, **0.946°** from initial
gravity, 0.806° from mean gravity → **PASS** (gravity-aligned map).
Trajectory (item 7): 255.12 m 3-D / 250.97 m XY, extent 55.0 × 39.4 m,
z range 1.51 m (−0.750..+0.763), mean speed 0.26 m/s — essentially level.
Ground sits median **−1.133 m** below the trajectory (mean −1.103, std 0.622,
p05 −1.379, p95 −0.551); 1.13–1.57 m inferred sensor height.
Ground-z corridor: p01 −2.221, p50 −1.180, p99 +0.116, spread 2.337 m,
std 0.783; detrended spread only 0.439 m.

DEM (item 8): 1,474,701 map points, 1,474,578 classified, ground 68,839
(4.67 %), 47 20 m tiles, **5 PDAL 1.6.0 SIGSEGV fallbacks**, grid 327 × 358,
10,682 valid / 106,384 nodata cells, elevation −26.58..+26.25 m. Corridor
(10 m): 3,919 valid / 6,711 invalid cells (10,630 cells, 2,657.5 m²),
38,684 ground points, 30.1 per occupied 1 m cell (1,286 cells). DEM cells
within 10 m: p01 −11.11, p50 −1.19, p99 +0.014 → **spread 11.12 m (FAIL <
0.3 m)**, std 1.82, min −25.15, max +10.86; 326 cells < −2 m, 108 < −5 m,
48 < −10 m, only 4 > +2 m; p95−p05 1.907 m, IQR 0.904 m. Stacked layers
3/3,987 cells (0.075 %). The failure is low-outlier cells lifted by the
per-cell `np.fmin` aggregation, not an offset (median is −1.19 m).

Tile seams (item 10): 13 tiles with ≥20 ground points, 17 tile-median pairs →
median 0.298, p90 0.633, max 0.670 m, 0 pairs > 1 m. Local 1 m strips (15
pairs) → median **0.089 m**, p90 0.214, max 0.266, 0 > 1 m → **PASS**
(< 0.1 m); the tile-median metric is inflated by real slope.

Live DEM for comparison (`logs/dem_status_block.json`, bag ~930 s): 144,527
ground points, 32 tiles, grid 288 × 282, −6.15..+10.19 m, `error: null`,
`reset_count: 1`, 150 batches, 0 PDAL failures. Higher count than offline
because the live path classifies with a 3×3 halo; the offline pass does not.

Images (item 11): all 10 required PNGs in `plots/`
(`01_dem_preview.png` … `10_gravity_direction.png`), regenerated by
`logs/stage9_plots.py`; the ground histogram and gravity panel were improved
after visual review.

## Verdicts

- **PASS**: stationary startup; IMU init within 1.00 ± 0.02 g and
  < 0.05 rad/s; gravity stable (< 0.81°) and 9.809 m/s²; return-to-start
  ≤ 0.11 m 3-D; gravity-aligned ground plane (0.95°); tile seams negligible.
- **FAIL**: DEM corridor spread 11.12 m p1–p99 against the 0.3 m target,
  driven by ~8 % of cells below −2 m (min −25 m), not tile stitching.
- **Not a FAST-LIO2 defect**: gravity, drift and plane alignment are all good
  on this recording; no front-end change is justified by these numbers.

## Caveats (must travel with the numbers)

- The recording is a 16-min, 255 m walk (55 × 39 m), **not** the intended
  50–100 m loop; only ~4.2 s of true final stillness, so the requested
  final-10 s window includes motion and was reported both ways.
- FAST-LIO2 registered 2.24 Hz here (~78 % of scans skipped); map/trajectory
  are decimated while the live cloud stayed 10 Hz / ~20k pts.
- `bag_map_end.pcd` is truncated and unusable; `bag_map.pcd` covers ~96 % of
  the bag. No survey/GNSS reference exists, so absolute DEM accuracy is
  unverified; sensor height (1.13–1.57 m) is inferred, not measured.
- Offline DEM used 5 PDAL SIGSEGV→numpy fallbacks vs 0 live; prefer the live
  DEM or one global classification pass for future evaluation.

## Artefacts

Report: `/home/rajesh/rviz_web_app/claude_answers.md` §12 (items 1–12,
A–J conclusions, exact commands, confirmed/likely/unverified split).
Data: `~/lidar_dem_diagnostics/loop1/` — `mat_pre.txt` (md5
`dcb09f22faa6680b48e44944a48ebac7`), `bag_map.pcd` (1,474,701 pts),
`dem_offline/` (GeoTIFF + 68,839-pt ground PCD), `dem_live/`, `plots/` (10
PNGs), `logs/` (JSON per stage + analysis scripts + `start_all_loop1.log`).

---

# 2026-12-09 (follow-up) — live DEM, converter, native CustomMsg, loop closure

Second-stage read-only diagnostics on the same recording. **No source, config,
launch file, script, default or dataset was modified, nothing was installed, and
FAST-LIO2 was not rebuilt.** Only this file and `claude_answers.md` changed in
the repo; all new artefacts are under
`~/lidar_dem_diagnostics/loop1/followup/`.

Bag (the only one used):
`/home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag`
(967.5 s, 9,675 `/livox/lidar`, 193,505 `/livox/imu`, no GPS). Baseline is the
preserved 2026-12-08 replay (`LOOP_CLOSURE=0`, isolated master
`127.0.0.1:11312`).

## Reports, plots, logs

`followup/{live_dem_analysis,converter_throughput_analysis,
native_custommsg_architecture,loop_closure_review,followup_diagnostics}.md`,
8 plots (`plots/01…08`), and `followup/logs/` (JSON per investigation,
`pdal_availability.log`, `bag_info.log`, `exact_commands.md`, `f_summary.json`).

## Measured findings

**Live DEM fails the corridor criterion.** `dem_live/current.tif`, 10 m corridor:
p1 −3.432, p50 −1.107, p99 +0.147 → **spread 3.579 m** (target 0.3); 707 of
9,693 valid cells (7.3 %) below −2 m. Offline DEM spread 16.249 m; in-memory
offline grid 11.122 m. The TIF is faithful per cell (offline same 3,911 cells:
grid 10.91 vs TIF 10.87) and only *adds* radius-interpolated cells; observed-only
live cells still give 2.331 m, so the failure is real.

**Low cells are far-field, not a loop seam.** 4,010 cells < −2 m; median 18.33 m
from the trajectory; **0 within 2 m** of start or end (the poses are 0.10 m
apart); largest cluster 3,122 cells at (54.08, 2.88), z min −5.213. Deepest
corridor cells are still near the path: (40.77, 5.76) −6.154 at 2.95 m,
(7.27, −0.24) −5.749 at 1.34 m.

**Offline classifier history corrected.** The offline run had 3 PDAL successes,
**5 SIGSEGV**, then the `pdal_failures < 5` gate
(`webapp/dem_service.py:111`) forced numpy for **39 more tiles** — "5 crashed +
39 forced", not "5 fallback tiles". 96.9 % of live low cells sit in numpy tiles
vs 2.9 % in crashed tiles. The live DEM (0 PDAL failures) still fails, so PDAL
failure is not the live root cause.

**Converter is a hard ceiling and drops scans.** 90 s replay: native 10.00 Hz
(900); converter only 7.06 Hz (637, −29.2 %); with FAST-LIO2 5.57 Hz (504,
−44.0 %). FAST-LIO2 consumes 99.2 % of delivered scans (queue 200,000), so the
loss is in the converter. Cost: 0.21 ms parse + **79.7 ms Python per-point loop**
+ 12.8 ms serialize = 93.2 ms (10.7 Hz ceiling); real `_on_cloud` 105.8 ms.
`queue_size=2` turns the block into loss.

**Native CustomMsg is possible but not a quick win.** `livox_ros_driver2`
supports `xfer_format=1` and publishes `livox_ros_driver2::CustomMsg` on the same
`/livox/lidar` (`src/lddc.cpp:568-593`; upstream MID-360S launch defaults to 1).
Fields are identical to `livox_ros_driver/CustomMsg`, but ROS 1 matches by type
name, so FAST-LIO2 (`~/pdal_dem/fastlio_ws`, built against `livox_ros_driver`)
must be rebuilt, and a CustomMsg→PointCloud2 adapter is required because
`ros_bridge.py` and the recorder need PointCloud2. On this host it would not
raise the rate (FAST-LIO2 is the ~5.5 Hz limit).

**Loop closure: on by default, cheap until it fires.** `loop_closure=true`
(`mid360_slam_web.launch:16`), `LOOP_CLOSURE=1` (`scripts/start_slam.sh:67`).
Controlled 120 s A/B with the exporter attached: 5.347 Hz (off) vs 5.456 Hz
(on) = **+2.0 %**, no loop accepted (`keyframes=38 loops=0`). A correction
rebuilt the map to **40 % of voxels / 30 % of trajectory vertices** and blocks
the cloud callback; two corrections landed 1.3 s apart in the captured run.
Each correction sends `MAP_RESET` → `map_ingest.py:135-141` → `app.py:355` →
`DemService.reset()`, i.e. **the whole DEM is wiped**.

This also corrects the earlier attribution: the 2.24 Hz registered rate in the
`loop1` baseline was **not** loop closure (it was off) but Flask + DEM +
exporter + bridge contention on 4 cores; without them the pipeline runs at
5.35–5.57 Hz.

**Near-path sparsity is not beam geometry.** Ground density is highest near the
path (28.2 pts/occupied 1 m cell at 0–2 m, 33.9 at 6–8 m) and falls with distance
(5.7 at 38–40 m); empty cells rise 4.8 % → 19.7 % (8–10 m) → 58 % (20–22 m) →
84.7 % (38–40 m). The −7° lowest beam touches ground at 9.20–12.79 m for the
inferred 1.13–1.57 m height, which explains a single-scan ring, not the observed
profile.

## Prioritized plan (nothing implemented)

1. **P1** add outlier rejection before the per-cell minimum
   (`webapp/dem_service.py:118-140` has only `filters.smrf`/`filters.range`;
   PDAL 1.6.0 offers `filters.outlier` and `filters.elm`). Validate
   corridor p99 − p1 < 0.3 m with ground points down ≤20 %.
2. **P2** stop the DEM reset on loop correction (`map_ingest.py:135-141`,
   `app.py:355`): re-seed/patch cells instead.
3. **P3** rewrite the converter without the per-point Python loop
   (`livox_pc2_to_custom.py:143-155`); target ≥9.9 Hz with 0 loss.
4. **P4** native CustomMsg via `xfer_format=1` + FAST-LIO2 rebuild + a
   PointCloud2 adapter (10-file list in `native_custommsg_architecture.md` D6).
5. **P5** move pose-graph optimisation off the cloud callback
   (`slam_web_bridge.py:366-380`).
6. **P6** make the offline classifier deterministic (remove/replace the
   `pdal_failures < 5` silent switch).
7. **P7** document that `current.tif` includes radius-interpolated cells.

## Verification done here

* `bash -n` on `scripts/f_loop_closure_ab.sh`; all analysis scripts ran clean
  (`python3`), and every ROS command ran after `ros_py2_sanitize` on master
  11312.
* A/B numbers above are from `logs/f_summary.json`; throughput numbers from
  `logs/c_summary.json`, `c_profile.json`, `c_profile_breakdown.json`.
* PDAL capability probe in `logs/pdal_availability.log`.
* No loop-closure-enabled full-stack run was performed in this session; the
  correction-path numbers come from the preserved
  `logs/roslog/675119fc-.../slam_web_bridge-3.log` of 2026-12-08.
* The live in-memory `DemGrid` was not preserved on 2026-12-08, so only the TIF
  and `dem_meta.json` could be analysed; this is stated in the report.

## Known limits of these results

* Absolute DEM accuracy is unverified (no survey/GNSS).
* The offline 47-tile history is only reproducible for the first 16 tiles and
  the 5 crashing tiles (the replay produced 64 tiles, diverging at index 16).
* No test on the Nano or a second machine.
* `~/pdal_dem/fastlio_ws` is outside this repository; the native-CustomMsg plan
  would change a build that is not tracked here.

---

# 2026-12-09 — DSM-only pipeline, converter/exporter vectorisation, loop closure off

## Scope

DTM (bare-earth) processing is **removed from the live path**. The dashboard now
produces only a **DSM** (Digital Surface Model: highest robust surface per cell,
including roofs/vegetation/terrain). Loop closure is **off by default**. The
LiDAR→CustomMsg converter and the SLAM map exporter were vectorised.

## DSM architecture (webapp/dem_service.py)

No PDAL, no SMRF, no `GroundClassifier`, no `_match_ground`, no halo, no
`pdal_failures` gate, no `ground_points.pcd`. NumPy only.

Per batch (flush at **20,000 points or 2 s**, whichever comes first):

1. **Trajectory corridor** — `TrajectoryCorridor(radius=30 m, cell=5 m)`.
   Consumes `MAP_POSE` (type 3) and `MAP_TRAJECTORY` (type 2) from
   `/internal/map/stream`; each new pose cell adds the radius square to a
   packed-int64 cell set. Point membership is one `searchsorted`.
2. **Voxel noise filter** — `voxel_neighbour_mask(voxel=0.3 m, 3x3x3,
   min_neighbours=3)`: 27 vectorised membership tests against the sorted
   occupied-voxel set.
3. **Robust elevation** — `robust_cell_elevation(rank=3)`: per 0.5 m cell, the
   3rd-highest z **within the batch**; cells with <3 points in the batch are
   skipped.
4. **Incremental grid** — `DemGrid` keeps `values`, `hits`, `previous`,
   `last_batch`. A cell is published after **2 independent batch
   contributions**. `last_batch` makes reprocessing the same batch a no-op.
   The running value is the median of the last three accepted contributions
   (not a max, not the first value). Once confirmed, a new value more than
   `--max-jump` (3 m) from the estimate is rejected as an outlier.
5. **Pit/spike diagnostics** — 5x5 neighbourhood median on the touched window.
   Cells >1 m below the median are counted; only cells with `hits <= 2` are
   masked (a repeatedly observed depression is kept). Cells >2 m above the
   median are counted, never masked.

Publishing is unchanged **LVD1**: `DEM_FULL` when the extent changes, `DEM_PATCH`
rectangles otherwise; `NODATA = -9999`; unconfirmed cells are sent as NaN and
the front end treats both as no-data.

Status/`dem_meta.json` add `"surface": "dsm"` and DSM counters
(`dsm_cells`, `seen_cells`, `batches`, corridor/noise/aggregation diagnostics,
`pit_ratio`, `spike_ratio`, `flush_ms_p95`, `publish_latency_p95_s`). Ground-only
fields (`ground_points`, `tiles_completed`, `pdal_version`) and the
`/api/dem/export/ground.pcd` route are gone.

GeoTIFF (`write_dsm_geotiff`) uses **tifffile** (already installed, 2020.9.3):
Float32, `ModelPixelScale` (33550), `ModelTiepoint` (33922) at the north-west
corner, `GeoKeyDirectory` (34735, projected / PixelIsArea), `GDAL_NODATA`
(42113) = `-9999`, `GDAL_METADATA` (42112) = local-frame citation. Rows are
flipped (TIFF row 0 = north). `read_dsm_geotiff` reads it back for tests.

## Configuration defaults (dem_service.py / start_dem.sh)

| Flag | Default |
| --- | --- |
| `--resolution` | 0.5 m |
| `--flush-interval` | 2.0 s |
| `--batch-points` | 20000 |
| `--corridor-radius` / `--corridor-cell` | 30 m / 5 m |
| `--voxel` / `--min-neighbors` | 0.3 m / 3 |
| `--cell-rank` | 3 |
| `--min-cell-hits` | 2 |
| `--max-jump` | 3.0 m |
| `--pit-depth` / `--spike-height` / `--pit-max-hits` | 1.0 m / 2.0 m / 2 |
| `--export-interval` | 20 s (0 = off) |

## SLAM performance changes

- `scripts/start_slam.sh`: `LOOP_CLOSURE` default **0**.
- `mid360_slam_web.launch`: `loop_closure` default **false** (enable with
  `loop_closure:=true` / `LOOP_CLOSURE=1`).
- `slam_ws/src/FAST_LIO/CMakeLists.txt` (submodule): upstream hardcoded
  `SET(CMAKE_BUILD_TYPE "Debug")`, so `-DCMAKE_BUILD_TYPE=Release` was silently
  ignored. It now respects an explicit value and defaults to **Release**.
  Rebuild: `cd slam_ws && catkin_make -DCMAKE_BUILD_TYPE=Release`.
  The binary used for the measurements below lives in
  `~/pdal_dem/fastlio_ws` and its `CMakeCache.txt` already says
  `CMAKE_BUILD_TYPE:STRING=Release`, `-O3 -DNDEBUG`; FAST_LIO submodule commit
  `7cc4175` plus this local CMake change.
- `livox_pc2_to_custom.py`: numpy scalar indexing replaced by `.tolist()`
  arrays + one `CustomPoint` per point (ROS 1 has no typed message array).
  Field layout, offsets, `timebase`, `offset_time`, ordering and `xfer_format=0`
  are unchanged.
- `slam_voxel.py` (new) + `slam_web_bridge.py`: the per-point `xrange` voxel
  loop is now vectorised (`floor`, packed 21-bit keys, `lexsort`, `unique`
  boundaries); only one set-membership test per unique voxel remains. Voxel
  size, tile size, caps, drop accounting and the LVM1 payload are unchanged.

## Front end

`dem_view.js` renames DEM→DSM, treats the nodata sentinel as NaN (no geometry),
and skips a quad whose corner elevation difference exceeds `maxStep`
(default **1.5 m**, `options.maxStep`). `index.html`/`app.js` labels and the
DSM counters were updated; the Ground PCD link was removed.

## Tests

```bash
python3 -m unittest tests.test_dsm -v     # 20 DSM tests
python2 tests/test_loop_closure.py -v     # pose-graph regression
python3 -m py_compile webapp/*.py tests/test_dsm.py
python2 -m py_compile slam_ws/src/lidar_slam_bridge/scripts/*.py
bash -n scripts/*.sh
```

`tests/test_dem_halo.py` (DTM halo) was replaced by `tests/test_dsm.py`.
`.gitignore` now ignores `*.pyc` and `__pycache__/`.

## Measured results (2026-12-09, this host)

- Converter, 19,968-point scan, Python 2.7: **115.4 → 31.8 ms** (3.6x).
  Python 3 benchmark: 83.6 → 17.8 ms. Live: `/livox/lidar` 10.03 Hz,
  `/livox/lidar_custom` 10.04 Hz, `/Odometry` 10.04 Hz, 0 dropped.
- Full 967.5 s replay of `recording_204159` (Release FAST-LIO2, loop closure
  off, NO_DEM): 9,618 states over 967.1 s = **9.94 Hz** (the earlier run on the
  same bag registered 2.24 Hz). End-to-start 10 s window means: horizontal
  **0.070 m**, 3-D **0.143 m**; gravity change **0.574°**, |g| 9.809 m/s².
  CPU: `fastlio_mapping` ~90 %, converter ~80 %, exporter ~5 %, live bridge
  ~5 %, Flask ~1 %; RAM 2.88/3.73 GB used, 0.70 GB swap. The exporter reached
  its 2,000,000-voxel cap (148 tiles) and then dropped new voxels by design.
- Exporter voxel packing, 19,968 points, Python 2.7: **243.2 → 17.5 ms**
  (13.9x). Python 3: 151.0 → 9.0 ms.
- DSM offline (`loop1/bag_map.pcd`, 1,474,701 points, 74 batches of 20k):
  corridor keeps 97.7 %; noise filter 22,755 → 21,653 occupied cells; 11,299
  published cells (49.7 % of raw, 52.2 % of noise-filtered). Per-batch median
  **26.3 ms**, p95 66.1 ms; publish payload 216 KB; GeoTIFF 218x248 Float32.
- DSM quality on that map: pit ratio 9.08 %, spike ratio 7.89 %, flat-patch
  P1–P99 5.75 m, 114 cells at x>45 m. **Targets not met** — the input map is
  the raw FAST-LIO2 map from the earlier 2.24 Hz run (ghost clusters, tilted
  surface), not a clean loop-closed map. See `claude_answers.md` §14.

## Constraints

- Do not reintroduce PDAL/SMRF into the live DSM path.
- Keep LVD1 byte layout and the `DEM_FULL`/`DEM_PATCH` semantics.
- Keep `xfer_format=0` and the PointCloud2→CustomMsg adapter; native CustomMsg
  would require rebuilding FAST-LIO2 against `livox_ros_driver2` and a
  PointCloud2 adapter for the dashboard/recorder.
- Laptop/Nano parity and hardware setup were not touched.

---

# 2026-12-09 (evening) — WORK IN PROGRESS: DSM/exporter/converter review task

**Status: code complete and unit-tested; the DSM A/B evaluation is half done and
one interpretation question is open. Nothing is committed or pushed.** This
section is the resume point for tomorrow. The "CURRENT IMPLEMENTATION" block at
the top of this file is already updated and is authoritative for the new
defaults.

## What was implemented (all uncommitted, in the working tree)

1. `webapp/dem_service.py` — DSM only, NumPy only (no PDAL/SMRF/ground
   classification):
   - `DemGrid` keeps a rolling window of the last **three** independent
     observations per cell and publishes their **median**
     (`aggregation: "median3"`); `--min-cell-hits` default **1**;
     `--max-jump` default **0 (off)**, and if set it only rejects *downward*
     steps (a roof may rise without limit).
   - `pit_spike_report` is now a **diagnostic only**: `--pit-max-hits` default
     **0 = never mask**. Masking low cells was silently deleting most of the
     real ground once cells are single-observation (it erased 9,495 of 14,237
     cells in the Gate A run). `pit_ratio`/`spike_ratio` are still reported.
   - Flush race fixed (`self.dirty` re-checked inside the lock) — this was the
     intermittent `flush failed: 'NoneType' object is not subscriptable`.
     `traceback.print_exc()` added to `worker_loop`.
   - GeoTIFF: `tifffile` ImportError raises with an install hint; export
     failures are logged and exposed as `dem.geotiff_error` /
     `dem.geotiff_written_at` in `/api/status` and `dem_meta.json`.
2. `slam_ws/.../slam_voxel.py` — `VoxelIndex`: per-tile **sorted int64** key
   arrays, `searchsorted` membership, `np.insert` merge (no re-sort per voxel),
   `remaining()`, `memory_bytes()`, one-shot `capacity_hit`.
   `DEFAULT_MAX_VOXELS = 4,000,000` (~32 MB of keys).
3. `slam_ws/.../slam_web_bridge.py` — uses `VoxelIndex`; logs a one-shot
   `rospy.logwarn` when the capacity is reached (no silent drop); stats line
   reports `keys=..MB capacity=..`.
4. `slam_ws/.../livox_pc2_to_custom.py` — fast path publishes **pre-serialized**
   CustomMsg bytes through `rospy.AnyMsg._buff` (19 B/point, numpy), validated
   against the generated genpy serializer at startup (`_slot_types`), with the
   per-point path as fallback. Advertised type/md5 unchanged
   (`livox_ros_driver/CustomMsg`), `xfer_format=0` unchanged.
5. `webapp/app.py` + `webapp/map_hub.py` — new `/api/map/export.trajectory`
   CSV (x,y,z) so a finished run can be evaluated offline.
6. New tools: `tools/eval_dsm.py` (acceptance evaluation: ground-plane
   violation, trajectory height with canopy separated, ghost cells, coverage,
   per-stage timing, memory, plots, JSON; `--legacy` reproduces the previous
   aggregator), `tools/bench_converter.py`, `tools/bench_voxel.py`.
7. `patches/fast_lio_release.patch` + `patches/README.md` — the FAST-LIO2
   Release-build fix as a trackable patch (upstream `7cc4175`, blob
   `5f91a33`), because `slam_ws/src/FAST_LIO` is not a submodule here.
8. Tests: `tests/test_dsm.py` updated, new `tests/test_slam_voxel.py`,
   `tests/test_eval_dsm.py`, `tests/test_converter.py` (py2 + ROS).
9. `README.md` fully rewritten (DSM-only, architecture, patch, commands, RViz
   `camera_init`, troubleshooting incl. the "tornado", tests/bench/eval,
   limitations). `requirements.txt` pins `tifffile==2020.9.3`.
10. Git housekeeping: 18 tracked `.pyc` removed with `git rm --cached`;
    `.gitignore` rewritten (`*.pyc`, `__pycache__/`, `!vendor/py2/**`).

## Verified today

- `python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm`
  → **44 OK** (later 35 OK after the eval batching change; both green).
- `python2 tests/test_converter.py` → **6/6 OK** (needs
  `source /opt/ros/melodic/setup.bash` and
  `source ~/pdal_dem/fastlio_ws/devel/setup.bash`).
- `py_compile` (py2 + py3), `bash -n` on the scripts, `node --check` on
  `app.js`/`dem_view.js` — clean.
- Benchmarks (laptop, Python 2.7, 19,968-point scan): converter
  **44.8 ms → 0.2 ms** (byte-identical output); voxel insert 2M keys:
  set **+134 MB / 6.39 ms** per scan vs array **+25 MB (15.4 MB keys) /
  4.58 ms**.
- **Gate A with DSM, full 967.5 s bag** (`recording_204159`, isolated master
  11312, `NO_TUNNEL=1 SLAM_BACKEND=fastlio2`, loop closure off):
  9,667 FAST-LIO2 states / 967.0 s = **9.996 Hz**; end-to-start **0.067 m**
  horizontal / **0.139 m** 3-D; gravity change **0.374°**, |g| 9.809; map
  2,022,165 pts / 147 tiles / 0 dropped; DSM 14,382 cells, 289 batches,
  flush p95 89.9 ms, publish latency p95 2.24 s, 0 GeoTIFF errors.
  Artifacts: `/tmp/gateA_dsm/{map.pcd,traj.csv,current.tif,dem_meta.json}`,
  `mat_pre.txt` in `~/pdal_dem/fastlio_ws/src/FAST_LIO/Log/`.
  **Caveat:** the map/trajectory snapshot is at bag ≈840 s of 967 s.
  **Honest note:** that run logged one intermittent
  `dem.error = "flush failed: 'NoneType' object is not subscriptable"`
  (the race now fixed); results are not invalidated but must be reported.
- Re-ran a 218 s bag after the race fix (`/tmp/smoke2`): `dem.error: null`,
  `geotiff_error: null`, **0** "flush failed", DSM 4,093 cells / 70 batches,
  flush p95 79.7 ms. CPU (lifetime avg): fastlio 73.9 % (max 97.4, RSS 235 MB),
  flask 20.6 %, exporter 4.1 %, dem 3.3 %, converter 2.9 %, rosbag 0.2 %.
- Diagnostic probes (one-off scripts in `/tmp`, not part of the repo):
  `/cloud_registered` really is the current scan (nearest raw point p50
  0.09 m, p90 0.81 m at pose ≈ 0), and the converter's serialized CustomMsg
  has the same point count as the raw cloud (+1 origin point). So the
  exporter/converter do **not** corrupt geometry.

## DSM A/B on the Gate A map (same input, same trajectory)

`python3 tools/eval_dsm.py /tmp/gateA_dsm/map.pcd --trajectory
/tmp/gateA_dsm/traj.csv --label corrected --out ~/lidar_dem_diagnostics/gateA_dsm`
and the same with `--legacy --min-cell-hits 2 --max-jump 3.0 --label previous`.

| metric | corrected (median3, min_hits 1, no jump gate) | previous (legacy, min_hits 2, max_jump 3) |
| --- | --- | --- |
| valid cells | 21,185 (89.5 % of raw) | 15,522 (65.6 % of raw) |
| cells >1 m below the fitted plane | **0 (0.0 %)** | 0 (0.0 %) |
| plane median offset | +8.81 m | +1.61 m |
| trajectory delta median | **+11.13 m** | −1.05 m |
| canopy / ground-like cells | 886 / 175 (ground-like median **−1.08 m**, p90 0.28) | 197 / 817 |
| cells with x > 45 m | 3,595 | 2,377 |
| batch time median / p95 | 9.3 / 50.1 ms | 92.0 / 125.5 ms |
| grid memory | 1.5 MB | 0.7 MB (dict) |

Interpretation so far (needs one more pass tomorrow): the walk is under trees,
so a **DSM's** top surface near the path is the canopy (+11 m), and the
trajectory metric is only meaningful on the `ground_like` subset, which gives
**−1.08 m median / 0.28 m p90** — i.e. the correct sensor height. The previous
config only looks "ground-like" because its `max_jump 3.0` gate rejected 45,004
upward updates, which is exactly the behaviour the review asked to remove (it
also blocks real roofs). The plane-violation criterion passes in both.

## Pending for tomorrow (in order)

1. **Finish the DSM A/B write-up** and decide whether the trajectory metric
   should be reported only on `ground_like` cells (probably yes) — the current
   `trajectory.delta_median` is canopy-dominated and misleading on its own.
2. **Ghost-cell metric**: 3,595 cells at x > 45 m in this run vs 114 in the
   2026-12-09 §14 report — the definitions/maps differ, so do not claim a
   reduction. Decide a stable definition (e.g. cells >30 m from the path) and
   recompute both configs.
3. **Builtin-backend evidence for the "tornado"** (part D of the task): run
   `SLAM_BACKEND=builtin` on the 218 s bag and show `/cloud_registered` z
   climbing while `/Odometry` z stays flat (probe script pattern in
   `/tmp/probe3.py` + `/tmp/run_probe.sh`, isolated master 11312). Then write
   the exact commands, terminal order and the RViz `camera_init` note.
4. **`claude_answers.md` §15** — append the full report (A–F: implemented
   changes, performance, DSM comparison, tornado root cause, documentation,
   remaining work) with PASS/FAIL/NOT RUN labels; §14 must stay intact.
5. **Final diff review** (`git status`, `git diff`) and the A–F answer to the
   user. Still **no commit, no push**.

## Exact resume commands

```bash
cd /home/rajesh/rviz_web_app
python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm -v
python3 tools/eval_dsm.py /tmp/gateA_dsm/map.pcd \
  --trajectory /tmp/gateA_dsm/traj.csv --label corrected \
  --out ~/lidar_dem_diagnostics/gateA_dsm
python3 tools/eval_dsm.py /tmp/gateA_dsm/map.pcd \
  --trajectory /tmp/gateA_dsm/traj.csv --label previous --legacy \
  --min-cell-hits 2 --max-jump 3.0 --out ~/lidar_dem_diagnostics/gateA_dsm
```

Plots land in `~/lidar_dem_diagnostics/gateA_dsm/`
(`dsm_top_view_*.png`, `dsm_3d_*.png`, `plane_offset_*.png`,
`trajectory_delta_*.png`). All test ROS processes are stopped; ports
5000/8765/8766/11312 are free.

---

# 2026-12-10 — review close-out (DSM acceptance, Gate A with DSM, tornado docs)

Status: **code + docs complete; nothing committed or pushed.** This closes the
2026-12-09 "WORK IN PROGRESS" list except the optional live `builtin` tornado
reproduction and Nano parity.

## Done today

- `tools/eval_dsm.py` now emits a **primary** block:
  - plane violation (% valid cells >1 m below the fitted plane);
  - trajectory height on `ground_like` cells only, with canopy (>2 m above the
    path) counted separately; `delta_median` is supplementary and
    canopy-inclusive;
  - stable ghost field `ghost_cells_far` (valid cells >`--ghost-distance`, new
    flag, default 30 m) plus the historical `ghost_cells_x_gt` (x > 45 m).
- `tests/test_eval_dsm.py` updated (44 python3 tests pass).
- Gate A re-run **with the DSM worker enabled** on `recording_204159`
  (967.5 s, FAST-LIO2 Release, loop closure off): 9,671 states / 967.1 s =
  **9.999 Hz**, cloud 9.96 fps, map 2,022,203 pts / 148 tiles / 0 dropped,
  end-to-start **0.0707 m horizontal / 0.1444 m 3-D**, gravity change
  **0.5765°**, DSM 16,928 cells / 284 batches / flush p95 77.7 ms / publish p95
  2.246 s, `error: null`, `geotiff_error: null`.
- DSM A/B on that map (full JSON in `~/lidar_dem_diagnostics/gateA_dsm_run2/`):
  corrected valid 21,070 (89.4 %) vs previous 15,846 (67.2 %); plane violation
  **0.0 % both**; `ground_like` median −1.072 m / P90 0.445 m vs −1.087 / 0.479;
  far ghost cells 1,413 (6.71 %) vs 516 (3.26 %). The corrected config publishes
  more coverage and therefore more far cells — **no ghost-reduction claim**.
  Batch p95 65.2 ms vs 75.1 ms.
- `README.md` §11.1 expanded: canonical FAST-LIO2 command, five-terminal
  `builtin` A/B reproduction, `watch` on `/Odometry`, RViz fixed frame
  `camera_init`, and stop commands.
- `claude_answers.md` §15 appended (A–G, PASS/FAIL/NOT RUN labels).

## Pending (unchanged / optional)

1. Live `builtin` tornado reproduction was **NOT RUN**; procedure is in
   README §11.1. Everything else about the diagnosis is code/README-confirmed.
2. Far-cell fraction is not reduced by the corrected aggregator; a deliberate
   far-distance gate (or final-trajectory second pass) would be needed. Design
   choice, not a regression.
3. Canopy dominates near-path cells on this dataset (839/1,062); always report
   the ground-like sample count with the median.
4. Nano performance, live sensor and native `livox_ros_driver2` CustomMsg were
   not tested. No Nano claims.
5. `slam_ws/build` / `slam_ws/devel` are untouched; FAST-LIO2 for the runs came
   from `~/pdal_dem/fastlio_ws` (Release, `livox_ros_driver`).
6. `patches/fast_lio_release.patch` is still the tracked form of the Release
   build fix (the submodule itself is not committed here).

## Artefacts

- `~/lidar_dem_diagnostics/gateA_dsm_run2/` — `map.pcd`, `traj.csv`,
  `mat_pre.txt`, `dem_live/`, `api_status_final.json`, `status_timeline.log`,
  `dsm_eval_{corrected,previous}.json`, 8 PNGs.
- `/tmp/opencode/gateA/` — run log, sampler log, raw exports (temporary).

---

# 2026-12-10 (later) — laptop-side close-out: far_cells root cause, ground_like_p90, Flask CPU, pipeline audit

Laptop only. **Nothing was done on the Nano and no Nano claim is made.**
Nothing was committed or pushed. The incoming dataset was not used; every
measurement below is on artefacts already on this machine
(`~/lidar_dem_diagnostics/gateA_dsm_run2/map.pcd` + `traj.csv`, i.e. the
`recording_204159` 967.5 s replay, 1,967,105 points, 4,604 poses).

## Starting state (verified, not assumed)

* HEAD `25c54a3` "9.3 completed"; working tree clean except the FAST_LIO
  submodule (`CMakeLists.txt`, the Release-build fix). Branch `main`.
* The 2026-12-09/10 claims were re-checked against the code, not just the docs:
  DSM-only NumPy pipeline, `min_cell_hits=1`, `max_jump=0`, median-of-3,
  `pit_max_hits=0`, `VoxelIndex` int64 tiles, pre-serialized CustomMsg,
  `tifffile==2020.9.3`, 44 python3 tests green. Reported Gate A numbers
  (9.999 Hz, 0 dropped, 0.144 m 3-D drift, 0.58°) are in
  `gateA_dsm_run2/api_status_final.json` and the exported JSON; they stand.

## A. The 1,413 `far_cells` discrepancy — root cause, not a surface problem

Measured on the run2 map, distances recomputed against the same trajectory:

| | value |
| --- | --- |
| valid cells | 21,070 |
| cells > 30 m from the path | 1,413 (6.71 %) |
| their distance range | **30.01 – 36.90 m** |
| cells > 38 m | **0** |
| max distance of any published cell | 36.90 m |
| corridor keeps | 21,070 / 21,070 (100 %) |
| cells the corridor wrongly rejects (dist ≤ 30 m) | **0.00 %** (0 of 60,000 sampled points) |

Cause: **the metric and the filter defined "30 m" differently.** `eval_dsm`
scored exact point-to-pose distance > 30 m; `TrajectoryCorridor` is a 5 m
lookup grid that keeps a whole cell when its *near edge* is inside the radius,
i.e. a deliberate conservative superset out to `radius + cell·sqrt(2)` = 37.07 m.
So the 1,413 were real surface on the outer ring, admitted by design.

A second, smaller asymmetry was investigated (`_seen` keeps only the first pose
per 5 m cell, and the radius square is placed on the pose's cell, not the pose).
Making it pose-exact reduced the >30 m admissions from 1,190 to 740 per 60,000
sampled points but introduced 0.01 % false rejects; the cell-centred rule is the
more forgiving of the two with the first-pose-per-cell dedup. **No corridor
change** — the filter rejects no valid surface, which was the question.

Correction (metric side, `tools/eval_dsm.py`): `--ghost-distance` now defaults to
`auto` = the corridor's admission bound, the JSON records `basis` and
`corridor_bound_m` and `max_distance_m`, and a new
`cells_beyond_corridor_bound` is the real assertion (must be 0). The historical
exact-30 m count is still available with `--ghost-distance 30`.

Before → after on the same map: `ghost_cells_far` 1,413 → **0**,
`cells_beyond_corridor_bound` **0**, coverage unchanged at 21,070 cells
(no cell was dropped, so no accuracy/coverage regression).

## B. `ground_like_p90` — redefined and validated

Old definition: cells within 1 m of the path, `delta = z_dsm − z_traj`, canopy
cut at `delta > 2 m`, then P90 of the *raw* delta (0.445 m on this map). It had
three weaknesses: the +2 m cut is not a ground cut (it admits walls, hedges and
vegetation 1–2 m above the sensor), it cannot exclude ghost surfaces, and the
P90 was dominated by whatever the cut happened to admit.

New definition (still NumPy-only, no classification, no PDAL):

1. candidates: valid cells within `--traj-radius` (1 m) of the walked path;
2. `delta = z_dsm − z_traj(nearest pose)`;
3. **ground level from the data**: peak of the delta histogram (0.05 m bins)
   inside the plausible sensor-height window −3.0 … −0.2 m
   (`_ground_level`). Canopy is above the sensor and is excluded by
   construction; deep ghosts fall outside the window; the estimate is stable on
   a handful of cells. `--ground-height` overrides it, `--ground-band`
   (default 0.5 m) sets the tolerance;
4. **ground-like** = `|delta − ground| <= band` (symmetric, so below-ground
   ghosts are excluded too);
5. report `ground_like_p90` (signed offset from the ground level),
   `ground_like_abs_p90` (strict), `ground_like_offset_median`,
   `ground_height_m`, plus `canopy_cells` (> 2 m above the path — unchanged
   definition, comparable with earlier reports), `above_band_cells`,
   `below_ground_cells`, and `ground_like_p90_legacy` (the old number).

Validated on the Gate A map (`~/lidar_dem_diagnostics/gateA_dsm_run3/`):

| | corrected | previous (legacy aggregation) |
| --- | --- | --- |
| ground height (estimated) | 1.11 m | 1.11 m |
| ground-like cells (band 0.5 m) | 138 | 505 |
| ground_like_median (raw) | −1.109 m | −1.107 m |
| `ground_like_p90` | **+0.064 m** | +0.100 m |
| `ground_like_abs_p90` | **0.065 m** | 0.100 m |
| offset median | +0.010 m | — |
| canopy (> 2 m) / above band / below band | 839 / 924 / 0 | 303 / 501 / 0 |
| `ground_like_p90_legacy` | 0.445 m | 0.479 m |

So the near-path ground surface is reproduced to **6.5 cm (P90)** on 138 cells.
The band matters: at 1.0 m the same map gives 0.69 m because 22 cells of
grass/kerb/vegetation sit 0.5–1.0 m above the ground. 0.5 m is the default
precisely because the distribution shows a clear break there. Small-sample
behaviour is covered by tests (canopy-only input returns `None` rather than a
number).

## C. Flask CPU — two real defects, both measured

Harness (throwaway, `/tmp/dsmdiag/`): the real backend + real DSM worker fed
through the real protocols — LVP1 19,968-point scans at 10 Hz to 8765, LVM1
tile/trajectory/pose at 10 Hz to 8766 with 2,000 points/s (the recorded 967 s
run's flush rate) — then one browser consumer added at a time for 30 s each,
CPU from `/proc/<pid>/stat`. `%` is one core.

| consumer added (cumulative) | before | after |
| --- | ---: | ---: |
| ingest only | 4.0 | 3.4 |
| + `/api/status` @ 1 Hz (30 calls) | 8.9 | 4.7 |
| + `/ws/dem` | 9.7 | 4.6 |
| + `/ws/map` | 15.9 | 6.6 |
| + `/ws/points` (300 frames, 96 MB) | **101.2** | **7.2** |

1. **`/ws/points` busy-wait (root cause of the old "flask 20.6 %").**
   `FrameHub.wait_for_frame` only waited when `self._seq <= last_seq **and
   self._frame is None**`. After a client's first frame `_frame` is never None,
   so every "no new frame yet" call returned `(None, last_seq)` immediately and
   the loop spun for the remaining ~90 ms of each 100 ms scan interval — one
   core per connected browser. Fixed: wait whenever no newer frame exists.
2. **`/api/status` = 17.5 ms**, of which **15.5 ms was `process_running()`**
   (two full `/proc` scans per request, 582 `open()` calls, once for `rviz` and
   once for `cloudflared`). Fixed with one scan per 2 s TTL serving all watched
   names (`_scan_processes`, `invalidate_process_cache()`). Now **2.1 ms**.
3. **Unbounded event logs** (`webapp/map_hub.py`, `webapp/dem_hub.py`): the
   `event_log_size` argument was accepted and never used, so `_events` kept
   every tile/patch message (with payload) for the whole session — on a 967 s
   replay that is ~30,000 tile events. Now `deque(maxlen=...)`
   (map 512, DSM 64); a client further behind is resynchronised from a
   snapshot, which is the documented behaviour.
4. **`/ws/map` snapshot re-packed the whole map** per connect and per resync
   (`protocol.map_tile(...)` for every chunk + a fresh list). Tile messages are
   now encoded once at ingest and reused: **0.1 ms instead of 27.2 ms** and no
   second 31.5 MB copy, for a 2 M-point map. The PCD export still yields
   `bytes` slices (`memoryview` is rejected by the WSGI server) — same cost as
   before.
5. **GeoTIFF written under the grid lock** (blocked `aggregate()` and the
   broadcast loop for the whole encode+write). Split into `dsm_export_arrays()`
   (copy under the lock) + `write_dsm_geotiff(arrays=...)` (encode/write
   outside). `write_dsm_geotiff(path, grid)` still works for the tests.

Not changed, deliberately: the DSM tab renders at display refresh rate while
active (browser CPU, no polling; it only rebuilds dirty 32×32 blocks), and
`/ws/map` sends one message per tile event (a batching protocol change was not
justified by the measurement).

## D. Pipeline audit (DSM-only, live path)

Confirmed end to end — Livox → driver (`xfer_format=0`) → converter
(pre-serialized CustomMsg, 19 B/point) → FAST-LIO2 → `slam_web_bridge`
(`VoxelIndex`, 20 m tiles) → `map_ingest` → `map_hub` → `dem_service` (corridor →
0.3 m noise → rank-3 per cell → median-of-3 grid → LVD1) → `dem_hub` → GeoTIFF
and `/ws/dem`. Findings:

* **No PDAL / SMRF / ground-classification / halo / `ground_points.pcd`
  references remain in code.** The only matches repo-wide are prose in
  `README.md`/`dem_service.py` saying they are gone, plus `~/pdal_dem/...` as a
  *workspace path* in docs. `pdal` is not imported anywhere.
* No duplicate point conversions, no redundant disk I/O: one GeoTIFF + one
  `dem_meta.json` per `--export-interval`, exports are also served over HTTP.
* Buffers bounded: frame hub (last frame only), map hub (`max_points`,
  `max_tiles`, bounded event log), DSM buffer (flushed at 20k/2 s), exporter
  voxels (4 M cap, warns once), `flush_ms`/`latency_s` deques (200).
* One known, pre-existing race (not fixed, out of scope): `/api/map/export.pcd`
  writes `POINTS` from `stats()` and then streams the tile snapshot, so a run
  that is still mapping can produce a header one or two tiles larger than the
  body. Export from a finished run (or with the SLAM stopped) as before.
* `MapIngestServer` clears the per-connection timeout after HELLO; a peer that
  dies without closing keeps a blocked thread until the socket errors. Harmless
  for one exporter per run.

## E. The "spinning command"

Root cause found in `scripts/start_live.sh`: when a Livox driver was already
running it parked in `while :; do sleep 3600; done`. Any second
`start_live.sh`/`start_all.sh --live` printed one line and never returned —
looked like a hang, and `start_all.sh`'s `kill -0` liveness check made it look
healthy. It now prints `nothing to start (rc 0)` and exits 0; `start_all.sh`
waits for the status and treats rc 0 as "driver already up" (only a non-zero
status is an error).

Related hardening:
* `start_all.sh` **refuses to start** when port 5000, 8766 or 8765 is already
  listening. Before, the new backend died on bind while the readiness probe
  answered from the *old* dashboard, so the script reported success and fed a
  stack it did not own. (Probe is `exec 3<>/dev/tcp/127.0.0.1/<port>`; works
  without lsof/ss.)
* `start_slam.sh --check` resolves workspace + message package + binary and
  exits without launching (diagnostics used to start a persistent `roslaunch`).
* `start_slam.sh --help` now prints its header + usage.
* `start_dem.sh` honours `DSM_RESOLUTION`, `DSM_FLUSH_S`, `DSM_CORRIDOR_M`
  (previously only `DEM_RESOLUTION`, and flush/corridor could not be set from
  the environment at all despite being documented defaults).

## Files changed (2026-12-10, laptop)

| File | Change |
| --- | --- |
| `webapp/frame_hub.py` | busy-wait fix in `wait_for_frame`; single cached `/proc` scan (`_scan_processes`, `process_running`, `invalidate_process_cache`) |
| `webapp/map_hub.py` | bounded event log; tile messages encoded once and reused by `snapshot()`; `iter_tile_point_bytes` slices the payload |
| `webapp/dem_hub.py` | bounded event log |
| `webapp/protocol.py` | `MAP_TILE_HEADER_BYTES` |
| `webapp/dem_service.py` | `dsm_export_arrays()` / `write_dsm_geotiff(arrays=...)`; export no longer runs under the grid lock |
| `tools/eval_dsm.py` | `--ghost-distance auto` (corridor bound) + `basis`/`max_distance_m`/`cells_beyond_corridor_bound`; data-driven ground level (`_ground_level`), symmetric band, `ground_like_p90` / `ground_like_abs_p90` / `ground_height_m` / `above_band_cells` / `below_ground_cells` / `ground_like_p90_legacy`; `--ground-band`, `--ground-height` |
| `tests/test_eval_dsm.py` | +6 tests (ground level, ghost bound, explicit threshold, determinism) |
| `scripts/start_live.sh` | no more `sleep 3600`; exit 0 when reusing a driver |
| `scripts/start_all.sh` | port-in-use guard; reuse-vs-failure for the live driver; DSM wording |
| `scripts/start_slam.sh` | `--check` / `--dry-run`, `--help` |
| `scripts/start_dem.sh` | `DSM_RESOLUTION` / `DSM_FLUSH_S` / `DSM_CORRIDOR_M` |
| `README.md` | §6.3 check commands, §7.2 corridor superset, §9.1 measured serving cost, §10 metric definitions, §12 limitations |
| `AGENTS.md`, `claude_answers.md` | this section / §16 |

## Tests run (2026-12-10)

* `python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm`
  → **50 OK** (49 before the new determinism test).
* `python2 tests/test_loop_closure.py` → 1 test OK (3.06 s).
* `python2 tests/test_converter.py` (ROS + `~/pdal_dem/fastlio_ws` sourced) →
  **6/6 OK**.
* `python3 -m py_compile webapp/*.py tools/eval_dsm.py tests/*.py` clean.
* `bash -n` clean on `start_all.sh`, `start_slam.sh`, `start_live.sh`,
  `start_dem.sh`; `start_slam.sh --check` and `--help` exercised.
* Functional checks against the running backend (not just compile):
  `/ws/map` snapshot reconstructs `map.points` exactly (194,000/194,000, 3/3
  tiles); `/api/map/export.pcd` header == body == 158,000 points, no traceback;
  `/api/status` 2.0–2.2 ms/call with a live DSM grid; GeoTIFF written and read
  back (148×190 Float32, tags intact, 13,073 valid cells); no
  `geotiff_error`.
* DSM evaluation re-run on the Gate A map (corrected + `--legacy`), JSON in
  `~/lidar_dem_diagnostics/gateA_dsm_run3/`.

## Still open (laptop)

1. **A fresh Gate A replay was NOT run** with today's binary — the incoming
   dataset transfer was in progress and re-running `recording_204159` competes
   for the same disk/CPU. Throughput/drift numbers above are the 2026-12-10
   run2 replay; the CPU/status numbers are from the synthetic-protocol harness.
   Re-run Gate A once the new data has landed if a fresh end-to-end number is
   wanted.
2. `far_cells` is now honest but the *far field* is still unmapped by design:
   coverage beyond 37 m is outside the corridor. A final second pass over the
   finished trajectory is the only way to widen it safely (not implemented).
3. The near-path ground-like sample is small where canopy dominates
   (138 of 1,062 cells here). Always publish the cell count with the P90.
4. `/api/map/export.pcd` header/body race described in D (pre-existing).
5. Known 2026-12-09 items still open: live `builtin` tornado reproduction,
   native `livox_ros_driver2` CustomMsg migration.

## Deferred to the Nano (explicitly not done)

* Parity run of the new CPU/status numbers on aarch64 (`~/mx_ws`,
  `livox_ros_driver2`, `OPENBLAS_CORETYPE=ARMV8`, venv `~/venvs/mx`).
* Any Nano configuration, workspace, launch or deployment-script change.
* Assumption to re-validate there: `/proc` scanning cost, 2 s process cache
  TTL, `deque(maxlen=512)` sizing and the DSM flush rate on 4 ARM cores.

---

# 2026-12-14 — Nano (Jetson) measured: 5 W 7.7–8.5 Hz, MAXN 10.0 Hz, TOP-vs-FREE, record budget

First **runtime** measurement on the Jetson Nano. Until today every Nano claim in
this file was structural/estimated (`nano_deployment_report.md` says *"No parity
measurement of throughput, map or DSM on aarch64 ... nothing has been executed
yet"*). These numbers are measured, on the Nano, on the same bag the laptop
Gate A runs used.

**The measurements were taken twice, in both power modes**, because the first
pass turned out to be in **5 W** mode:

| mode | `nproc` | `cpu online` | `/Odometry` | `/cloud_registered` | `mat_pre` |
| --- | ---: | --- | ---: | ---: | ---: |
| **5 W** | 2 | `0-1` | 7.743 Hz | 7.932 Hz | 8.51 Hz |
| **MAXN** | 4 | `0-3` | **9.994 Hz** | **9.996 Hz** | **10.09 Hz** |

`nvpmodel -q` reports `NV Power Mode: MAXN` (id 0). So **the earlier "2 of 4
cores offline" was the 5 W power mode, not a kernel/`maxcpus` issue** — the 5 W
entry powers `cpu2`/`cpu3` down; MAXN brings them back. In MAXN the Nano matches
the laptop (9.999 Hz) and drops no scans. All 5 W sections below are kept as the
measured low-power baseline; MAXN figures are added beside them.

## The machine (measured, `ssh nvidia@192.168.1.103`)

| item | value |
| --- | --- |
| host | `tegra-ubuntu`, aarch64, Ubuntu 18.04.6, ROS Melodic |
| power mode | **MAXN** (`nvpmodel -q` → `NV Power Mode: MAXN`, id 0). The first measurement pass was in **5 W** (`NV Power Mode` id 1) |
| CPU | MAXN: `nproc == 4`, `online == 0-3`. 5 W: `nproc == 2`, `online == 0-1` — cpu2/cpu3 are **powered down by the 5 W nvpmodel entry**, not by `maxcpus`/kernel config |
| RAM | 3,955 MB total, ~2,365 MB available, swap in use (`kswapd0` active during runs) |
| disk | 59 GB total, 43 GB used, **13 GB free (77 %)** on the SD card |
| governor / clock | `schedutil`; 5 W idles at 921.6 MHz, MAXN at 1224 MHz with `scaling_max_freq` 1479 MHz. `/usr/bin/jetson_clocks` exists, not used in either run |
| thermals | 19–50 °C, no throttling seen |
| repo | `~/sayooj/LiDARdashboard` @ `4b4df74` — **contains the 2026-12-10 Flask fixes** (`frame_hub.wait_for_frame` unconditional wait, `map_hub` bound `deque`) |
| SLAM workspace | `~/mx_ws`, `livox_ros_driver2`; selected automatically, `LOOP_CLOSURE=off` |
| bag (both runs) | `~/sayooj/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag` — 967.5 s, 4.8 GB, `/livox/lidar` 10 Hz, `/livox/imu` 201.7 Hz |

`~/venvs/mx` was **not** activated and `OPENBLAS_CORETYPE=ARMV8` was exported by
the scripts; no `SIGILL`.

## How it was measured

`tools/nano_bench_slam.sh` and `tools/nano_bench_full.sh` (new, read-only,
`bash -n` clean). Both are copied to the Nano and run detached
(`nohup setsid ... > /tmp/nano_bench/*.log &`) with results appended to
`/tmp/nano_bench/result.txt` / `full_result.txt` after every step, because the
Nano's Wi-Fi/SD path drops under sustained load — it disappeared twice during
these measurements (it never rebooted; uptime kept climbing).

* **A — SLAM half only**: roscore + `rosbag play` + converter + FAST-LIO2 +
  exporter. No Flask, no DSM, no browser. This is the estimator ceiling.
* **B — full stack**: `NO_TUNNEL=1 SLAM_BACKEND=fastlio2 ./scripts/start_all.sh
  <bag>` exactly as a user runs it (Flask + live bridge + SLAM + DSM), sampling
  `/api/status` every 10 s for 90 s.

## A. SLAM half — 5 W is the wall, MAXN is not

| signal | Nano 5 W | Nano MAXN | laptop (same bag) |
| --- | ---: | ---: | ---: |
| `/livox/lidar` (input) | **9.994 Hz** | **9.999 Hz** | 10.0 Hz |
| `/livox/lidar_custom` (converter out) | **9.987 Hz** | **10.003 Hz** | 10.0 Hz |
| `/Odometry` | **7.743 Hz** | **9.994 Hz** | 9.999 Hz |
| `/cloud_registered` | **7.932 Hz** | **9.996 Hz** | ~10 Hz |
| `mat_pre.txt` state rate (55 s window) | **8.51 Hz** | **10.09 Hz** | 9.999 Hz |
| per-scan cost | 129 ms | **~99 ms** | ~100 ms |

In 5 W FAST-LIO2 registers **7.7–8.5 scans/s of the 10 delivered** (**15–23 %**
skipped, launch logs `No point, skip this scan!`); in **MAXN it registers all
10** and matches the laptop. `/livox/lidar_custom` is at 9.99–10.00 Hz in both,
so the converter is **not** the bottleneck — in 5 W the loss was FAST-LIO2 /
the queue-2 subscriber, caused by clock+core starvation.

CPU during measurement (one core = 100 %; `top -b`):

| process | 5 W % | MAXN % |
| --- | ---: | ---: |
| `fastlio_mapping` | **84.2** | **65.9** |
| `rostopic hz` (measurement overhead, not the pipeline) | 52.4 | 50.8 |
| `python2` (converter) | 16.7 | 10.5 |
| `python2` (exporter) | 9.6 | 6.6 |
| `rosbag play` | 8.0 | 5.9 |
| `kswapd0` (swap) | 3.2 | — |
| `mmcqd/1` (SD I/O) | 1.6 | — |

The MAXN `fastlio_mapping` figure is *lower* even though it processes **more**
frames per second (10 vs 7.7): the higher clock means less time per frame, and
all four cores absorb the rest. In other words, in 5 W the estimator was
wall-clock-starved, not algorithm-limited.

**Caveat that travels with this table:** the four `rostopic hz -w 200` runs add
~50 % of a core of measurement overhead in both modes. The full-stack run below,
which does not use `rostopic`, is the honest user number.

## B. Full stack (the user path) — 5 W decimates, MAXN does not

90 s of the same bag, `/api/status` sampled every 10 s.

**5 W** (first pass):

| t | live cloud | SLAM | map | DSM |
| --- | --- | --- | --- | --- |
| +10 s | 0 fps (booting) | offline | — | — |
| +20 s | **9.96 fps / 20,064 pts** | offline | — | — |
| +30 s | 10.06 fps / 20,160 pts | mapping, connected | 34,258 pts / 31 tiles | 1,161 cells / 3 batches |
| +60 s | 10.09 fps / 19,968 pts | mapping, connected | 64,907 pts / 35 tiles | 1,383 cells / 13 batches |
| +90 s | 9.93 fps / 19,968 pts | mapping, connected | **116,812 pts / 44 tiles** | **2,391 cells / 22 batches** |

**MAXN** (same bag, same script):

| t | live cloud | SLAM | map | DSM |
| --- | --- | --- | --- | --- |
| +10 s | 10.19 fps / 20,064 pts | offline (booting) | — | — |
| +20 s | 9.93 fps / 20,064 pts | mapping, connected | 41,098 pts / 33 tiles | 1,343 cells / 2 batches |
| +30 s | 9.94 fps / 19,968 pts | mapping, connected | 56,404 pts / 36 tiles | 1,556 cells / 7 batches |
| +50 s | 9.94 fps / 20,064 pts | mapping, connected | 73,355 pts / 37 tiles | 1,661 cells / 13 batches |
| +70 s | 9.93 fps / 19,968 pts | mapping, connected | 138,058 pts / 47 tiles | 3,216 cells / 20 batches |
| +90 s | 9.94 fps / 19,968 pts | mapping, connected | **182,648 pts / 51 tiles** | **3,800 cells / 27 batches** |

At the same +90 s the MAXN map is **182,648 vs 116,812 points (+56 %)** and the
DSM **3,800 vs 2,391 cells (+59 %)** — the map now grows at the full 10 Hz.
`slam.pose_age_s` is **0.09 s** in MAXN (≈0.13 s in 5 W).

* live cloud stays **9.88–10.19 fps at ~20k points** in both modes — the live
  view is fed by `ros_bridge` directly from `/livox/lidar`, so it does **not**
  depend on FAST-LIO2. This is why the dashboard "looks live" even when the map
  is decimated in 5 W.
* `slam.status: mapping`, `connected: true` throughout; **`err: None`** for DSM,
  `dropped=0`, exporter `queue` never full.
* 5 W exporter stats: `voxels=34,258 → 103,250`, `trajectory=6 → 110` over 70 s.
* `/api/status` reports `map.trajectory_points` (not `map.trajectory`) and
  `slam.pose_age_s` (not `pose_age`). Both were wrong in the first version of
  the bench script and are fixed in `tools/nano_bench_full.sh`.

CPU in the full stack (`top -b`, second sample):

| process | 5 W % | MAXN % |
| --- | ---: | ---: |
| `fastlio_mapping` | **76.5** | **89.5** |
| `python2` converter | 13.6 | 15.5 |
| `python2` `lidar_web_bridge` | 13.3 | 11.5 |
| `python3` Flask | 12.4 | 7.9 |
| `rosbag play` | 10.2 | 8.6 |
| `python2` exporter | 8.7 | 7.2 |
| `python3` `dem_service` | 5.6 | 6.2 |
| `nxserver.bin` (NoMachine, unrelated) | 5.6 | — |
| `kswapd0` | 2.5 | — |
| `mmcqd/1` | 1.5 | 0.7 |

### Why 5 W is slower, in order of measured size

1. **FAST-LIO2 per-frame cost** — ~129 ms/frame at 7.74 Hz vs a 100 ms budget.
   In MAXN the same code does ~99 ms/frame at 10 Hz: the fix is clock + cores,
   not code. `MP_EN` is still x86-only (`slam_ws/src/FAST_LIO/CMakeLists.txt`),
   so ARM preprocessing remains single-threaded in both modes.
2. **The 5 W nvpmodel entry powers `cpu2`/`cpu3` down** (`online=0`) and caps the
   clock. This was the single largest machine-level cause and it is **not** a
   kernel/`maxcpus` limitation — `nvpmodel -m 0` restores 4 cores and 10 Hz.
3. **In 5 W everything else shares the 2 remaining cores**: converter 13.6 %,
   bridge 13.3 %, Flask 12.4 %, exporter 8.7 %, DSM 5.6 %. In MAXN the same
   processes total ~45 % of a core, spread over 3 free cores.
4. **Swap / SD I/O** (`kswapd0` 2.5–3.2 %, `mmcqd/1` 1.5 %): 3.9 GB RAM is
   enough only because the map is bounded; the 4.8 GB bag is read from the SD
   card at ~5.28 MB/s. Neither appears in the MAXN top table.
5. **No thermal throttling** was observed in either mode.
6. The converter is **not** a bottleneck in either mode (9.99–10.00 Hz out)
   because it uses the pre-serialized CustomMsg path.

Latency: live cloud ≈ frame interval (~0.1 s) + one TCP hop; map pose ≈ 0.09 s
(MAXN) / ≈ 0.13 s (5 W) behind reality; DSM ≈ flush (`DSM_FLUSH_S=2`) + publish,
i.e. seconds. In 5 W the map was decimated in *count*; in MAXN it is not.

## C. TOP view vs FREE view density — root cause found in the code

Not a data problem. Both views render the same buffers; the difference is pure
point rasterisation.

* live cloud uses `THREE.PointsMaterial({size: 0.075, sizeAttenuation: true})`
  (`webapp/static/js/viewer.js:253-259`); the global map uses `size: 0.11`
  (`viewer.js:274-276`).
* in the vendored three.js r128 the attenuation term is applied **only for
  perspective cameras**: `if (isPerspective) gl_PointSize *= (scale /
  -mvPosition.z);`. The TOP view uses `OrthographicCamera` (`topCamera`), so the
  branch is skipped, `gl_PointSize` stays at the material's `0.075` **pixels**,
  and the GPU clamps it to the 1-pixel minimum.
* FREE / FRONT / BACK / LEFT / RIGHT use the perspective camera, where 0.075 m at
  5–20 m distance becomes several pixels.
* Additionally TOP maps 12 m (±6 m, `TOP_HALF = 6`, `viewer.js:28`) onto the full
  canvas (~50 px/m), so 20k points land on ~1 px each and look sparse, while
  FREE puts the same points into a smaller angular patch as multi-pixel blobs.
* `TOP_HALF = 6` framing is **live-only**: in GLOBAL MAP, `setView('top')` calls
  `_fitTopToMap()` (`viewer.js:405`, `923`) which sets
  `zoom = TOP_HALF / max(radius*1.1, TOP_HALF)`. Earlier notes that imply the
  5 m ring framing always applies to the map are wrong.

Fix options, cheapest first (none implemented):

1. **Camera-aware point size** — when `mode === 'top'`, set
   `material.size = 1.6–2.0; material.sizeAttenuation = false` for both the live
   and the map material, and restore on leaving TOP. One-line behaviour change,
   no shader work, immediately makes TOP look as dense as FREE.
2. **Expose a point-size slider** (also fixes zoomed-out TOP on the map).
3. **`onBeforeCompile` patch** that applies a minimum pixel size for orthographic
   cameras (keeps world-size points in perspective and still guarantees ≥1.5 px
   in TOP).
4. Increase the rendered budget in TOP only (browser-side `mapMaxPoints` is
   1,000,000, `viewer.js:58`; `_mapStrideFor()` at `viewer.js:663` halves density
   once the map exceeds it).

Note that the map's density is separately bounded by `MAP_MAX_TILES = 1600` and
the exporter's 4,000,000-voxel cap; on the Nano the map reached 116,812 points /
44 tiles (5 W) and 182,648 points / 51 tiles (MAXN) in 90 s, nowhere near either
cap.

## D. How long can a live recording run? (measured rates)

From the real bag: 5,108,346,866 B / 967.5 s = **5.28 MB/s ≈ 19.0 GB/h**.
With 13 GB free on the Nano's SD card that is **≈ 41 min** of bag before the card
is full (stop by ~35 min to leave OS headroom; the recorder also writes a log,
CSV and driver config). The recording rate is a property of the driver, so it is
the **same in both modes**; only the *map* growth rate changes.

Map growth measured: **5 W ≈ 1,300–1,460 voxels/s** (116,812 / 90 s), **MAXN
≈ 2,030 voxels/s** (182,648 / 90 s — now ≈ the laptop's 2,090/s from
2,022,203 / 967.5 s).

| limit | cap | 5 W | MAXN |
| --- | ---: | ---: | ---: |
| SD card free space | 13 GB | **≈ 41 min** | **≈ 41 min** |
| exporter `max_voxels` | 4,000,000 | ≈ 46 min | ≈ 33 min |
| `map_hub` `max_points` | 6,000,000 | ≈ 68 min | ≈ 49 min |
| browser `mapMaxPoints` | 1,000,000 | ≈ 11 min (then stride halves density) | ≈ 8 min |
| `MAP_MAX_TILES` | 1,600 | ≈ 55 min | well over an hour |
| DSM grid | unbounded in RAM | RAM-bound | RAM-bound |

So the practical live-record budget on this Nano is **~33–40 minutes per
session**: in 5 W the SD card binds first (~41 min), in MAXN the exporter's
4 M-voxel cap arrives slightly earlier (~33 min). Either way the *displayed* map
starts thinning at ~8–10 minutes because of the browser-side 1 M budget. Raise
the browser budget or accept the stride if longer sessions are wanted.

## E. Bugs/notes found while measuring (not fixed)

* **Shutdown-only `AttributeError` in the exporter.** `slam_web_bridge.py:256`
  `self.sock.sendall(message)` raises `AttributeError: 'NoneType' object has no
  attribute 'sendall'` when `_reader_loop`'s `finally` sets `self.sock = None`
  between the sender loop's `if self.sock is None` check and the send. The
  `except socket.error` does not catch `AttributeError`, so the **sender thread
  dies permanently**. In these runs it only fired at teardown (`catch sig 2`,
  after all samples were collected) so no number is affected, but a Flask
  restart mid-session would silently stop map/trajectory updates until the
  exporter node is restarted. Cheap fix: guard with `if self.sock is not None`
  and catch `(socket.error, AttributeError)`.
* `map.trajectory` does not exist in `/api/status`; the field is
  `map.trajectory_points`. Likewise the pose age is `slam.pose_age_s`, not
  `pose_age`. Both keys were wrong in the first bench script and are fixed in
  `tools/nano_bench_full.sh`.
* The Nano's network dropped twice under sustained benchmark load (no reboot).
  Benchmarks must run detached and write incrementally.

## Verification

* `bash -n tools/nano_bench_slam.sh tools/nano_bench_full.sh` — clean.
* Scripts copied to the Nano and run there, **twice** (5 W, then MAXN). Raw
  output kept in `/tmp/nano_bench/5w/` (`result.txt`, `full_result.txt`, `top.txt`,
  `status_*.json`) and `/tmp/nano_bench/maxn/` (`slam_result.txt`,
  `full_result.txt`, `status_*.json`).
* Power mode confirmed before the MAXN pass: `nvpmodel -q` →
  `NV Power Mode: MAXN` (id 0), `nproc=4`, `online=0-3`, `scaling_max_freq`
  1479 MHz — versus `nproc=2`, `online=0-1` in the 5 W pass.
* `/tmp/nano_bench/full.log` inspected: `[start_all] backend: fastlio2`,
  `workspace: /home/nvidia/mx_ws (from FASTLIO_WS)`, `message package:
  livox_ros_driver2`, `loop closure: off`; no `ERROR`, no `Traceback` except the
  shutdown race in E.
* All Nano processes stopped afterwards (both passes): no `fastlio_mapping`,
  `rosmaster`, `rosbag`, `app.py` or `dem_service`; ports 5000/8765/8766/11311
  free; `nvpmodel` left in **MAXN**.
* Not done here: a full 967 s Nano replay (only 120 s SLAM-half and 90 s
  full-stack windows per mode), drift/gravity numbers on the Nano, loop closure
  enabled, or `jetson_clocks`.

---

# 2026-12-14 (later) — full-bag Nano run: FAST-LIO2 falls 6 min behind, the 200k queue hides it

Analysis only. **No code, config, launch file or binary was changed on either
machine; nothing was committed or pushed.** The evidence is the user's own
full-bag run on the Nano plus its artefacts, all of which are already on disk.

## What was run

`SLAM_BACKEND=fastlio2 ./scripts/start_all.sh <bag>` in
`~/sayooj/LiDARdashboard` on the Nano (`tegra-ubuntu`, 192.168.1.103), full
stack (Flask + live bridge + SLAM + DSM), loop closure off, Cloudflare tunnel
up, bag = `recording_204159` (`~/sayooj/sensor_recording/2026-12-08/
recording_204159/lidar_data/livox_20261208_204159.bag`): 967.5 s, 9,675
`/livox/lidar`, 193,505 `/livox/imu`. FAST-LIO2 from `~/mx_ws`
(`livox_ros_driver2`), run at 06:49–07:05 UTC.

Artefacts used (read-only):

| artefact | content |
| --- | --- |
| `~/mx_ws/src/FAST_LIO/Log/mat_pre.txt` | **5,874 rows**, one per registered scan (truncated per run) |
| `/api/status` timeline, 96 samples / 955 s | map/DSM/exporter counters |
| converter frame counter, 192 samples | frames delivered to FAST-LIO2 |
| `~/.ros/log/81c690ca-f78a-11f1-a420-5ca6e6305687/` | `master.log`, `rosout.log`, `slam_web_bridge-3.log`, `livox_pc2_to_custom-1.log` |

Local copies for analysis: `/tmp/opencode/nano_matpre/{mat_pre.txt,frames.txt,stats.txt}`.

## Measured result

| signal | value |
| --- | ---: |
| converter → FAST-LIO2 (`/livox/lidar_custom`) | **9,600 frames / 955 s = 10.05 Hz** (median interval 10.00, range 9.85–10.15, 0 zero-count intervals) |
| FAST-LIO2 registered (`mat_pre` rows) | **5,874** |
| bag time covered | **0.30 → 587.60 s of 967.5 s = 60.7 %** |
| effective registration rate | **6.15 Hz** (5,874 / 955 s) |
| wall cost per registered scan | **163 ms** (100 ms budget) |
| converter/bridge/exporter | not the limit: `dropped=0`, `queue=0` |

Trajectory/map at teardown: `map.points` 1,185,898, `map.tiles` 105,
`map.trajectory_points` 2,221 → **1,240 voxels/s** (bench MAXN 2,030/s, laptop
2,090/s), consistent with a 6 Hz feed, not a capped map.

## Root cause: backlog, not skipped scans

`mat_pre` interval statistics over the 5,874 rows:

| statistic | value |
| --- | ---: |
| median `dt` | **0.100 s** |
| max `dt` | **0.107 s** |
| intervals > 0.15 s | **0** |
| intervals > 0.5 s | **0** |

The rows are a **contiguous bag-time prefix** ending at t = 587.6 s, and
`No point, skip this scan!` appears **once** at startup. A frame-skipping
estimator would show `dt` = 0.2/0.3 s gaps; a lagging one does not. So the
remaining 3,726 frames were still **queued** at teardown:

```
3,726 × (~19,968 pts × 19 B ≈ 379 KB) ≈ 1.38 GB queued ≈ 373 s of bag lag
```

They fit because the subscriber queue is unbounded in practice:

```
slam_ws/src/FAST_LIO/src/laserMapping.cpp:845-848
  nh.subscribe(lid_topic, 200000, livox_pcl_cbk);
  nh.subscribe(imu_topic, 200000, imu_cbk);
```

Consequence: **the global map lags the bag by ~6 minutes and the last 39 % of the
walk is never mapped**, while every `/api/status` field (`slam.status: mapping`,
`pose_age_s` ≈ 0.1 s, `dropped: 0`, `queue: 0`) looks healthy. The live cloud is
unaffected (fed by `ros_bridge` from `/livox/lidar` directly), which is why the
dashboard appears fine.

## Estimate quality on the processed prefix was fine

| check | value |
| --- | ---: |
| \|g\| first / last | 9.8090 / 9.8090 m/s² |
| gravity drift over 587 s | **0.881°** |
| position z span | −0.661 … +0.660 m (1.32 m) |
| max inter-scan position jump | **0.079 m** |
| end pose | (2.64, −23.10, 0.62) m, agrees with the laptop run to 0.4–1.6 m over the same prefix |

So this is a **throughput/deadline** problem, not an estimator-quality problem.

## Why 163 ms/scan when the bench did 99 ms (MAXN) / 129 ms (5 W)

| run | ms/scan | ratio to this run |
| --- | ---: | ---: |
| this full-bag run | **163** | 1.00 |
| MAXN bench (§8, SLAM half, 2026-12-14) | 99 | 1.65× faster |
| 5 W bench (§8, SLAM half, 2026-12-14) | 129 | 1.26× faster |

It is slower than **either** measured mode, so "it was in 5 W" is not a
sufficient explanation. What is known and unknown:

* **known:** the full stack was running (Flask + DSM + bridge + exporter), not
  the SLAM half; the **Cloudflare tunnel was up** (`/tmp/lidar_cf_tunnel.log`
  06:50); the bag is read from the SD card at 5.28 MB/s while the map/DSM write
  to the same card.
* **not recoverable:** the power mode of that run. `journalctl` holds no
  `nvpmodel` records for the window (it was changed afterwards; the Nano now
  reports MAXN, `nproc=4`, `online=0-3`).
* Therefore the honest conclusion is "low-power mode and/or full-stack
  contention", not a single identified cause. The measurement that would settle
  it is the same bag with `nvpmodel` pinned and `top` sampled.

## Proposed (NOT implemented)

1. **`logs/` metrics capture, automatic.** `start_all.sh` starts a 1 Hz sampler
   writing `logs/run_<timestamp>/`:
   * `/api/status` JSON per second (`cloud.*`, `slam.*`, `map.*`, `dem.*`);
   * per-process CPU %/RSS/swap from `/proc` (`fastlio_mapping`, converter,
     bridge, exporter, Flask, `dem_service`);
   * `nvpmodel -q`, `nproc`, `/sys/devices/system/cpu/online`, governor;
   * FAST-LIO2 backlog = converter frames − `mat_pre` rows, and `mat_pre` Hz over
     sliding windows, with the path resolved via `scripts/fastlio2_ws.sh`
     (never hardcoded — laptop is `~/pdal_dem/fastlio_ws`, Nano `~/mx_ws`);
   * end-of-run summary:
     `FAST-LIO2 processed 5874 of 9600 scans (61.2 %), mean 163 ms/scan, backlog 373 s`.
2. **Bound the FAST-LIO2 input queue** (`laserMapping.cpp:845-848`, currently
   `200000`) to a few messages so drops are **logged** instead of hoarded. This
   does not make the Nano faster; it makes the shortfall observable and caps the
   ~1.4 GB of stale scans on a 3.9 GB board.
3. Only then, if a full-stack Nano run is still below 10 Hz at MAXN, tune the
   estimator (`point_filter_num`, `max_iteration`) or move long sessions to the
   laptop.

Nothing above was applied: the queue is still 200000, there is no `logs/`
sampler, and no Nano binary or config was touched.

## How to reproduce the check

```bash
source scripts/fastlio2_ws.sh
ws="$(fastlio2_find_workspace "$PWD")"
python3 - "$ws/src/FAST_LIO/Log/mat_pre.txt" <<'PY'
import sys, numpy as np
t = np.loadtxt(sys.argv[1], usecols=0); dt = np.diff(t)
print("rows", len(t), "bag_t %.1f s" % t[-1],
      "median_dt %.3f s" % np.median(dt),
      "gaps>0.15s", int((dt > 0.15).sum()))
PY
rostopic hz /livox/lidar_custom -w 100    # input rate, same window
```

`mat_pre` span stopping early **with no gaps** = backlog (queue). **With gaps** =
frame skipping. Different fixes.

## Limits

* Single run, single bag; no `top` capture from that run, so the CPU split is
  inferred, not measured.
* The run's power mode is unknown (see above).
* The 1.38 GB backlog figure is computed from the CustomMsg size (19 B/point ×
  ~19,968 points) and the delivered-frame counter, not read from process RSS.
* Machine-readable copies: `/tmp/opencode/nano_matpre/` (`mat_pre.txt` 5,874
  rows, `frames.txt`, `stats.txt`).

---

# 2026-12-15 — standalone recording mode (`scripts/start_record.sh`)

## Goal

A recording mode that is **separate from the dashboard**: Livox driver +
FAST-LIO2 + one recorder node, writing chunked PCD/IMU/odometry data to disk on
both the laptop and the Jetson Nano. No Flask, no WebSocket bridge, no DSM, no
map exporter, no RViz, no cloudflared tunnel, and never the `builtin` ICP
backend. The user runs the physical Nano test; everything below was validated
on the laptop without a sensor through the explicit `--replay` path.

## Files (all new; no existing script, config or launch file was modified)

| File | Role |
| --- | --- |
| `scripts/start_record.sh` | Entry point: args/profile/session dir, driver or `--replay` input, roslaunch, backend verification, recorder, watchdog, ordered shutdown, summary, permission fix |
| `slam_ws/src/lidar_slam_bridge/launch/mid360_record.launch` | Converter + `laserMapping` only, same config/params as `mid360_slam_web.launch`; adds an `imu_topic` arg that also overrides `common/imu_topic` |
| `.../scripts/record_core.py` | ROS-free core: PCD stream writer, CSV writers, bounded queue, session/index/health bookkeeping, `/proc` samplers. Importable by Python 3 so the tests need no ROS |
| `.../scripts/record_session.py` | Python 2 rospy node: subscribes `/cloud_registered`, `/livox/imu`, `/Odometry`, writer + health threads, clean shutdown, `session.json` |
| `tests/test_record_session.py` | 17 unit tests (PCD header/body, queue drops, chunk rollover, CSV formats, health, metadata) |

`scripts/start_record.sh` is mode 755; the recorder writes 777 directories and
666 files, and `chown`s the topmost directory it created back to `$SUDO_USER`
when started with `sudo` (otherwise a root run would own `~/sayooj/...`).

`git status` shows only these five untracked files plus the pre-existing
`M slam_ws/src/FAST_LIO` (Release-build fix) and `M tools/nano_bench_fullbag.sh`.
Nothing was committed or pushed.

## Commands

```bash
# field path, laptop
./scripts/start_record.sh --live

# field path, Jetson (uses the nano profile: ~/mx_ws, livox_ros_driver2)
./scripts/start_record.sh --nano --live

# add a raw rosbag of /livox/lidar, /livox/imu, /Odometry to the session
./scripts/start_record.sh --live --bag

# no sensor attached: replay a bag through the exact same path
./scripts/start_record.sh --replay /path/to/livox.bag

# options
--chunk-seconds N (default 60)  --queue-size N (default 40)
--min-free-gb G (default 1.0)   --session-root DIR
--laptop | --nano | --profile=NAME   -h | --help
```

Exit codes: `0` clean stop, `130` Ctrl+C, `143` SIGTERM, `1` recording failure,
`2` bad invocation / missing dependency / failed preflight. 130/143 still mean
the data was finalized — read the `RESULT` line.

Environment: `LIDAR_PROFILE`, `FASTLIO_WS`, `LIDAR_TOPIC`, `IMU_TOPIC`,
`LIDAR_QUEUE_SIZE` (3), `LIDAR_BUFFER_SIZE` (3), `IMU_QUEUE_SIZE` (200000),
`RECORD_CHUNK_SECONDS/QUEUE_SIZE/MIN_FREE_GB/ROOT`,
`RECORD_REPLAY_SECONDS`, `RECORD_STOP_TIMEOUT` (30), `RECORD_DRIVER_TIMEOUT`
(90), `SLAM_LIDAR_TIMEOUT` (120), plus the `LIVOX_*` variables forwarded to
`scripts/start_live.sh`.

## What a session contains

`~/sayooj/sensor_recording/<YYYY-MM-DD>/<HH-MM-SS>/` (never reused; a new
`HH-MM-SS` per invocation):

| File | Content |
| --- | --- |
| `chunk_NNNN.pcd` | Binary PCD, `x y z intensity` float32, `frame_id camera_init`, no downsampling. Written streaming to `.tmp`, renamed at close with the real `POINTS` count in the header |
| `chunk_NNNN_imu.csv` | `stamp_ros_s,host_stamp_s,acc_x_g,acc_y_g,acc_z_g,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s` |
| `chunk_NNNN_odom.csv` | `stamp_ros_s,host_stamp_s,x_m,y_m,z_m,qx,qy,qz,qw` + the six twist components as published |
| `index.csv` | one row per closed chunk; `scans_processed` and `dropped_scans` are literal `n/a` (FAST-LIO2 does not report them, so they are never invented) |
| `health.csv` | 1 Hz `cpu_pct, mem, cpu_temp_c, cpu_freq_mhz, disk_free_gb, queue_len, dropped_*, fastlio_lag_s, cloud_hz, imu_hz, odom_hz, recording_active` |
| `session.json` | schema, platform/profile, power mode, `slam.*` (binary path, build type, message package, topics, verified message types), `sensor.*` (driver, config, extrinsics), `pcd/units/timestamp_conventions`, git commit/branch/dirty, runtime summary and final `status` |
| `recording.log`, `recorder.stdout.log`, `slam.log`, `driver.log`, `roscore.log` | logs |
| `raw_livox_HHMMSS.bag` | only with `--bag` |

**Units are documented, never converted.** Livox publishes acceleration in **g**
(`lidar_imu_data_queue.h`: `Unit:g`) and gyro in rad/s; the CSV keeps those
values verbatim. Position is metres in `camera_init`; `nav_msgs/Odometry.twist`
is normally zero because FAST-LIO2 does not populate it, and `session.json`
says so.

Chunking is driven by the **LiDAR stamp** (`/cloud_registered` header stamp):
a scan belongs to the chunk its stamp falls in, so no message is lost at a
rollover and a chunk boundary never splits a scan. IMU/odometry rows are
appended to the currently open chunk. `fastlio_lag_s` is left blank when
`|now - lidar_stamp| > 3600 s` (bag-time or unsynchronized sensor clocks), so
the column never shows a bogus multi-hour number.

## Safety and verification built into `start_record.sh`

* Refuses `SLAM_BACKEND=builtin` and any backend other than FAST-LIO2.
* Resolves the FAST-LIO2 workspace through `scripts/fastlio2_ws.sh`, then
  verifies the **running** `/laserMapping` binary path, that it is the one in
  that workspace, that exactly one instance runs, and the real types of
  `/cloud_registered`, `/livox/imu`, `/Odometry` before a single byte is written.
* Reuses an already-running rosbag/rosmaster/driver instead of starting a
  duplicate; a second live stack is not started.
* Bounded queue (default 40 messages) with counted drops per topic; drops are
  written to `session.json`, `health.csv` and the log, never silently ignored.
* Disk watchdog stops the recording below `--min-free-gb`.
* SIGINT/SIGTERM path: rosbag finalized first, then the recorder (SIGINT,
  flush + header rewrite + rename), and only then FAST-LIO2/driver/roscore are
  killed. A failure still finalizes, keeps completed chunks, and reports
  `RESULT: FAILED`.
* Nano 5 W mode is detected and warned about (7.7–8.5 Hz measured), but the
  power mode is never changed by the recorder.

## Laptop validation performed (no sensor)

`--replay` is **validation only**: it runs `rosbag play --quiet
--bags=<file> --topics /livox/lidar /livox/imu` and feeds the identical
converter → FAST-LIO2 → recorder path. Nothing about it is used in the field
path.

* `python3 -m unittest tests.test_record_session -v` → **17 OK**.
  Regressions: `tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm` →
  **57 OK**, `python2 tests/test_loop_closure.py` → 1 OK.
  `python2 -m py_compile` and `python3 -m py_compile` (core) clean; `bash -n`
  clean.
* Run A (75 s replay, 60 s chunks): 1 chunk, 581 scans, 2,931,643 points,
  11,624 IMU, 581 odom, `0` queue drops; PCD header `POINTS` matched the body
  exactly (2,931,643 × 16 B + 218 B header); all CSV headers correct; dirs 777,
  files 666; `status: complete`.
* Run B (20 s chunks + `--bag`, stopped with SIGTERM): 4 chunks
  (200/193/200/65 scans), 3,347,465 points, 658 scans, 13,147 IMU, 659 odom;
  `raw_livox_164301.bag` written; shutdown order "rosbag stopped" → "recorder
  stopped cleanly" → `RESULT: OK`; every chunk `complete`; no `.tmp` left.
* Run C (true SIGINT from a Python parent, i.e. Ctrl+C): exit `130`,
  `RESULT: OK`, chunk finalized, `status: complete`.
* Run D (SIGINT, metadata re-check after the fixes below): `session.json`
  reports `extrinsics_T_lidar_in_imu_m = "-0.011, -0.02329, 0.04412"`,
  `extrinsics_R = "1, 0, 0, 0, 1, 0, 0, 0, 1"`, `recording.replay.bag/seconds`,
  `sensor.driver = "no driver (validation replay, ...)"`, `errors: []`.
* `index.csv` review: `scans_processed` and `dropped_scans` are `n/a` in every
  row, `status/reason` (`interval`, `rospy shutdown`) are meaningful.

Bugs found and fixed during this validation:

1. PCD header written as `str` under Python 3 (tests only) — now bytes, and the
   length check uses the encoded header.
2. Truncated `PointCloud2` payloads were not detected — the required length is
   now `max(offset + (count-1)*point_step + itemsize, count*point_step)`.
3. `yaml_block` used `sed -n "/key:/,/]/p"`; GNU sed never tests the end address
   on the start line, so the single-line `extrinsic_T` block swallowed
   `extrinsic_R` and `session.json` reported the rotation as the translation.
   Replaced with an awk bracket walker.
4. `sensor.driver` was hard-coded to `livox_ros_driver2` (wrong on the laptop)
   and claimed a config file during replay; now derived, and replay mode is
   recorded explicitly.
5. `fastlio_lag_s` printed `590330` for bag-time stamps (~7 days) — blanked
   beyond the 3600 s guard.
6. Exit-code documentation now covers 130/143.

## Known limitations / caveats

* `--replay` is a validation aid, not a supported recording workflow; it plays
  only `/livox/lidar` and `/livox/imu` and the run stops when the bag ends.
* With `--bag` on this 4-core laptop, run B dropped 215 of 14,679 messages
  (198 IMU, 8 odom, 9 cloud) while `rosbag record` wrote the same topics from
  the same SD disk. Drops are counted and reported; raising `--queue-size` is
  the mitigation. Run A/C/D without `--bag` dropped nothing.
* `scans_processed` / `dropped_scans` are `n/a` by design: FAST-LIO2's input
  queue (default 3, oldest dropped) is not observable from outside, so those
  counters cannot be measured honestly. The exported chunk data is complete
  for what FAST-LIO2 actually published.
* FAST-LIO2 registered ~5,000 points per scan here (`point_filter_num: 3`,
  `blind: 0.5`); a 20 s chunk is ~1 M points / ~14 MB, so 60 s chunks are
  ~40 MB. A 10-minute session is ~400 MB of PCD plus ~1.4 GB if `--bag` is
  also used.
* On the Nano, 5 W mode registers 7.7–8.5 Hz instead of 10 Hz (see the
  2026-12-14 sections); the recorder warns but does not change the power mode.
* `kill -INT` on a script started with `&` from a non-interactive shell is
  ignored by bash (async jobs start with SIGINT ignored). That is a test-harness
  artifact, not a script bug — a real Ctrl+C or a Python-parent SIGINT works.
* Not validated here: the physical sensor, the Nano, `--nano` profile in a real
  run, and a full-length session (only 75 s / 73 s / 30 s replays).

## First physical validation (user, on the Nano)

```bash
cd ~/sayooj/LiDARdashboard
git status                       # expect the 5 new files, nothing else
sudo ./scripts/start_record.sh --nano --live
# in another shell:
ls -l ~/sayooj/sensor_recording/$(date +%F)/*/
rostopic hz /cloud_registered /livox/imu /Odometry
# Ctrl+C in the first shell, then read:
grep -E 'RESULT|status|chunks' -A2 ~/sayooj/sensor_recording/$(date +%F)/*/recording.log
```

Check in `session.json`: `slam.binary` = `~/mx_ws/devel/lib/fast_lio/...`,
`slam.message_package` = `livox_ros_driver2`, `status: complete`,
`errors: []`; and that the last chunk's `POINTS` header matches its file size.

---

# 2026-12-15 (later) — recording hardening before the first Nano field test

Scope: `scripts/start_record.sh`, `record_core.py`, `record_session.py`,
`mid360_record.launch`, `scripts/start_live.sh`, `tests/test_record_session.py`.
No DSM, dashboard, WebSocket, FAST-LIO2 parameter, extrinsic or Nano
power-mode change. Nothing committed or pushed.

## The three review issues, verified in code then fixed

1. **One shared queue starved the cloud stream.** `BoundedEventQueue` had a
   single FIFO; 200 Hz IMU filled it and 10 Hz `/cloud_registered` messages
   were the first thing dropped. Replaced by `MultiStreamQueue`:
   independent capacities, independent overflow counters, per-stream
   high-water marks, rotating round-robin dequeue (no stream can starve
   another). Defaults from `--queue-size N` (base 40): imu `100N` (4000),
   odom `10N` (400), cloud `max(4, N/2)` (20), input 200. `--queue-imu`,
   `--queue-odom`, `--queue-cloud` override individually.
2. **No measured input vs processed count.** Added a lightweight
   `rospy.AnyMsg` subscriber on the raw LiDAR topic that parses only
   `seq + header.stamp` (`header_stamp_from_serialized`, 12 bytes, payload
   never deserialised). `index.csv` now has `registered_scans` **and**
   `input_scans` and `registered_pct`. `scans_processed`/`dropped_scans` stay
   literal `n/a` with a reason: FAST-LIO2's internal queue is not observable
   from outside, so those counters cannot be measured honestly. A `/rosout`
   subscriber counts `/laserMapping`'s own `No point, skip this scan`,
   `lidar buffer full`, `lidar loop back` at session level.
3. **Lag was not same-clock-domain.** `LagTracker` reports
   `latest raw LiDAR input header.stamp - latest /cloud_registered
   header.stamp`, both sensor/bag clock (host clock never used). Backward
   jump > 2 s on either side (or forward > 600 s) drops the pairing and counts
   a reset; `|lag| > 600 s` is reported invalid instead of a bogus number.
   Recorded at ~1 Hz in `health.csv` (`fastlio_lag_s`, `lag_valid`,
   `lag_resets`). Steady state is ≈ −0.1 s because FAST-LIO2 stamps
   `/cloud_registered` at scan **end** while the input counter sees scan
   **start** — this is documented, not an error.

## Other changes

* **Timestamp chunking with a reorder window.** Chunks are indexed by sensor
  stamp (`origin = first cloud stamp`, `chunk k = [origin + k·cs, +cs)`), not
  arrival order. A chunk stays open `--reorder-seconds` (default 5 s) after
  its end so delayed IMU/odometry still lands in its own chunk; beyond that a
  row is attributed to the oldest open chunk and counted `late_imu`/
  `late_odom` (kept, never silently dropped). Rows before the first cloud are
  buffered (`PENDING_LIMIT = 50000`, overflow counted) and flushed once the
  origin exists. At most `max_open_chunks = 4` chunk files are open; chunk
  index gaps are counted in `chunks_skipped`.
* **Live preflight, before the session dir is created, never kills anything:**
  refuses if `rosbag play` is running, if `/use_sim_time` is true, or if
  `/livox/lidar` is published by a node whose name does not contain `livox`.
  Bug found and fixed here: Ubuntu 18.04's **mawk 1.3.3 silently fails to
  match the `[[:space:]]` POSIX class**, so the publisher parser matched
  nothing and the check passed every publisher. The parser now matches on the
  first field (`$1 == "*"`); `grep -E`/bash `case` uses of `[[:space:]]` are
  unaffected.
* **Minimal sudo / normal-user run.** `start_live.sh` uses `priv()` (`sudo -n`
  or direct if root) only for the sensor network setup. Running
  `start_record.sh` as root still works but warns and `chown`s the new session
  to `$SUDO_USER` immediately, so files are the invoking user's. Dirs 777,
  files 666.
* **Direct CustomMsg input, opt-in and verified.** `--input-format
  auto|pointcloud2|custommsg` (`--custommsg`/`--pointcloud2` aliases). `auto`
  keeps the proven converter. `--custommsg` is refused early unless the
  FAST-LIO2 build's message package is `livox_ros_driver2`. After the topic is
  live, `start_record.sh` reads the real `rostopic type` and picks
  converter vs direct; an explicit request that contradicts the publisher or
  the build is refused (no silent fallback). `start_live.sh` gained
  `LIVOX_XFER_FORMAT` (0/1/2, validated) forwarded to the driver launch.
* `session.json` schema is `lidar_record_session/2` and records queues,
  reorder window, input-counter method, lag semantics, FAST-LIO2 events and
  the resolved launch args.

## What was measured (laptop `--replay`, no sensor)

* `python3 -m unittest tests.test_record_session` → **41 OK**; regressions
  `tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm` → **57 OK**;
  `python2 tests/test_loop_closure.py` → 1 OK; `py_compile` py2/py3 and
  `bash -n scripts/*.sh` clean.
* End-to-end replay of `/tmp/opencode/rec120.bag` (120 s, `--chunk-seconds 10`):
  exit 0, **11 chunks**, 5,077,478 points, **1016 registered / 1016 input
  (100.0 %)**, 20,318 IMU, 1016 odom, late 0/0, 0 queue drops, lag −0.100 s
  valid, `/rosout` `skip_no_point=1`, every PCD `POINTS` == body, all CSV
  headers correct, files 666 / dirs 777, `session.json` complete.
* Live preflight: fake `rosbag play` → exit 2, no session dir; `/use_sim_time
  true` → exit 2, no session dir; **unexpected publisher → exit 2, no session
  dir, nothing killed** (after the mawk fix).

## Limitations

* **No physical sensor and no Jetson run.** All validation is laptop
  `--replay`.
* The laptop FAST-LIO2 build is `livox_ros_driver`, so `--custommsg` is
  correctly refused here; the converter path is what was exercised. The Nano
  build (`livox_ros_driver2`, `~/mx_ws`) supports `--custommsg` but it was
  **not** tested.
* One replay chunk showed `107.1 %` registered: cloud is stamped at scan end
  and the input counter at scan start, so in a 10 s boundary window one scan
  can straddle. Whole-session totals are 100 %.
* `scans_processed`/`dropped_scans` remain `n/a` by design (not observable).

---

# 2026-12-15 (latest) — live messages + `final_report.txt`, Nano live test PASS, timestamp semantics

## Commit state (laptop `~/rviz_web_app`, branch `main`)

- `6207e3e` "15.3 live recording messages, warnings and final_report.txt" is
  **local HEAD, ahead of `origin/main` by 1** (pushed failed earlier:
  `fatal: could not read Username for 'https://github.com'` — no credential
  helper / `gh`). `ed035c7` "nano test done" is the parent. Working tree only
  shows `M slam_ws/src/FAST_LIO` (Release-build fix, not committed here).
- Nano repo `~/sayooj/LiDARdashboard` already reported `main @ 6207e3e7729d`
  in its recording session metadata, so the Nano has the same commit.

## What `6207e3e` contains

- `scripts/start_record.sh`
  - prints the banner only after the first chunk file exists:
    `RECORDING STARTED - data is going to disk. You can move the sensor now...`
  - 30 s progress line includes scans (`registered/input`) and FAST-LIO2 lag;
  - edge-triggered warnings: queue overflow, 0 Hz input/cloud/IMU, lag > 0.5 s,
    lag resets, FAST-LIO2 skips/buffer drops, CPU > 80 °C, low disk;
  - `summary()` calls `write_report()` (via `lidar_python3` or `python3`).
- `scripts/record_report.py` (new, Python 3, no deps): writes
  `final_report.txt` into the session dir (`--write`). Contains header/verdict,
  CHECKS table (PASS/WARN/FAIL/INFO), DETAILS, PER CHUNK table and
  `HOW TO READ THIS REPORT`. Rates = median of non-zero 1 Hz health samples.
  Verdict = FAIL if any FAIL, else WARN if any WARN, else PASS.
- `tests/test_record_report.py` (new, 5 tests). Total recording tests
  `tests.test_record_report tests.test_record_session` → **46 OK**.
- Replay check (50 s, 20 s chunks): banner shown, report PASS.
- A laptop live session (`~/sayooj/sensor_recording/2026-12-15/18-41-56`,
  4 chunks, 13,401,345 pts, 2311/2312 scans 99.96 %) got `final_report.txt`
  PASS.

## Nano live test (new Nano IP `192.168.1.105`, user `nvidia` / `nvidia`)

- SSH: `sshpass -p nvidia ssh nvidia@192.168.1.105`; repo
  `~/sayooj/LiDARdashboard`; repo had `6207e3e`; `eth0` `10.77.77.5/24`,
  sensor `10.77.77.193` reachable; power mode MAXN.
- First attempt `14-20-40` produced **no chunks**: user pressed Ctrl+C at
  14:21:11 after ~12 s idle wait (driver config OK at 14:20:59). Not a bug:
  the driver needed ~100 s after power-up before first LiDAR frames
  (`eth0` link came up 14:20:42). Wait loop prints "(up to 90s)" but really
  runs up to ~4 min (90 iterations of `timeout 2 rostopic echo` + sleep).
  A future fix could correct that text; not changed.
- Successful session `~/sayooj/sensor_recording/2026-12-15/14-23-33`
  (`--nano --live`, stopped by user Ctrl+C at 14:28:27, 160.9 s):
  `final_report.txt` = **PASS**, status complete, 0 errors.
  - 3 chunks, 6,347,798 pts; PCD header `POINTS` == body size for all 3;
    CSV row counts == index; timestamps monotonic; 0 skipped chunks.
  - 1,598 input scans, 1,599 registered (100.06 %, normal scan-start vs
    scan-end stamping), LiDAR 10.00 Hz, FAST-LIO2 10.00 Hz, odom 10.00 Hz,
    IMU 201 Hz, max IMU gap 0.006 s.
  - Queue drops 0 (cloud/imu/odom/input), late rows 0/0, queue maxima
    4/98/4 out of 20/4000/400.
  - FAST-LIO2 lag steady -0.10 s, max 0.00 s, 160 valid, 0 resets; events
    skip=1 buf=0 loop=0.
  - Disk 13.0 GB free end, CPU temp 50 °C peak, CPU 88 % peak / 68 % mean,
    mem 59 %; FAST-LIO2 release from `~/mx_ws`, `livox_ros_driver2`, MAXN.
- Known cosmetic bug seen in the log: `WARNING: no chunk file appeared within
  30 s` fired even though chunk 0 opened at 14:25:46 (same second as recorder
  start). The check runs before it notices the new file. Not fixed.

## Definitions confirmed with user (report fields)

- **Queue drops**: recorder keeps incoming messages in bounded per-topic
  queues (cloud/imu/odom/input). When a queue is full the oldest message is
  removed and counted as a drop → lost scan/IMU samples. 0 is required.
- **FAST-LIO2 lag**: latest raw LiDAR input header stamp minus latest
  `/cloud_registered` header stamp (same sensor/bag clock). Steady ≈ -0.10 s
  is normal because input is stamped at scan start and FAST-LIO2 stamps the
  registered cloud at scan end (scan takes ~0.1 s). Positive growing lag =
  FAST-LIO2 cannot keep up.

## IMU/odometry CSV timestamp columns (verified on Nano)

- `stamp_ros_s` = `msg.header.stamp` from the LiDAR driver. On the Mid-360
  without GPS/PTP sync (`time_type == kTimestampTypeNoSync`),
  `livox_ros_driver2/src/comm/pub_handler.cpp::GetEthPacketTimestamp` returns
  `std::chrono::high_resolution_clock::now()` — i.e. the **Nano OS clock at
  packet receive**. It is NOT a Livox internal clock. The LiDAR point cloud
  base time is the same receive-stamp; per-point offsets are relative.
- `host_stamp_s` = `rospy.get_time()` when the recorder callback receives the
  message (wall clock; ROS clock is wall clock, `/use_sim_time` is false).
- So both columns are the Nano OS epoch time and differ only by the
  driver→ROS→recorder transport delay (~1–2 ms; first session row:
  `stamp_ros_s` 1797324946.92685 vs `host_stamp_s` 1797324946.92861).
- Values are Unix epoch seconds: `1797324946.927` = 2026-12-15 14:25:46 IST.
  `health.csv` has an `iso_time` column for readable time; convert with
  `date -d @<stamp>`.

## Next

- User has "a big task" pending; no work started yet.

---

# 2026-12-15 (later) — `start_record.sh` opens the stripped-down live web UI

## Scope

Recording mode now also starts the old web UI in **live-only** mode:
local URL, same-LAN URL and Cloudflare Quick Tunnel URL are printed in the
terminal/log.  No GLOBAL MAP and no DSM: no map exporter, no map ingest
(port 8766), no DSM worker, no map/DSM WebSockets.  Live cloud views
(front/back/left/right/top/free), colour mode and max-points are unchanged.
`--no-web` (or `RECORD_NO_WEB=1`) disables the web UI; `NO_TUNNEL=1` disables
Cloudflare.

## Files changed

- `scripts/start_record.sh`
  - new `--no-web`, env `LIDAR_WEB_PORT` (5000), `LIDAR_WEB_HOST` (0.0.0.0),
    `LIDAR_INGEST_PORT` (8765), `NO_TUNNEL`;
  - preflight checks Python 3 + `flask`/`flask_sock` and free web/ingest
    ports before creating the session directory;
  - starts `webapp/app.py --live-only` after roscore, waits for
    `/api/status`, prints local + LAN (default-route IP) URLs, starts
    `watch_tunnel_url` to print the Cloudflare URL when ready;
  - starts `ros_bridge.py` on the raw `sensor_msgs/PointCloud2` topic via
    `rosrun lidar_web_bridge` (ROS_PACKAGE_PATH now includes `ros_pkg`);
  - if input is CustomMsg (not PointCloud2), warns that the web live view
    cannot read it and skips the bridge;
  - shutdown order: recorder -> web watcher/bridge/Flask -> FAST-LIO2 ->
    driver/roscore; `disown` avoids shell "Terminated" messages;
  - fixed `ls` check for first chunk (false 30 s warning when only `.pcd`
    or `.pcd.tmp` existed): uses `compgen -G`.
- `webapp/app.py`
  - `--live-only`: skips `MapIngestServer` (no port 8766), passes
    `live_only=True` to the template, prints live-only banner lines.
- `webapp/templates/index.html`
  - `body.live-only` + `data-live-only="1"`; hides SLAM/Global Map/DSM
    cards, DSM tab, global map mode button, map controls, SLAM/map HUD;
    Dashboard subtitle/endpoints adapt.
- `webapp/static/css/style.css`
  - `.live-only` hide rules.
- `webapp/static/js/app.js`
  - `LIVE_ONLY` flag: does not connect `/ws/map` or `/ws/dem`, skips map/dem
    rendering, skips creating `DemViewer`, guards tabs/mode controls.

## Verified (laptop, no sensor)

- `bash -n scripts/start_record.sh`, `node --check app.js/viewer.js`,
  `python3 -m py_compile webapp/app.py` — clean.
- `python3 -m unittest tests.test_status_lag tests.test_dsm
  tests.test_slam_voxel tests.test_eval_dsm tests.test_record_report
  tests.test_record_session` -> 112 tests OK.
- Replay (`/tmp/opencode/rec120.bag`, `--replay`, 20–35 s):
  - live bridge: `/api/status` showed `lidar_active=True`,
    `bridge_connected=True`, `fps=10.07`, `points=19968`, frames counted;
  - `/ws/points` returned HTTP 101 and a binary frame;
  - port 8766 NOT listening;
  - `NO_TUNNEL=1`: printed local + LAN URLs, `report verdict PASS`;
  - tunnel ON: watcher printed `https://...trycloudflare.com` ~11 s after
    start; no cloudflared/Flask/ROS processes left after exit;
  - false `WARNING: no chunk file appeared within 30 s` gone; `RECORDING
    STARTED` banner printed; no `Terminated` line.
- NOT verified: actual sensor/Nano run of this web-integrated mode; browser
  visual check (only HTML/JS/CSS and API/WebSocket tested).

---

# 2026-12-17 - GPS logging in standalone recording (`start_record.sh --nano --live`)

## Goal

`scripts/start_record.sh` in live mode now also records GPS for the whole
session through gpsd, reusing the SBAS-watch approach from
`tools/sbaswatch.py` (gpsd on localhost:2947, `?WATCH={"enable":true,"json":true,"nmea":true};`).
The GPS files are **not chunked**: one `gps_raw.nmea` and one `gps.csv` per
session folder, covering the entire recording.  No packages were installed, no
gpsd/system config was changed.

## Files changed

- `scripts/record_gps.py` (new, executable, Python 3.6+, stdlib only)
  - connects to gpsd (default `localhost:2947`, overrides `--host/--port` or
    `GPSD_HOST/GPSD_PORT`), reconnects with a log line if gpsd drops;
  - writes every raw NMEA sentence to `gps_raw.nmea` verbatim (one sentence
    per line, flushed as received);
  - writes one `gps.csv` row per GGA fix, flushed per row;
  - handles SIGINT/SIGTERM: flushes any pending fix, closes both files and
    logs a summary (`N fixes, N GGA, N raw NMEA sentences, N reconnect(s)`).
- `scripts/start_record.sh`
  - starts `record_gps.py` in `--live` mode right after the session directory
    is created (before roscore), logging to `$SESSION/gps.log`; uses the
    profile's Python 3 (`lidar_python3`, fallback `python3`);
  - skipped in `--replay` (validation only); disable with `--no-gps` or
    `RECORD_NO_GPS=1` (validated 0/1);
  - GPS failure is non-fatal: if gpsd is unavailable the logger logs why and
    retries; the LiDAR recording continues.  A missing `record_gps.py` or
    Python 3 only logs a warning;
  - shutdown sends SIGTERM to the GPS logger and waits up to 5 s (KILL after),
    logs `gps stopped`;
  - recording summary prints `gps : N fixes, M raw NMEA sentences (gps.csv, gps_raw.nmea)`;
  - session layout/help documents the new files and `--no-gps` / `RECORD_NO_GPS`.
- `AGENTS.md` - this section.

## Session files and `gps.csv` columns

Whole-session files next to the chunked PCD/IMU/odom files (same 666 mode):

- `gps_raw.nmea` - raw NMEA sentences from gpsd for the entire duration.
- `gps.csv` - one row per GGA fix.  Columns:
  1. `host_receive_s` - host Unix epoch seconds when the GGA was received (`time.time()`, ms resolution, same clock domain as the IMU/odom `host_stamp_s`).
  2. `gps_utc_time` - GPS UTC time, ISO 8601 (`YYYY-MM-DDTHH:MM:SS.sssZ`) from GGA time + ZDA/RMC date.
  3. `gps_utc_s` - GPS UTC epoch seconds (for numeric alignment with host time).
  4. `latitude_deg`, 5. `longitude_deg` - decimal degrees, N/E positive, S/W negative.
  6. `altitude_msl_m` - height above sea level (GGA field 9, metres).
  7. `geoid_separation_m` - geoid separation (GGA field 11, metres).
  8. `fix_quality` - GGA field 6: 0 no fix, 1 GPS, 2 SBAS/DGPS corrections applied, etc.
  9. `fix_mode` - `2D` / `3D` from GSA field 2 (fallback gpsd TPV mode); blank for no fix.
  10. `satellites_used` - satellites in solution (GGA field 7).
  11. `hdop` - horizontal DOP (GGA field 8, fallback GSA HDOP).
  12. `vdop` - vertical DOP (GSA field 17, fallback SKY `vdop`).
  13. `epx_m`, 14. `epy_m`, 15. `epv_m`, 16. `ept_s` - gpsd TPV error estimates: longitude, latitude, altitude (m) and time (s).  Empty if no TPV is available.
  17. `sbas_prn`, 18. `sbas_system`, 19. `sbas_snr_dbhz`, 20. `sbas_used` - strongest SBAS satellite seen in gpsd SKY with PRN >= 120, signal (ss) > 0, and its PRN, system name (GAGAN/MSAS/EGNOS/WAAS/SDCM, same table as `tools/sbaswatch.py`), SNR and gpsd `used` flag (`yes`/`no`).  Blank when no SBAS satellite has signal.

Note: gpsd usually reports SBAS `used:false` even when the receiver is applying
SBAS corrections; `fix_quality=2` is the indicator that differential/SBAS
corrections are applied.  If several SBAS satellites are locked, the strongest
SNR is recorded.

## Commands

```bash
# normal field run (GPS recorded automatically; web UI unchanged)
sudo ./scripts/start_record.sh --nano --live

# disable GPS logging (or set RECORD_NO_GPS=1)
sudo ./scripts/start_record.sh --nano --live --no-gps

# inspect the session afterwards
tail -3 ~/sayooj/sensor_recording/<date>/<time>/gps.csv
head -3 ~/sayooj/sensor_recording/<date>/<time>/gps_raw.nmea
cat ~/sayooj/sensor_recording/<date>/<time>/gps.log
```

Expected session log lines: `gps: logging to .../gps_raw.nmea and .../gps.csv`
then `gps: gpsd stream is flowing`; at shutdown `gps stopped`; summary
`gps : ... fixes, ... raw NMEA sentences`.  If gpsd is down the log shows
`WARNING: gps: gpsd has not sent data yet` and the LiDAR recording proceeds.

## Verification (on Nano, 2026-12-17)

- `python3 -m py_compile scripts/record_gps.py` and `bash -n scripts/start_record.sh` clean.
- Standalone 4 s run of `scripts/record_gps.py` against the live gpsd on Nano:
  60 raw NMEA sentences and valid CSV rows with real values (quality 2, 3D,
  HDOP 0.81, VDOP 1.2, epx/epy/epv/ept 2.085/2.208/6.785/0.005, SBAS PRN 128
  GAGAN...); gpsd connection and clean SIGTERM close confirmed.
- Integration run of `scripts/start_record.sh --nano --live --no-web` with the
  LiDAR sensor disconnected (`eth0` DOWN, so the run stopped at the input
  driver): GPS start/shutdown worked end to end before the expected sensor
  error - `gps.csv`, `gps_raw.nmea`, `gps.log` created, `gps stopped` logged,
  summary showed 16 fixes / 121 raw NMEA sentences, files mode 666, no leftover
  ROS/GPS processes.
- Not re-run end-to-end with the sensor connected (sensor/eth0 was DOWN during
  this check); the GPS path itself was exercised against the live gpsd and the
  start/shutdown hooks were exercised through `start_record.sh`.
- Changes are in the working tree (not committed); push from the Nano.

## Startup confirmation (same day)

`start_record.sh` now waits briefly (up to 5 s) for the first GPS fix after
starting the logger and prints a clear confirmation next to the LiDAR lines:

```
[record] gps: logging to .../gps_raw.nmea and .../gps.csv (gpsd localhost:2947, log: gps.log)
[record] gps: GPS is UP - gpsd connected, 2 fix(es) recorded; latest fix: UTC 2026-12-17T06:00:57.000Z, quality 2, 3D, sats 09, SBAS GAGAN PRN 128 (35 dB-Hz)
```

If gpsd is connected but the receiver has no fix yet: `gps: GPS logger is up
(gpsd connected, N row(s)) but NO FIX yet: ...` (non-fatal, keeps recording).
If gpsd is unavailable: `WARNING: gps: gpsd unavailable (...); LiDAR recording
continues, GPS will retry`.  `--no-gps` prints `gps: disabled (--no-gps)`.

Re-verified with the sensor still disconnected (`eth0` DOWN): the line above
printed on startup, files mode 666, clean `gps stopped` and summary (14 fixes,
108 raw NMEA sentences), no leftover processes.

---

# 2026-12-17 (later) — post-recording georeferenced DSM in the session folder

## Goal

After a standalone recording stops (Ctrl+C in `scripts/start_record.sh
--nano --live`), automatically process the session's own chunks and GPS into
a georeferenced DSM stored **next to the dataset in the same session folder**.
The same processing can be run manually on any finished session.  No package
was installed, no system/gpsd/network configuration was changed, and the
GPS startup/confirmation lines from the earlier section are unchanged.

## Files changed (uncommitted; push from the Nano)

- `tools/post_record_dsm.py` (new; Python 3, `numpy` + `tifffile` only,
  no PDAL / SMRF / ground classification)
  - reads `chunk_*.pcd` (binary PCD x/y/z), `chunk_*_odom.csv` and `gps.csv`
    from the session; never modifies the recording files;
  - pipeline: 30 m trajectory corridor (5 m lookup grid, same
    `TrajectoryCorridor` as `webapp/dem_service.py`) -> global 0.3 m voxel
    neighbourhood noise filter (27 voxels, >= 3 occupied neighbours) ->
    rank-3 (3rd highest) point per 0.5 m cell (global across chunks);
  - writes:
    - `dsm_geo.tif` — Float32 GeoTIFF, north-up WGS-84 / UTM raster,
      0.5 m default pixels, heights in metres above MSL, nodata `-9999`;
      tags `33550` (ModelPixelScale), `33922` (ModelTiepoint),
      `34735` (GeoKeyDirectory with EPSG + `PixelIsArea`), `34737`,
      `42112` (GDAL metadata), `42113` (GDAL_NODATA);
    - `dsm_geo.json` — schema `post_record_geodsm/1`: CRS/EPSG, UTM zone,
      bounds, elevation stats, input/count metrics, parameters,
      georeferencing fit/quality/vertical offset, `warnings`, `outputs`
      (including the PNG preview file names/sizes/pixels, isometric triangle
      count, and `preview_metadata_embedded`);
    - `dsm_geo_top.png` — 1200x900 north-up top-view preview of the UTM DSM
      (viridis elevation colours, North arrow, 10 m scale bar, colourbar,
      header with EPSG/pixel size/valid cells/georef mode+quality, footer
      with UTM bounds/elevation range/citation and any georef warnings);
    - `dsm_geo_iso.png` — 1200x900 isometric 3-D preview (heightfield triangle
      mesh, SW camera, per-pixel z-buffer, 2.0x vertical exaggeration,
      colourbar, N/E axis indicator, same header/footer);
    - both PNGs are pure stdlib (`zlib` + `struct`, a built-in 5x7 bitmap
      font) and embed `tEXt` chunks: `Title`, `Software`, `Description`,
      `EPSG`, `CRS`, `GeorefMode`, `GeorefQuality`, `GeoTIFF`, `MetadataJSON`
      and `GeoReference` (a JSON payload with CRS/raster/origin/pixel size/
      UTM bounds/georeferencing details, plus a note that the PNG is a
      visual preview only and the GeoTIFF + JSON are authoritative);
  - PNG generation happens after the GeoTIFF is written and read back; a PNG
    failure is caught, logged as a warning, appended to `geo["warnings"]`,
    and never prevents `dsm_geo.tif` / `dsm_geo.json`;
  - CLI: `python3 tools/post_record_dsm.py <session_dir> [options]`;
    options include `--resolution`, `--corridor-radius`, `--corridor-cell`,
    `--voxel`, `--min-neighbors`, `--cell-rank`, `--gps-min-quality`,
    `--min-slam-motion`, `--max-fit-rms`, `--out-prefix` (default `dsm_geo`),
    `--quiet`, `-h/--help`.
- `scripts/start_record.sh`
  - new `run_post_dsm()` called in `shutdown_all()` after all child
    processes/record files are closed and **before** `summary` and
    `finalize_permissions`; new session outputs are therefore listed in the
    summary and get the usual 666 files / 777 dirs + `$SUDO_USER` ownership;
  - automatic run is enabled by default (`RECORD_POST_DSM=1`); the tool itself
    writes `<session>/dsm_geo.log`, its stdout/stderr are also appended to
    `recording.log`, the script logs the generated files/size, and echoes any
    `[post_dsm] WARNING:` lines into `recording.log`;
  - disabled with `--no-dsm` or `RECORD_POST_DSM=0`; skipped in `--replay`,
    with `--no-gps`/`RECORD_NO_GPS=1`, when `gps.csv` is missing/empty, when
    no complete `chunk_*.pcd` exists, or when no Python 3 with numpy+tifffile
    is found;
  - never fails or changes the recording result/exit code: interpreter or
    DSM errors only log a warning and leave the recording data untouched;
  - interpreter search: `${LIDAR_POST_PYTHON3}`, profile `lidar_python3`
    (Nano venv `/home/nvidia/venvs/mx/bin/python3`, with
    `OPENBLAS_CORETYPE=ARMV8` already exported by the script), `/usr/bin/python3`,
    then `python3`; each is tested with `import numpy, tifffile`;
  - header/usage documents `--no-dsm`, `RECORD_POST_DSM`,
    `LIDAR_POST_PYTHON3`, and the `dsm_geo.*` session files.
- `AGENTS.md` — this section.

## Session outputs (new files in `~/sayooj/sensor_recording/<date>/<time>/`)

| file | content |
| --- | --- |
| `dsm_geo.tif` | GeoTIFF as above (Float32, EPSG UTM, MSL elevation, nodata -9999) |
| `dsm_geo.json` | CRS/georeferencing/counts/caveats (`warnings`) + `outputs` block naming the PNG previews |
| `dsm_geo.log` | full post-processing log written by `tools/post_record_dsm.py` itself (both automatic and manual runs) |
| `dsm_geo_top.png` | north-up top-view preview PNG (1200x900, EPSG/bounds/georef in `tEXt` metadata) |
| `dsm_geo_iso.png` | isometric 3-D preview PNG (1200x900, 2x vertical exaggeration, same `tEXt` metadata) |

The PNG previews are generated automatically by the same tool run, appear in
the automatic shutdown log/summary and in `dsm_geo.json` `outputs`; they are
**previews only** (for a quick look / sharing) — use the GeoTIFF for GIS or
measurement.  On the Nano the PNG rendering adds ~17 s to the manual run
(28.8 s -> 45.9 s on the 11-35-40 session; isometric mesh rasterisation is
the extra cost).

Automatic shutdown log includes:

```
[record] dsm: generating georeferenced DSM + PNG previews (python3: ..., log: .../dsm_geo.log)
[record] dsm: wrote .../dsm_geo.tif (NNN bytes), .../dsm_geo.json, .../dsm_geo_top.png, .../dsm_geo_iso.png
[record] dsm: WARNING: ...   (if post_record_dsm reported warnings)
```

and the summary adds `dsm : .../dsm_geo.tif (NNN bytes) + dsm_geo.json +
dsm_geo_top.png + dsm_geo_iso.png`.

## Georeferencing semantics

- GPS fixes are read from `gps.csv`, keeping `fix_quality >= 1` (configurable),
  skipping `fix_mode` 1D.  Duplicate GPS rows in the same UTC second (raw GGA
  plus gpsd/SBAS translated GGA) are combined by median latitude/longitude/
  altitude and best fix quality.  For the 2026-12-17 11-35-40 session:
  1,249 CSV rows -> 625 unique fixes.
- GPS UTC times are matched to SLAM odometry `host_stamp_s` within the
  trajectory time range (±1 s) and SLAM x/y/z are interpolated at those times.
- One UTM zone is chosen from the median GPS longitude using a pure NumPy
  WGS-84 transverse Mercator implementation; EPSG is `326xx` (north) /
  `327xx` (south).  Here median lon ~78.447 deg -> zone 44 -> **EPSG:32644**.
- Preferred georeferencing: robust rigid 2-D fit (rotation + translation,
  metric scale fixed to 1, outlier rejection) from interpolated SLAM x/y to
  UTM easting/northing.  It is only attempted when both the SLAM trajectory
  bounding diagonal and the GPS track are at least `--min-slam-motion`
  (default 3 m), and accepted when inliers >= 5 / >= 50% and RMS <=
  `--max-fit-rms` (default 5 m).  `georeferencing.mode = "trajectory_fit"`.
- Degenerate fallback: if SLAM barely translates (or the fit is rejected),
  the map is anchored at the median matched GPS fix with rotation 0:
  map +X = UTM east, +Y = UTM north, `georeferencing.mode = "anchor_only"`,
  `quality = "approximate"`, `yaw_assumed_deg = 0`, and an explicit warning is
  emitted/logged/put in `dsm_geo.json`.  The true heading is unverified in
  this mode — do not use the raster for orientation-sensitive measurements.
- Vertical offset = `median(GPS altitude_msl_m - interpolated SLAM z)` over
  matched fixes; all raster heights are DSM z + this offset, i.e. metres above
  mean sea level (NMEA GGA altitude, orthometric datum).  No geoid model is
  applied beyond the GPS-provided MSL altitude.
- Rasterisation: for each north-up UTM pixel centre (0.5 m), inverse-transform
  to the SLAM frame, look up the source DSM cell containing that point, and
  write `cell_z + vertical_offset`; uncovered pixels are `-9999` nodata.

## Commands

```bash
# field path: automatic post-record DSM when Ctrl+C finishes the recording
sudo ./scripts/start_record.sh --nano --live

# disable automatic DSM for one run / via env
sudo ./scripts/start_record.sh --nano --live --no-dsm
RECORD_POST_DSM=0 sudo ./scripts/start_record.sh --nano --live

# manual run on a finished session (same outputs, same folder)
python3 tools/post_record_dsm.py \
  ~/sayooj/sensor_recording/2026-12-17/11-35-40

# inspect
ls -l ~/sayooj/sensor_recording/2026-12-17/11-35-40/dsm_geo.*
python3 - <<'PY'
import json
print(json.load(open('/home/nvidia/sayooj/sensor_recording/2026-12-17/11-35-40/dsm_geo.json')))
PY
```

Manual run note: the tool writes `<session>/<out-prefix>.log` (default
`dsm_geo.log`) itself in addition to printing to stdout.  Manual outputs get
the process umask by default (the automatic path runs `finalize_permissions()`
afterwards, giving 666 files / 777 dirs and `$SUDO_USER` ownership).

## Verification (Nano, 2026-12-17)

Input session: `~/sayooj/sensor_recording/2026-12-17/11-35-40` (11 chunks,
GPS + LiDAR, 14,925,854 points).

- `python3 -m py_compile tools/post_record_dsm.py` and
  `bash -n scripts/start_record.sh` clean; `start_record.sh --help` documents
  `--no-dsm` / outputs; `RECORD_POST_DSM=2 ./scripts/start_record.sh --replay
  /etc/hostname` exits 2 with `RECORD_POST_DSM must be 0 or 1`.
- Manual full-session run on Nano: exit 0 in **31.1 s** (`/usr/bin/python3`,
  NumPy 1.13.3 / tifffile 2020.9.3); same result in **28.4 s** with the Nano
  venv Python (`/home/nvidia/venvs/mx/bin/python3`, NumPy 1.19.5 /
  tifffile 2020.9.3, `OPENBLAS_CORETYPE=ARMV8`).  Outputs:
  - `dsm_geo.tif` 66,368 bytes, `dsm_geo.json` 3,610 bytes, read-back shape
    `(141, 116)` (116 cols x 141 rows), all six GeoTIFF tags present;
    `34735` GeoKeyDirectory has projected model 1, `PixelIsArea` 1,
    EPSG 32644, units metre/degree; `33550` = (0.5, 0.5, 0.0); `33922` =
    (0,0,0, 228854.5, 1933264.0, 0).
  - counts: 11 chunk PCDs, 14,925,854 points total, 14,914,818 corridor,
    42,866 occupied voxels at 0.3 m, 1,436 noise-rejected, 14,913,382 kept,
    **4,384 DSM cells**, raster 116x141 = 16,356 px (4,384 valid, 11,972
    nodata); elevation **547.268 .. 559.150 m**, median 551.290, p99 558.226.
  - bounds UTM: E 228854.5 .. 228912.5, N 1933193.5 .. 1933264.0, origin top
    (E 228854.5, N 1933264.0).
  - GPS: 1,249 rows -> 625 unique fixes, 588 matched to SLAM time range;
    vertical offset **548.852 m**; zone 44 / EPSG:32644; anchor median
    lat 17.46878185, lon 78.44720535 -> UTM (228882.827, 1933229.137).
  - **Georeferencing caveat for this recording:** SLAM trajectory motion is
    only **1.60 m** bounding diagonal (GPS motion 15.27 m), below the 3 m
    threshold, so the tool used **`anchor_only` / `quality=approximate`**
    with rotation 0 (assumed map +X east, +Y north) and emitted the warning
    `Georeferencing is APPROXIMATE: SLAM trajectory moved 1.60 m (< 3.00 m):
    heading cannot be recovered from GPS...`.  This is a data/SLAM-motion
    limitation, not a processing failure; the raster position/height are
    usable as an approximate local DSM but **heading is unverified**.  A
    session whose SLAM trajectory actually walks >= 3 m should get
    `trajectory_fit`; that branch was verified synthetically (below) but not
    yet on a real moving-SLAM Nano recording.
- Synthetic checks on the same code: rigid 2-D fit with 37 deg rotation +
  translation recovered with rotation error ~4e-13 / translation ~1e-9;
  UTM raster lookup max height error 2.9e-5 m over 100 cells; GeoTIFF write/
  read round-trip exact and tags present; small-motion input triggers the
  `anchor_only` fallback.
- Automatic integration: `run_post_dsm()` extracted from the real script and
  exercised with `set -eu` — skip branches logged `--no-dsm`, `replay`,
  `--no-gps`, missing `gps.csv`, no complete chunks; success branch ran on
  the real 11-35-40 session (31 s), wrote `dsm_geo.tif/json/log`, surfaced
  the approximate-georef warning, `dsm_geo.log` 2,981 bytes.  A `start_record.sh
  --replay /etc/hostname --no-web --session-root /tmp/rec_test_root` run
  exercised the real shutdown path and logged
  `dsm: skipped (validation replay has no GPS)`; no ROS/GPS/recorder
  processes were left behind.  (That deliberate invalid replay failed at
  input-type check before recording, as expected.)
- Not tested: an actual live sensor recording through the new automatic
  path end-to-end (the sensor was not part of this test; `--replay` and
  direct function tests cover the shutdown hook), and the `trajectory_fit`
  path on a real moving-SLAM session.

## PNG previews (added later 2026-12-17)

- Real manual re-run on the same 11-35-40 session after adding previews:
  exit 0 in **45.9 s** (`/usr/bin/python3`), wrote
  `dsm_geo_top.png` **38,684 bytes**, `dsm_geo_iso.png` **64,324 bytes**
  (both 1200x900), `dsm_geo.tif` 66,368 bytes, `dsm_geo.json` 4,047 bytes
  with `outputs.preview_top`/`preview_isometric`, `preview_isometric_triangles
  = 6,387`, `preview_metadata_embedded = true`, isometric vertical
  exaggeration 2.0; `dsm_geo.log` 3,095 bytes; warnings unchanged
  (`anchor_only` / `approximate`, heading assumed 0 deg).
- PNG metadata verified on Nano by parsing chunks: both files contain
  `CRS`, `Description`, `EPSG` (`32644`), `GeoReference`, `GeoTIFF`,
  `GeorefMode` (`anchor_only`), `GeorefQuality` (`approximate`),
  `MetadataJSON`, `Software`, `Title`.
- Visual check of both downloaded PNGs: top view readable (north-up DSM
  colours, North arrow, 10 m scale bar, colourbar 547.27-559.15 m MSL,
  header/footer with EPSG:32644 and the approximate-georef line); iso view
  shows the heightfield surface with axis indicator and colourbar.
- Synthetic tests (local, same code): 1200x900 PNGs, chunk metadata present,
  `trajectory_fit` header variant, isometric triangle mesh (z-buffered
  triangles replace point splats; fallback splats only for degenerate grids).
- `start_record.sh` header/usage and shutdown/summary log lines updated to
  mention both PNG files; `bash -n` clean.
- PNG is a preview only: the GeoTIFF tags and `dsm_geo.json` are the
  authoritative georeferencing record.

## Clarifications (2026-12-17, from field use)

### The post-record DSM runs automatically — no manual step after Ctrl+C

After `sudo ./scripts/start_record.sh --nano --live` stops with Ctrl+C, the
georeferenced DSM is produced by the script itself: `run_post_dsm()` is called
from `shutdown_all()` after the recorder files are closed and before
`summary`/`finalize_permissions`. The terminal shows:

```
[record] dsm: generating georeferenced DSM + PNG previews (python3: ..., log: .../dsm_geo.log)
[record] dsm: wrote .../dsm_geo.tif (NNN bytes), .../dsm_geo.json, .../dsm_geo_top.png, .../dsm_geo_iso.png
```

and the five files (`dsm_geo.tif`, `dsm_geo.json`, `dsm_geo.log`,
`dsm_geo_top.png`, `dsm_geo_iso.png`) are already in the session folder. It is
skipped automatically in `--replay`, with `--no-gps`/`RECORD_NO_GPS=1`, when
`gps.csv` is missing or empty, when no complete `chunk_*.pcd` exists, or when
disabled with `--no-dsm` / `RECORD_POST_DSM=0`.

Running `python3 tools/post_record_dsm.py <session_dir>` by hand is therefore
**optional** and only needed to:

- re-process an older session that has no `dsm_geo.*` files;
- re-run with different parameters (`--resolution`, `--corridor-radius`,
  `--voxel`, `--cell-rank`, `--out-prefix`, ...);
- debug a failed or skipped automatic run.

A manual run overwrites the `dsm_geo.*` files of that session, writes its own
`dsm_geo.log`, and gets the process umask (the automatic path additionally
runs `finalize_permissions()`, i.e. 666 files / 777 dirs).

### The 90 deg clockwise tilt in QGIS: per-session heading, not a fixed rule

Observed on the `11-35-40` session: the georeferenced raster loads at the right
place in QGIS, but the map content is rotated ~90 deg clockwise. This is
**expected in `anchor_only` mode** and is not a bug in the tags or the GPS
match.

Cause: FAST-LIO2 initialises with `rot = I` (no gravity or heading
alignment), so the SLAM map frame is the sensor body frame **at the instant
the recording starts** — map +X is the direction the sensor's x-axis pointed
at t=0, not north. In `anchor_only` the tool intentionally assumes
map +X = UTM east and +Y = UTM north (`yaw_assumed_deg: 0`). If the sensor was
actually facing north (or south) when recording began, every cell lands 90 deg
(or 180 deg) off. It is a constant offset for that one session.

Important consequence: the rotation offset is **not** a hardware-mounting
requirement. The LiDAR and GPS do not have to face a particular way for
recording to be correct — but a **hardcoded** rotation is only valid for
sessions started with the same heading. Baked-in `+90 deg` would be wrong for
any session started facing a different direction.

Correct ways to fix it, in order of preference:

1. **Move >= 3 m while recording.** Then the tool uses `trajectory_fit`
   (robust rigid 2-D fit of SLAM x/y to the GPS UTM track, outlier rejection),
   which measures the rotation per session instead of assuming it. No hardware
   rule and no manual correction. The `11-35-40` session stayed in
   `anchor_only` because SLAM translated only 1.60 m.
2. **Per-session manual override** (`--yaw-offset DEG`, not implemented yet):
   apply the rotation inside the tool before rasterisation so the GeoTIFF
   tiepoint/pixel scale, `dsm_geo.json` and the PNGs all describe the same
   transform, and record it as a manual assumption (e.g.
   `yaw_offset_source: manual`).
3. GPS course-over-ground as a heading estimate when GPS moves but SLAM barely
   does — weakest option, it assumes the walker/vehicle heading matches the
   sensor x-axis.

What **not** to do: rotate/re-export the `.tif` in QGIS. That leaves the
GeoTIFF tags describing a different raster than the pixels, and
`dsm_geo.json` would disagree with the file — destroying the very
georeferencing evidence described earlier.

Also note that `anchor_only` assumes the map is level (no roll/pitch from the
initial attitude). A tilt in QGIS that is not a pure yaw rotation is that
assumption showing up, not a rotation mistake.

Verification of the claim "this raster is georeferenced" is unchanged: read the
GeoTIFF tags (`gdalinfo dsm_geo.tif`: EPSG:32644, origin, pixel size,
GeoTransform; tags `33550`, `33922`, `34735` with 4326/32644/9001) and
`dsm_geo.json` (`crs.epsg`, `bounds_utm`, `georeferencing.mode/quality`).
The dashboard's local DSM has the same tag numbers but **no EPSG**, an origin
near `(0, 0)` and the citation `LOCAL SLAM map frame; X/Y are metres from the
map origin`. The PNG previews print the EPSG and georef mode on the image and
embed them as `tEXt` chunks, but a PNG has no geotransform and is a preview
only.

---

# 2026-12-17 (later still) — manual heading `--deg` for stationary georeferenced DSM

## Goal and semantics

For stationary applications the LiDAR cannot move, so GPS/SLAM motion cannot
recover the map heading and `post_record_dsm.py` falls back to `anchor_only`
(map +X = east, +Y = north).  New option `--deg` lets the user state the
heading explicitly:

- `--deg D` is the **compass heading of the LiDAR forward direction,
  degrees clockwise from true north** (0 = north, 90 = east, 180 = south,
  270 = west).
- Suffixes are accepted: `270`, `270degree`, `270 degrees`, `270deg`, `270°`;
  negative and >360 values are normalised modulo 360.
- **Corrected axis convention (validated on the real stationary session):**
  the SLAM map **+Y is LiDAR forward** and **+X is 90 deg clockwise from
  forward** (right side), not map +X forward.  The first implementation
  assumed map +X forward, so a user facing west had to pass `--deg=0` to get
  the right orientation.  Rotation matrix from SLAM (x, y) to UTM
  (easting, northing) is now R = [[cos H, sin H], [-sin H, cos H]]
  (rotation by -H): map +Y maps to the compass heading H, map +X to H + 90.
  The map stays anchored at the median matched GPS fix (same anchor as
  `anchor_only`); vertical offset and UTM zone are unchanged.
- It overrides both the GPS/SLAM trajectory fit and the anchor-only default
  whenever supplied.  Under the corrected convention, `--deg=270` (facing
  west) reproduces the old `--deg=0` raster **byte-for-byte** (GeoTIFF md5
  `1159812f3909edee5661b9d1d87c0198` on the `11-35-40` session).  `--deg=0`
  is now the identity transform (same as the old `--deg=90` / `anchor_only`
  default).

## Files changed

- `tools/post_record_dsm.py`
  - new `parse_deg_value`, `manual_heading_matrix`, CLI `--deg`;
  - `georeference()` manual-heading branch: `georeferencing.mode =
    "manual_heading"`, `quality = "manual"`, `rotation_deg = -H`
    (normalised to (-180, 180]), `heading_deg_from_north = H` (LiDAR
    forward), `slam_map_plus_x_heading_deg_from_north = (H + 90) % 360`,
    `heading_source = "manual (--deg)"`, `heading_convention`,
    `trajectory_fit_mode` / `trajectory_fit_fallback_reason` kept for
    diagnostics, explicit warning in `warnings` and note in JSON;
  - JSON `parameters.deg_heading`; preview metadata carries
    `heading_deg_from_north` / `heading_source` /
    `slam_map_plus_x_heading_deg_from_north`; PNG headline shows
    `GEOREF: MANUAL HEADING | LIDAR FWD <H> DEG CW FROM N`;
  - module docstring and `--help` updated.
- `scripts/start_record.sh`
  - new `--deg <value>` / `--deg=<value>` (and `RECORD_DEG` env); early
    validation accepts the same suffix forms; forwards `--deg` to
    `post_record_dsm.py` in the automatic shutdown step; usage/help updated.
- `AGENTS.md` — this section.

## Commands

```bash
# field run: stationary LiDAR, forward direction faces west (270 deg clockwise from north)
sudo ./scripts/start_record.sh --nano --live --deg=270degree

# manual re-processing of a finished session with an explicit heading
python3 tools/post_record_dsm.py <session_dir> --deg=270degree

# equivalent env for the automatic path
RECORD_DEG=270 sudo ./scripts/start_record.sh --nano --live
```

## Verification (Nano, session `2026-12-17/11-35-40`, 11 chunks)

- `python3 -m py_compile tools/post_record_dsm.py` and
  `bash -n scripts/start_record.sh` clean on laptop and Nano.
- Local parser/matrix checks: accepted forms above, invalid strings rejected;
  corrected matrix: H=0 identity (+Y north), H=90 +Y east, H=270 +Y west/
  +X north and equal to the old matrix for A=0.
- Start-script validation: `--deg=abc` exits 2 with
  `invalid --deg value: abc`; `--deg=270degree` passes validation.
- Nano real-session runs (manual, test prefixes, removed afterwards):
  - The user validated the earlier convention on session `11-35-40`: facing
    west, old `--deg=0` gave the correct orientation (`mode=manual_heading`,
    `heading 0.0`, `rotation 90.0`, origin E 228882.827 N 1933229.137,
    GeoTIFF md5 `1159812f3909edee5661b9d1d87c0198`).  Old `--deg=90` was the
    identity / old default and changed nothing.
  - After the axis fix, new `--deg=270` (facing west) produced the **same
    GeoTIFF byte-for-byte** (md5 `1159812f3909edee5661b9d1d87c0198`), with
    `heading 270.0`, `rotation 90.0`, `slam_map_plus_x_heading 0.0` and the
    same origin.  New `--deg=0` is the identity transform (`rotation 0`),
    equal to the old `--deg=90` / `anchor_only` default.
  - Verified: `python3 -m py_compile`, `bash -n` clean on laptop and Nano;
    temporary `--out-prefix` outputs removed; session `dsm_geo.*` untouched.
- Not tested: a full live recording with `--deg` through the automatic
  `start_record.sh` shutdown path (no sensor attached during this check); the
  forwarding code is the same invocation used for `--deg` in `run_post_dsm`.

---

# 2026-12-21 — incremental DSM during live recording (`tools/incremental_dsm.py`)

## Goal

In `--live` standalone recording (`scripts/start_record.sh`), accumulate the
DSM point-level work while recording instead of waiting until Ctrl+C.  Each
fully closed chunk is summarised by a low-priority worker; after Ctrl+C the
final corridor/voxel/rank merge, georeferencing, GeoTIFF, JSON and PNG previews
are written as before.  The recording pipeline is unchanged: FAST-LIO2 config,
acquisition, chunk duration/format, GPS handling, web UI, directories, and the
batch `tools/post_record_dsm.py` remain the fallback.

## Files and layout

- `tools/incremental_dsm.py` (new): incremental worker / finalizer.  Reuses
  the batch tool's helpers (`read_pcd_xyz`, `load_trajectory`, `georeference`,
  `rasterize_utm`, `write_georeferenced_geotiff`, previews, corridor and
  voxel helpers) and mirrors its JSON schema.
- `scripts/start_record.sh`: starts the worker in live mode after GPS is
  confirmed, writes `FINALIZE` on Ctrl+C, waits for it, and falls back to
  `tools/post_record_dsm.py` on failure.  `scripts/start_record_backup_gps_live_dsm.sh`
  is untouched (user backup).  `tools/post_record_dsm.py` is unchanged.
- Session additions:
  - `.dsm_incremental/state.npz` — atomic snapshot (`state.npz.tmp.<pid>` →
    fsync → `os.replace` → fsync dir) with processed chunk IDs + metadata and
    point summaries;
  - `.dsm_incremental/worker_status.json` — phase/chunks/triples/timing/CPU/RSS;
  - `.dsm_incremental/FINALIZE` — flag written by `start_record.sh` to request
    finalization (worker ignores SIGINT from the terminal Ctrl+C);
  - `dsm_incremental.log` — per-chunk worker log.
- Existing final outputs stay `dsm_geo.tif`, `dsm_geo.json`, `dsm_geo.log`,
  `dsm_geo_top.png`, `dsm_geo_iso.png` in the session folder.

## How it works

- Worker polls `index.csv` for rows with `status=complete`; it requires the
  finished `chunk_NNNN.pcd` (never opens `.pcd.tmp`), matching odometry CSV and
  the closed index row.  Each chunk is summarised by
  `(coarse corridor cell, DSM cell, 0.3 m voxel)` with the top `cell-rank`
  z values and counts.  All points are retained per chunk, so the final
  trajectory corridor can only enlarge and the final result stays exact.
- After each chunk the summary is merged and the state is atomically replaced;
  processed chunk IDs are stored in the same snapshot, so restart never
  duplicates or loses a chunk.
- Worker priority: `nice -n 19`, `ionice -c3` when available, single-thread
  BLAS env (`OPENBLAS/OMP/MKL/NUMEXPR_NUM_THREADS=1`); optional affinity via
  `RECORD_DSM_TASKSET` (default unset).  Not added to `PIDS`/`kill_tree`.
- Signals: SIGINT is ignored (so terminal Ctrl+C cannot kill it before
  finalization); SIGTERM/SIGHUP stop after the current step and preserve state.
- Ctrl+C path (`shutdown_all` step 5): recorder and GPS stop/finalize first,
  then `FINALIZE` is written; the worker drains remaining complete chunks and
  runs the global corridor/voxel/rank merge, georeference, raster, GeoTIFF,
  JSON and (only at the end) PNG previews.  `start_record.sh` logs
  `dsm-incremental: SUCCESS ... total_dsm_time=...` and the output list.  On
  any failure (worker rc ≠ 0, status not `success: true`, no `dsm_geo.tif`) it
  logs a warning, keeps `.dsm_incremental`, and runs the intact batch
  `post_record_dsm.py` fallback.  `--deg`/`RECORD_DEG` is forwarded to both.
- Crash recovery: if the worker died during recording but `state.npz` exists,
  `run_incremental_dsm` relaunches `incremental_dsm.py --finalize` from the
  saved state; finalization also drains any chunks closed while the worker was
  dead.  Missing/corrupt state fails safely and triggers the batch fallback.
- When the worker is not started (replay, `--no-gps`, no GPS logger, no Python
  3 with numpy+tifffile, `--no-dsm`) the original batch path runs unchanged.
- Worker env: `RECORD_DSM_WAIT_TIMEOUT` (default 600 s), `RECORD_DSM_TASKSET`,
  `LIDAR_POST_PYTHON3`; worker CLI options mirror `post_record_dsm.py`
  (`--resolution`, `--corridor-radius`, `--corridor-cell`, `--voxel`,
  `--min-neighbors`, `--cell-rank`, `--gps-min-quality`, `--min-slam-motion`,
  `--max-fit-rms`, `--deg`, `--out-prefix`) plus `--state-dir`, `--once`,
  `--finalize`, `--poll-seconds`.

## Commands

```bash
# normal live recording with incremental DSM (Nano)
sudo ./scripts/start_record.sh --nano --live
sudo ./scripts/start_record.sh --nano --live --deg=258

# manual processing / resume on a finished or crashed session
python3 tools/incremental_dsm.py <session_dir> --once
python3 tools/incremental_dsm.py <session_dir> --finalize --deg 258

# fallback / comparison (unchanged batch tool)
python3 tools/post_record_dsm.py <session_dir> --deg 258
```

## Validation on Nano (NVIDIA Jetson, MAXN, 2026-12-21)

All numbers below are measured on Nano; temporary validation outputs/state were
removed afterwards and the original session `dsm_geo.*` files were left
untouched.  Evidence copies are in `/tmp/opencode/nano_incr_evidence/` on the
laptop (outside the repo).

### A. Batch vs incremental, cell-by-cell (session `2026-12-17/11-35-40`)

11 chunks, 14,925,854 points, `--deg 258`, separate prefixes/state dirs:

| item | batch `post_record_dsm.py` | incremental `incremental_dsm.py --finalize` |
| --- | --- | --- |
| wall / reported time | 34.99 s wall (log: 34.4 s) | 31.0 s worker status (~31.6 s wall) |
| CPU user+sys | 33.19 + 0.73 s | 28.55 + 0.98 s |
| active DSM time | 34.4 s after stop | 30.88 s total (25.78 s chunks + 5.10 s finalize) |
| max RSS | not measured | 238,956 KB (~233 MB) |
| state | — | 66,281 triples / 2.79 MB |
| GeoTIFF | md5 `9c797cbd7d35a0998639826465d02b72`, 142x118, 67,968 B | **same md5**, 142x118, 67,968 B |

Cell-by-cell GeoTIFF comparison: total 16,756 px, valid 4,386 both (4,384 DSM
cells), coverage equal = true, matching pixels 16,756, diff pixels 0, max diff
0.0, mean diff 0.0.  JSON equality true for `counts`, `elevation`,
`bounds_utm`, `crs`, `inputs`, `parameters`, `georeferencing`.

### C. Crash recovery (same session, fresh state)

- Started watch worker, waited for the first atomic `state.npz` (chunk `0000`,
  47,250 triples, 2.08 MB), then `kill -9` while chunk `0001` was being
  processed.  State on disk held processed `['0000']` only; status showed the
  in-progress chunk retried on resume.
- Resumed with `--finalize`: chunks `0001`–`0010` processed once (11 total,
  66,281 triples, 2.79 MB state), no duplicate/loss; finalize 5.21 s, total
  28.56 s; GeoTIFF md5 identical to batch; all JSON groups equal.
- Also exercised the real `start_record.sh` helper functions (`post_python3`,
  `pid_alive`, `run_incremental_dsm`, ...) extracted from the script with
  `WORKER_PID=""` and the saved 1-chunk state: it logged `resuming
  finalization from saved state (crash recovery)` and `dsm-incremental:
  SUCCESS ...`, wrote all outputs with md5 identical to batch (31.72 s total;
  26.02 s user + 1.04 s sys; max RSS 231.9 MB).
- Fallback check: corrupt `state.npz` made `run_incremental_dsm` return
  non-zero (caller logs fallback to batch) without writing `dsm_geo.tif`;
  batch `post_record_dsm.py` itself was verified in A.

### B. FAST-LIO2 performance with/without worker (walking replay, 300 s prefix)

Dataset: `~/sayooj/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag`,
first 300 s via `start_record.sh --nano --replay ... --no-web --session-root`,
MAXN, same 5 chunks; test run had `incremental_dsm.py` attached with `nice 19`,
`ionice -c3`, single-thread BLAS.  Metrics from each session's `health.csv` and
complete `index.csv` rows:

| metric | baseline (no worker) | with worker | delta |
| --- | ---: | ---: | ---: |
| registered / input / pct | 2,127 / 2,826 / **75.27 %** | 2,113 / 2,820 / **74.93 %** | **-0.34 pp** |
| 1 Hz lag mean | 0.225 s | 0.228 s | +0.003 s |
| 1 Hz lag p95 | 0.400 s | 0.401 s | +0.001 s |
| 1 Hz lag max | 0.500 s | 0.501 s | +0.001 s |
| recordings | rc 0, 5 chunks complete | rc 0, 5 chunks complete | — |

Worker on those 5 chunks: 31.68 s active over 318 s recording wall (~10 %
duty), per-chunk read 2.27–6.78 s, merge up to 1.26 s, save up to 1.73 s;
state 394,883 triples / 16.58 MB.  The same 5 chunks re-run with `--once`:
wall 29.23 s, user 21.64 s, sys 1.00 s, max RSS 417,816 KB (~408 MB).

Target assessment: registered reduction **-0.34 pp** (target < 1 pp → PASS).
Max lag was **0.500 s baseline vs 0.501 s with worker**: baseline replay was
already at the buffer/drop ceiling (both runs logged FAST-LIO2 input-buffer
overflow drops and only ~75 % registered on this 300 s replay), so the
worker's marginal effect is +1 ms and within the baseline 0.5 s boundary; the
strict `< 0.5 s` absolute target is **marginally missed (0.501 s)** while p95
is 0.401 s.  This is not a worker regression (baseline itself was 0.500 s and
already dropping scans on replay); it is the Nano replay path's FAST-LIO2
throughput ceiling.

## Limitations / caveats

- No physical-sensor live session was run for this feature in the validation
  above; the worker/finalizer, crash recovery and script helpers were exercised
  on the real Nano session data and replay path.  Live path differences are the
  GPS logger, driver and web UI (unchanged; recording pipeline preserved).
- Validation B used a 300 s prefix (5 chunks) of the 967.5 s walking bag, not
  the full bag; baseline itself only registered ~75 % in this recording replay
  setup.
- Worker memory scales with state size: ~233 MB RSS on the stationary 11-chunk
  session (2.79 MB state), ~408 MB on the 5-chunk walking replay (16.6 MB
  state, 394,883 triples); long walking sessions with many unique cells/voxels
  can grow larger (bounded by geometric cells/voxels, no explicit cap).
- State is kept after finalization for crash recovery/diagnostics; no automatic
  cleanup/compaction policy is implemented.
- PNG previews are only generated in finalization (never during recording).
- Worker ignores SIGINT by design; SIGTERM/SIGHUP stop without finalizing and
  preserve state.
- Batch fallback remains `tools/post_record_dsm.py` and is unchanged; changes
  are uncommitted in the working tree (`tools/incremental_dsm.py` new,
  `scripts/start_record.sh` modified).

---

# 2026-12-21 (later) — calibrated default heading for stationary sessions

## Goal

The operator's standard setup: a fixed physical reference face of the Mid-360
is pointed at true north before a stationary recording.  No `--deg` (or
`--deg=0`) must now produce the correct orientation directly, without the
manual 270 deg counter-clockwise post-rotation that was previously needed.

## Calibration derivation (measured on session `2026-12-21/12-07-09`)

- Original automatic output (`anchor_only`, rotation 0, assumed SLAM +X = east /
  +Y = north; SLAM motion 1.73 m < 3 m) showed true north to the west.
- The operator's corrected raster was produced with `--deg=90`
  (`mode=manual_heading`, `heading_deg_from_north=90.0`,
  `rotation_deg=-90.0`), equivalent to their 270 deg counter-clockwise
  post-rotation of the original default raster.
- A weak 2-D trajectory fit on the same session data gave heading 92.2 deg
  (RMS 1.78 m, 511 matched fixes, SLAM motion 1.73 m), consistent with 90 deg.
- Tool convention: SLAM map +Y is the tool's "LiDAR forward" axis and map +X
  is 90 deg clockwise from forward; heading is compass clockwise from north.

## Implementation (local `~/rviz_web_app`, uncommitted)

- `tools/post_record_dsm.py`
  - `CALIBRATED_DEFAULT_HEADING_DEG = 90.0`.
  - When the GPS/SLAM trajectory fit cannot recover the heading (stationary /
    `anchor_only` case), omitted `--deg` or `--deg=0` now applies heading 90 deg
    (`mode=calibrated_default_heading`, `quality="calibrated default"`,
    `heading_source="calibrated default (no --deg)"` or
    `"calibrated default (--deg=0)"`).
  - Moving sessions still use `trajectory_fit` when the fit succeeds.
  - Explicit nonzero `--deg` remains literal manual heading and still overrides
    the fit.
  - Preview headline shows `GEOREF: DEFAULT HEADING (CALIBRATED) | LIDAR FWD
    90.00 DEG CW FROM N`; JSON `parameters.calibrated_default_heading_deg`.
  - Docstring/`--help` updated.
- `tools/incremental_dsm.py`: JSON parameters record
  `calibrated_default_heading_deg`; help delegates to the same semantics.
- `scripts/start_record.sh`: `--deg` help documents the calibrated default;
  forwarding to incremental/batch paths unchanged.

## Verification so far (local only)

- `python3 -m py_compile tools/post_record_dsm.py tools/incremental_dsm.py`,
  `bash -n scripts/start_record.sh` clean.
- Synthetic georeference tests: stationary `deg=None` and `deg=0` both give
  `mode=calibrated_default_heading`, heading 90, rotation -90; `deg=270` stays
  `mode=manual_heading`; moving synthetic trajectory uses `trajectory_fit`.
- Local md5 after edits: `post_record_dsm.py
  e94e41f0a57f1801ca82aa7f6da61bfc`, `incremental_dsm.py
  421ebd2da208e94d24b689d48c33194a`, `start_record.sh
  8c67c50103c00a039a6ea077735e99fb`.

## Pending (Nano unreachable when this was written)

- Sync the three files to the Nano repo and run the real-session check on
  `2026-12-21/12-07-09` with a temporary `--out-prefix`: no `--deg` and
  `--deg=0` outputs should match the existing `--deg=90` `dsm_geo.tif` md5 /
  pixel map; then remove temp outputs and update the Nano `AGENTS.md`.

## Validation completed on Nano (2026-12-22)

Synced `tools/post_record_dsm.py` (`e94e41f0a57f1801ca82aa7f6da61bfc`),
`tools/incremental_dsm.py` (`421ebd2da208e94d24b689d48c33194a`) and
`scripts/start_record.sh` (`8c67c50103c00a039a6ea077735e99fb`) to
`~/sayooj/LiDARdashboard`; `python3 -m py_compile` and `bash -n` clean there.

Real-session check on `2026-12-21/12-07-09` (temp `--out-prefix`, removed
afterwards; existing `dsm_geo.*` untouched):

- existing `--deg=90` `dsm_geo.tif`: 62,420 bytes, md5
  `206874020c34b204d5e60fae49bac6aa`;
- no `--deg`: `mode=calibrated_default_heading`, heading 90.0, rotation -90.0,
  source `calibrated default (no --deg)`, **byte-identical** GeoTIFF
  (md5 `206874020c34b204d5e60fae49bac6aa`), 37.7 s (batch);
- `--deg=0`: same mode/heading/rotation, source `calibrated default (--deg=0)`,
  **byte-identical** GeoTIFF (same md5);
- incremental finalizer (`incremental_dsm.py --finalize`, fresh temp state):
  processed 11 chunks, 4.4 s finalize / 32.8 s total, same mode/heading/rotation,
  **byte-identical** GeoTIFF (same md5);
- `parameters.calibrated_default_heading_deg = 90.0` present in both batch and
  incremental JSON.

---

# 2026-12-22 — Nano script/tool backups and live DSM preview in the recording web UI

## Goal

Preserve the current working scripts/tools on the Nano, and make the DSM visible
in the web UI *while* a standalone recording is still running (`--live`), since
`tools/incremental_dsm.py` already summarises each closed chunk during the
recording.  Recording pipeline, final GeoTIFF/JSON/PNG outputs and batch
fallback are unchanged.  Nothing committed or pushed.

## Nano backups

On the Nano (`192.168.1.105`, repo `~/sayooj/LiDARdashboard`), timestamped
copies taken before the live-DSM changes:

- `scripts_backup/2026-12-22_12-17-05/` (21 files, ~472 KB)
- `tools_backup/2026-12-22_12-17-05/` (15 files, ~268 KB)

Each has an `MD5SUMS` file; `__pycache__`/`*.pyc` were excluded.  The extra
Nano-only `scripts/start_record_backup_gps_live_dsm.sh` was left untouched.

## Live DSM preview (approximate, cheap)

The browser reuses the existing `DemViewer`; there is no new WebSocket/protocol.

- `tools/incremental_dsm.py`
  - After each closed chunk (**and** once with the exact final surface during
    finalization) writes `LIVE_FILENAME = dsm_live.bin` + `dsm_live.json`
    atomically into `<session>/.dsm_incremental/` (or a `--live-out` path;
    `.json` is derived from the basename).
  - `dsm_live.bin` is an **LVD1 `DEM_FULL`** message (see
    `webapp/protocol.py`) rasterised at `--resolution` (0.5 m) from an
    approximation of the state: per DSM cell the best available of the
    per-voxel-group top-rank columns (last finite rank, max per rank across
    the cell's groups), masked by a growing trajectory corridor rebuilt from
    the already-written odometry CSVs (`_live_corridor`, `_live_paths`).
    Nodata is `-9999.0`.  If the preview raster would exceed
    `LIVE_MAX_CELLS = 4_000_000`, it is coarsened (never the final GeoTIFF).
  - `dsm_live.json` (`incremental_dsm_live/1`): `rev`, `chunks_processed`,
    `total_points`, `cells`, raster pixels/bytes, `grid` (origin, resolution,
    width, height), `elevation` min/max/median, `approximate: true`.
  - New CLI flags: `--live-out PATH`, `--no-live-snapshot`,
    `--live-snapshot-seconds` (default **2.0**, throttles chunk-triggered
    writes; finalization always writes the exact surface).  Preview failures
    never disturb the recording/final DSM (best effort, logged once).
  - Writes are atomic (`tmp` + fsync + `os.replace` + dir fsync), so the web UI
    never sees a partial LVD1 message.

- `webapp/app.py`
  - New `--live-dsm PATH` / `LIDAR_LIVE_DSM` (recording mode); serves
    `GET /api/dsm/live` with ETag (`"mtime_ns-size"`) and `304` on
    `If-None-Match`; `404` when not configured or the file does not exist yet.
  - `/api/status` adds `dem_live` from the sidecar JSON, cached by
    `(st_mtime_ns, st_size)` (`_live_dsm_status`) so status stays O(1)-cheap;
    `available: true` is added when the JSON parses.
  - Banner documents the configured preview path.

- Front end (`webapp/templates/index.html`, `static/css/style.css`,
  `static/js/app.js`)
  - The DSM tab/card is no longer hidden in `body.live-only`; only the export
    actions (`.dem-actions`) are hidden.  Endpoints text mentions
    `/api/dsm/live`.
  - `app.js` creates `DemViewer` in both modes; in `LIVE_ONLY` it polls
    `/api/dsm/live` every 1.5 s (`pollLiveDsm`, skipped when hidden/inflight,
    sends `If-None-Match`, applies the binary via `applyMessage`), and refreshes
    immediately when the DSM tab is opened.
  - The DSM card/HUD in live-only mode is driven by `dem_live`:
    status `recording` (or `waiting`), resolution, `cells` as DSM cells,
    `chunks_processed` as "Chunks built", elevation min/max, coordinates
    `LIVE PREVIEW`; waiting text says the live DSM is rebuilt after each chunk
    (default 60 s).  `RECORDING` is treated as an "on" badge state.

- `scripts/start_record.sh`
  - `start_web_ui()` appends `--live-dsm "$SESSION/.dsm_incremental/dsm_live.bin"`
    when `POST_DSM=1`, not replay and GPS not disabled (`--no-gps`/`NO_GPS=1`);
    logs that the preview feeds the DSM tab and is rebuilt per chunk.  Header
    comment updated (DSM tab exists in live-only mode; no DemService/export).
  - Worker startup log mentions the live preview path/behaviour.

## Tests / verification (laptop)

- New `tests/test_incremental_live.py` (10 tests).  Full run:
  `python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm
  tests.test_record_report tests.test_record_session tests.test_incremental_live`
  → **113 OK**.
- `python3 -m py_compile webapp/app.py tools/incremental_dsm.py
  tools/post_record_dsm.py tests/test_incremental_live.py`;
  `node --check webapp/static/js/app.js webapp/static/js/dem_view.js`;
  `bash -n scripts/start_record.sh` — clean.
- Integration (laptop, synthetic 3-chunk session `/tmp/opencode/live_dsm_session`):
  `incremental_dsm.py --once` produced `dsm_live.bin`/`.json`; Flask on port
  5098 with `--live-only --no-tunnel --live-dsm ...` reported
  `dem_live.available=true` (240 cells, 12x20 grid), `/api/dsm/live` returned
  valid LVD1 `DEM_FULL` (1,016 bytes) and `304` on matching ETag, and the HTML
  included the live-only/`dem-actions` markers.

## Pending / caveats

- Real sensor + browser visual check of the live DSM tab was **not** run (test
  Flask stopped after the synthetic integration check).
- The preview is intentionally approximate (corridor from chunks so far,
  top-rank grouping approximation, no global voxel-neighbourhood filter until
  finalization); the exact result is still the final GeoTIFF/JSON/PNGs.
- Files synced to the Nano (`tools/incremental_dsm.py`,
  `tests/test_incremental_live.py`, `webapp/app.py`,
  `webapp/templates/index.html`, `webapp/static/css/style.css`,
  `webapp/static/js/app.js`, `scripts/start_record.sh`, `AGENTS.md`) and
  validated there (`py_compile`, `node --check`, `bash -n`, unit tests).
- Changes are uncommitted in the laptop working tree.

---

# 2026-12-22 (later) — calibrated default heading corrected to 270 deg (`--deg=0` north-up)

## Problem

On the 2026-12-22 recording (`2026-12-22/13-14-37`, stationary) the generated
DSM loaded in QGIS rotated by 180 deg: true north appeared at the south.
`--deg=0` (and no `--deg`) used the calibrated default heading `90 deg`
(`CALIBRATED_DEFAULT_HEADING_DEG = 90.0`), which was 180 deg wrong for the
standard field setup.  SLAM motion was only 1.53 m, so the GPS/SLAM
trajectory fit was not used and the default heading applied.

## Fix

- `tools/post_record_dsm.py`: `CALIBRATED_DEFAULT_HEADING_DEG = 270.0`
  (was `90.0`).  With the existing convention (SLAM map +Y = LiDAR forward,
  heading clockwise from north) heading 270 = rotation +90, which is the
  previous raster rotated by 180 deg.  Header comment and docstring updated.
- `scripts/start_record.sh`: `--deg` help now says calibrated default 270 deg.
- `tools/incremental_dsm.py` unchanged: it reads
  `post.CALIBRATED_DEFAULT_HEADING_DEG` and its `--help` prints the constant.
- Stationary sessions: no `--deg` or `--deg=0` now use heading 270 deg
  (`mode=calibrated_default_heading`, `rotation_deg=90.0`,
  `slam_map_plus_x_heading_deg_from_north=0.0`).
- Moving sessions still use `trajectory_fit`; explicit nonzero `--deg` is
  still a literal manual heading.
- `--deg=0` semantics are unchanged (use the calibrated default, now 270 deg).

## Verification (Nano, session 2026-12-22/13-14-37)

- `python3 -m py_compile` and `bash -n` clean on the Nano after sync.
- Regenerated `dsm_geo.*` with `--deg=0`: `mode=calibrated_default_heading`,
  `heading_deg_from_north=270.0`, `rotation_deg=90.0`,
  `slam_map_plus_x_heading_deg_from_north=0.0`; preview headline shows
  `GEOREF: DEFAULT HEADING (CALIBRATED) | LIDAR FWD 270.00 DEG CW FROM N`;
  top-view preview is the 180 deg rotation of the previous output (same scene,
  same bounds/size).  `--deg=0` and omitted `--deg` give byte-identical
  GeoTIFFs.

---

# 2026-12-24 — standalone check_health, SBAS clarity, UTC/IST docs, recording link email

## Scope

Changes remain uncommitted in the working tree on laptop and Nano. No sensor
hardware was changed, no packages installed, no sudo/system configuration
changed. Nano repo synchronized (recordings untouched).

## `scripts/check_health.sh` (new on laptop, updated on Nano)

- Fully standalone read-only health check: run in any terminal, with or
  without `start_record.sh` in parallel. Queries live ROS topics, rates and
  `/livox/*/header/stamp` UTC timestamps directly via `rostopic`; reads gpsd
  directly (fix quality, SBAS system/PRN/SNR, corrections applied or not);
  inspects active/newest session `gps.csv`/`gps_raw.nmea`/`health.csv`/
  `index.csv`/`final_report.txt`; checks FAST-LIO2 workspace + `mat_pre.txt`
  rate, web `/api/status`, Nano power mode, disk/memory/temp.
- Fixed `$(_state)` command-substitution bug (printed `_state: command not
  found`); now `${_state}`.
- SBAS wording: prints `SBAS corrections APPLIED: MSAS detected PRN 129
  (35 dB-Hz)` or `corrections NOT applied (GPS only); ...` / `NO FIX; ...`.
- Timestamp section prints host timezone + UTC/local now and for each topic:
  `header = <UTC> UTC (local <...%z>, epoch <s>)` and whether it matches host
  UTC.
- Missing `gps_raw.nmea` no longer emits a shell redirection error in session
  overview.

## UTC vs IST, and the `age` field

- Nano `/etc/timezone` = `Asia/Kolkata` (IST, +0530); no script sets TZ.
- All epochs/ROS `header.stamp` values are UTC instants independent of the
  display timezone. ET: 2026-12-24T05:41Z = 11:11 IST. GPS NMEA UTC times are
  UTC. `start_record.sh` GPS lines' `age <x> s since last GGA` is
  `time.time() - latest gps.csv host_receive_s` (seconds since the last GGA
  sentence arrived; a quality-0 indoor row also resets it).
- Fixed Python 2.7 `record_session._iso_time()`: `strftime("%z")` returns
  `+0000` even in IST; now computes offset from `time.timezone`/`time.altzone`/
  `tm_isdst` and emits e.g. `2026-12-24T13:43:20+0530`.

## SBAS/correction wording in `start_record.sh`

- Startup GPS awk summary and 30 s progress lines now state:
  `quality 2 (SBAS/DGPS corrections APPLIED): MSAS detected PRN 129
  (35 dB-Hz)`, `quality 1 (GPS only, corrections NOT applied)`, or
  `quality 0 (NO FIX); no SBAS satellite detected; corrections not applied`,
  with `age <x> s since last GGA`.
- Each completed chunk line includes GPS summary for that chunk's
  host-time window (uses new `gps_summary()` helper in Python 3 stdlib).

## Email notification of recording links

- New `scripts/send_record_links.py` (Python 3 stdlib `smtplib` only):
  Gmail SMTP `smtp.gmail.com:587` STARTTLS, fallback 465 SSL; sends Cloudflare
  URL plus local/same-LAN URLs and session info to each valid recipient.
- New ignored template `email_credentials`:
  `sender_email = ""`, `sender_password = ""` (example comments only).
  Empty/missing sender or password -> no email, exit 0, logged.
- New `recivers/README.txt`; every regular file in `recivers/` is read; addresses
  split by newline/comma/space/semicolon, `#` comments ignored, deduped,
  invalid tokens ignored and counted.
- `scripts/start_record.sh`: `notify_links_email()` runs from
  `watch_tunnel_url()` after logging the Cloudflare URL; URL is always printed
  in terminal first regardless of email outcome. Options/env: `--no-email`,
  `RECORD_EMAIL=0`, `LIDAR_EMAIL_CREDENTIALS`, `LIDAR_EMAIL_RECIPIENTS_DIR`.
  Failures never affect recording. `--help` documents all.
- `.gitignore` ignores `email_credentials`.

## `scripts/record_gps.py` reconnect fix

- Replaced `sock.makefile().readline()` (becomes unusable after socket
  timeout, caused 26 spurious reconnects on indoor session 10-19-28) with
  `sock.recv(65536)` + own byte line buffer.

## Verification

- Laptop: `bash -n`, `py_compile` (py2 + py3), unit tests
  `test_record_report test_record_session test_dsm test_slam_voxel
  test_eval_dsm test_incremental_live test_status_lag` -> 122 OK.
- `send_record_links.py`: empty creds skip, no recipients skip, comment/invalid
  parsing + dedupe + dry-run, unreachable SMTP -> rc 1 and secret never printed.
- `check_health.sh`: standalone runs on laptop (no ROS) and Nano; live bag
  replay with ROS master verified topic rates and UTC/local/epoch header lines;
  synthetic `gps.csv` verified MSAS PRN 129 quality-2 output and stale-age
  warning; missing `gps_raw.nmea` no longer errors.
- `start_record.sh --replay` (short bag, laptop): tunnel came up, printed
  `web UI (Cloudflare): https://....trycloudflare.com` then
  `email: skipped (sender_email/sender_password empty or missing ...)`.
  A second longer replay hit pre-existing /Odometry timeout (short/old bag
  mismatch) before recording; not caused by these edits.
- Nano: synced files (md5 match for all touched files), `bash -n`,
  `py_compile`, standalone `check_health.sh` clean execution (expected failures
  only: sensor disconnected/eth0 down, gpsd no fix, ROS master not running).
  `record_gps.py` fix and full live recording via `start_record.sh` were not
  re-run with the physical sensor.

## Pending / notes

- Fill `email_credentials` (Gmail App Password) and place recipient addresses
  in `recivers/` on the machine that runs `start_record.sh`; otherwise email
  is skipped (Cloudflare URL still displayed and in `recording.log`).
- Real SMTP delivery with a live Gmail credential was not tested (no
  credentials filled); dry-run + failure paths and tunnel hook were tested.
- Nano `git status` also has pre-existing unrelated `D commANDS` and untracked
  `commands.md`, `repo.md`; left untouched.
