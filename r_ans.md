# Answers: FAST-LIO2 on the Nano, per-stage latency, RAM/disk, and TOP vs FREE density

Written 2026-12-13 from this checkout (`AGENTS.md`, `nano_deployment_report.md`,
`optimization.md`, `README.md`, and the actual Python/JS sources).

> **Read this first — what is measured and what is not.**
>
> * All runtime numbers below were measured on the **laptop** (x86-64, Ubuntu
>   18.04, ROS Melodic) in the sessions recorded in `AGENTS.md`.
> * **(Superseded 2026-12-14, see §8.)** At the time of writing there was no
>   Nano runtime benchmark in this repository. The newest Nano
>   document (`nano_deployment_report.md`, 2026-12-11) explicitly says: *"No
>   parity measurement of throughput, map or DSM on aarch64"* and *"Nothing has
>   been executed yet"* (no webapp, SLAM, bag or live run). The only Nano
>   numbers that exist are build/environment facts (Release build, 7 min 14 s
>   with `-j1`, `nproc=2`, ~2.3 GB available RAM).
> * So every "on the Nano" statement below is either a **structural
>   consequence of the code** or an **explicit estimate**, and is labelled that
>   way. No Nano throughput/latency number is claimed **in §1–§7**; §8 is
>   measured.
>
> **Update 2026-12-14 — §8 supersedes this caveat.** The Nano
> (`tegra-ubuntu`, 192.168.1.103) has now been benchmarked on the same bag as the
> laptop Gate A runs, in **both** power modes: SLAM half only and the full
> `start_all.sh` stack. In **5 W** mode FAST-LIO2 registers **7.7–8.5 Hz** with
> **2 of 4 cores offline**; in **MAXN** it registers **10.0 Hz** with all 4 cores
> and matches the laptop's 9.999 Hz. The live cloud stays at 10 fps in both.
> The "2 cores offline" was the 5 W power mode, not a hardware limit.
> Where §1.4/§2.5/§5/§6 say "unmeasured / expected", read §8's measured value.
>
> **Also measured 2026-12-14 — §9.** A real **full-bag** Nano run (967.5 s,
> full stack) registered only **5,874 of 9,600 delivered scans = 6.15 Hz,
> 163 ms/scan**, i.e. it fell **~6 minutes behind** the bag and never mapped the
> last 39 %. The frames were **not** skipped: they sat in FAST-LIO2's unbounded
> 200,000-message queue (~1.38 GB). The dashboard reported `dropped=0`,
> `queue=0` throughout — this shortfall is invisible from `/api/status` and is
> only visible in `mat_pre.txt`.

---

## 1. "Why is the FAST-LIO2 global map slow on the Nano?"

### 1.1 First, what "global map" means here

There are three different things called "the map", and they have different
costs:

| Thing | Where it lives | What drives its update rate |
|---|---|---|
| FAST-LIO2's internal local map (ikd-Tree) | inside `fastlio_mapping` | every registered scan |
| The exported global map (voxel tiles) | `slam_web_bridge.py` → `map_ingest` → `map_hub` → browser | every `/cloud_registered` frame, **only new voxels** |
| The DSM grid | `dem_service.py` | every flushed batch of new map tiles |

The dashboard's GLOBAL MAP is the second one. It is **not** a separate SLAM
process and it does not do its own registration: it can only grow as fast as
FAST-LIO2 publishes `/cloud_registered`.

### 1.2 The actual mechanism

```
/livox/lidar  (10 Hz)
   → livox_pc2_to_custom.py      (converter)
   → FAST-LIO2 laserMapping       ← the heavy, single-threaded stage
        /Odometry, /cloud_registered
   → slam_web_bridge.py           (voxel de-dup, 20 m tiles)
   → TCP 127.0.0.1:8766
   → Flask map_ingest / map_hub
   → /ws/map → browser
```

If FAST-LIO2 processes fewer than 10 scans per second, everything downstream
runs at that lower rate: fewer poses, fewer registered clouds, fewer new voxel
tiles. The browser map then looks like it is "slow", even though the browser,
the WebSocket and the voxel code are not the bottleneck.

Concrete evidence from this repo:

* The pipeline consumes **one** LiDAR stream at 10 Hz. `rosbag play` replays
  the bag at wall-clock rate, and the driver publishes at `publish_freq=10.0`
  (`scripts/start_live.sh`).
* FAST-LIO2's subscriber/converters are small queues. The converter launches
  with ROS defaults, and `slam_web_bridge.py` subscribes to
  `/cloud_registered` with `queue_size=2` (`slam_web_bridge.py:169`). When the
  estimator is slower than the sensor, ROS **drops** the queued scans; it does
  not buffer them for later. That is why a slow estimator produces a
  *decimated* map rather than a delayed complete one.
* This has already been observed on the laptop: the 2026-12-08 run of the
  967.5 s bag registered **2,163 states over 964 s = 2.24 Hz** (median dt
  200 ms) because Flask + DSM + exporter + bridge were competing for 4 cores,
  and the 2026-12-09/10 Release runs on the same bag reached **9.999 Hz**
  (~100 ms per state). Same bag, same estimator: the difference was CPU
  contention and build type. That is the exact failure mode to expect on a
  Nano.

### 1.3 Is this "a FAST-LIO2 bug"? No

`AGENTS.md` (2026-12-09 loop-1 diagnostic) measured the same estimator on a
clean run: gravity change 0.642°, return-to-start 0.063 m horizontal / 0.095 m
vertical, ground plane 1.62° from map Z. FAST-LIO2 is accurate here; it is
**throughput-bound**, not wrong.

### 1.4 What is different on the Nano (structural, not measured)

The Nano facts that exist in the repo:

| Fact | Value | Source |
|---|---|---|
| CPU count seen by the build | `nproc=2` | `nano_deployment_report.md` §10 |
| Free RAM during build | ~2.3 GB | same |
| FAST-LIO2 build | Release, 885,776 B, 2026-12-11 | same |
| Build time | 7 min 14 s with `-j1` | same |
| Runtime measurement | **measured 2026-12-14 — see §8**: 5 W `7.74 Hz`, MAXN `9.99 Hz` `/Odometry` | this file, §8 |

The Nano is a 4× Cortex-A57 design at ~1.43 GHz with shared LPDDR4. On such a
core, a single-threaded ESIKF + ikd-Tree doing ~20k points/frame is expected to
be several times slower than the laptop core that produced 9.999 Hz. Treat
"FAST-LIO2 will not sustain 10 Hz on the Nano" as an **estimate to verify**,
not a measured fact. (Also `nproc=2` means the pipeline has effectively two
hardware threads to share between ROS master, driver/converter, FAST-LIO2,
exporter, Flask, DSM and any browser running locally.)

Ranked by expected Nano cost, based on what the code actually does per frame:

1. **FAST-LIO2** — dominant: preprocessing, ESIKF iterations, ikd-Tree
   insert/query; single-threaded on aarch64 (`MP_EN` is not enabled in the ARM
   branch of `CMakeLists.txt`). This sets the map's update rate.
2. **Exporter voxel de-dup** — vectorised NumPy, `17.5 ms` per 19,968-point
   scan on the laptop at 2 M existing keys (`AGENTS.md`). ARM NumPy will be
   slower; it shares CPU with FAST-LIO2, so it both slows the map and steals
   cycles from the estimator.
3. **DSM worker** — `26 ms` median / `65–90 ms` p95 per 20k-point batch on the
   laptop. It also competes for the same cores (4 in MAXN, 2 in 5 W).
4. **Flask** — small now (`7.2 %` of one core with all three WebSockets on the
   laptop), so unlikely to be the Nano problem, provided the `/ws/points`
   busy-wait fix is in the build being run.
5. **Local browser** — only if the dashboard is opened *on* the Nano. The
   documented deployment is "backend on the Nano, browser on the laptop"
   (`optimization.md` §8), which moves all WebGL/colour work off the Nano.

Two Nano-specific traps already documented:

* `OPENBLAS_CORETYPE=ARMV8` is required or Python 3 dies with `SIGILL` (set
  automatically by `start_all.sh`/`start_slam.sh` on aarch64).
* A Debug FAST-LIO2 build is refused (`exit 4`); the Release rebuild was done
  on 2026-12-11.

### 1.5 The map also "stops growing" by design

Two bounded behaviours can look like slowness on a long run:

* The exporter sends **only new voxels** at 0.15 m. Once an area is mapped,
  rescanning it adds almost nothing, so a healthy map legitimately stops
  changing.
* `~max_voxels` defaults to **4,000,000** (~32 MB of int64 keys). When it is
  reached, new voxels are dropped and a warning is logged **once**
  (`slam_web_bridge.py:405-412`). On the 967 s laptop replay the map reached
  2,022,203 points / 148 tiles, i.e. it never hit the cap — but a long Nano
  run in a large area can.

### 1.6 How to settle it on the Nano (commands)

```bash
# the real answer: is FAST-LIO2 processing 10 Hz or less?
rostopic hz /livox/lidar /livox/lidar_custom /Odometry /cloud_registered
# CPU split (which process is the wall)
top -H -b -n1 | head -25
tegrastats                       # RAM / EMC / thermal on Jetson
curl -s http://127.0.0.1:5000/api/status | python3 -m json.tool
```

In `/api/status`, compare `cloud.fps` (live view) with the SLAM block's pose
age and map counters. If `cloud.fps ≈ 10` but map points/trajectory grow slowly,
the bottleneck is confirmed downstream of the driver, i.e. FAST-LIO2/exporter.

---

## 2. Per-stage latency: every number the repo actually has

`AGENTS.md` has no single end-to-end latency trace. The numbers below are the
measured per-stage costs from the 2026-12-09/10 sessions. "Latency" for a
streaming pipeline is best read as *per-frame service time* plus the batching
delay where a stage batches.

### 2.1 Map path (what feeds GLOBAL MAP and the DSM)

| Stage | Laptop measurement | Nano | Notes |
|---|---|---|---|
| Sensor accumulation → `/livox/lidar` | **100 ms** frame period (10 Hz) | same period | `publish_freq=10.0` in `start_live.sh`; the driver assembles ~100 ms of UDP points per message. Network itself is sub-ms on the dedicated NIC. |
| `livox_pc2_to_custom.py` (PointCloud2 → CustomMsg) | **0.2 ms**/scan (fast pre-serialised path, 19,968 pts); was **44.8 ms** | not measured | Byte-identical output; Python 3 benchmark was 83.6 → 17.8 ms. |
| FAST-LIO2 (one state) | **~100 ms** (9,999 states / 967.1 s = **9.999 Hz**), CPU ~74–90 % of one core | **not measured**; expected > 100 ms | This is throughput (it includes waiting for input), not pure compute; the repo has no internal timer instrumentation for the ESIKF. |
| Exporter voxel insert + tile build | **17.5 ms**/scan at 2 M existing keys (was 243.2 ms) | not measured | Vectorised `slam_voxel.VoxelIndex`; 20 m tiles. |
| Exporter → TCP 8766 → `map_ingest` | loopback, a few ms per tile message | not measured | Only new voxels are sent; steady-state deltas are small. |
| `map_hub` → `/ws/map` snapshot | **0.1 ms** encode (reuses pre-encoded tile messages); was 27 ms for a 2 M-point map | not measured | The *transfer* is still ~32 MB for a 2 M-point map on connect. |
| `/api/status` | **2.1 ms** (was 17.5 ms) | not measured | 2 s `/proc` scan cache. |
| Flask total, all three WebSockets + status poll | **7.2 %** of one core (was 101 % with the busy-wait bug) | not measured | Measured with the real protocols at live rates. |

End-to-end order of magnitude for the map on the laptop:
`100 ms (sensor window) + 0.2 ms (converter) + ~100 ms (FAST-LIO2) + ~18 ms
(exporter) + loopback/WebSocket` ≈ **~220–240 ms** from photons to tile bytes
in the backend. This is a budget built from per-stage measurements, **not** a
timestamped end-to-end trace.

### 2.2 DSM branch (from the same map stream)

| Stage | Laptop measurement | Notes |
|---|---|---|
| Batch threshold | 20,000 points **or** 2 s, whichever first | `--batch-points 20000`, `--flush-interval 2.0` |
| Stage 1–5 compute (corridor → 0.3 m noise → rank-3 per cell → median-of-3 → pit/spike) | **26.3 ms median**, p95 **65–90 ms** per 20k batch | 74 batches of the Gate A map; Gate A live p95 77.7 ms |
| `publish_latency_p95` reported in `/api/status` | **2.24 s** | This is **not** compute: it is the age of the oldest buffered point when the batch flushes, dominated by the 2 s batching interval at ~2,000 map points/s. |
| GeoTIFF export | every 20 s; ~200 KB (218×248 Float32) | Written outside the grid lock since 2026-12-10. |

### 2.3 Live view path (independent of SLAM)

```
/livox/lidar → ros_bridge.py → TCP 8765 → FrameHub → /ws/points → browser
```

| Stage | Value | Notes |
|---|---|---|
| Frame size / rate | 19,968 pts × 16 B ≈ **319 KB** per frame, 10 Hz ≈ **3.2 MB/s** per client | `LVP1`, x/y/z/intensity |
| `ros_bridge` extraction | not benchmarked separately | vectorised NumPy (`np.frombuffer` + slice assignment); no per-point Python loop |
| Bridge queue | max **2** frames, oldest dropped | `ros_bridge.py` `_on_cloud` |
| FrameHub | keeps **only the newest** frame | slow browser skips frames, cannot slow ingest |
| Browser `applyFrame` | not measured; a JS loop over the frame for colour | 20k points is far below the 120k default cap |

The live view is roughly **one scan period (~100 ms) plus loopback/WebSocket
transfer**. It does not wait for FAST-LIO2.

### 2.4 Other measured performance facts (laptop)

* Full 16-minute replay (`recording_204159`, Release FAST-LIO2, loop closure
  off): 9,671 states / 967.1 s = **9.999 Hz**, 0 dropped, end-to-start
  **0.0707 m horizontal / 0.1444 m 3-D**, gravity change **0.5765°**.
* CPU (lifetime average) in a shorter run: `fastlio_mapping` **73.9 %**
  (max 97.4 %, RSS 235 MB), Flask 20.6 % (before the serving fixes), exporter
  4.1 %, DSM 3.3 %, converter 2.9 %.
* RAM: **2.88 / 3.73 GB** used, **0.70 GB swap** on the laptop.
* Browser (headless Firefox, laptop): ~**16 fps** in TOP at default framing,
  ~**7–8 fps** fully zoomed out.
* Loop closure (default **off**): +2.0 % CPU while idle; a correction rebuilt
  the map to **40 % of voxels / 30 % of trajectory vertices** and blocks the
  cloud callback for ~1–3 s on a laptop-class CPU.

### 2.5 Where the Nano shows higher numbers (now measured — §8)

**Measured on the Nano (2026-12-14):** in **5 W** mode FAST-LIO2 gives 7.74 Hz
`/Odometry`, 7.93 Hz `/cloud_registered`, 8.51 states/s, `fastlio_mapping`
77–84 % of one core; in **MAXN** mode it gives **9.99 Hz** `/Odometry`,
9.996 Hz `/cloud_registered`, **10.09 states/s** and `fastlio_mapping` 89.5 %.
Live cloud 9.9–10.1 fps in both; converter 13.6–15.5 %, bridge ~12 %, Flask
8–12 %, exporter 7–9 %, DSM 6 %; no thermal throttling. The ranking below matches the
measurement: the estimator dominates, the NumPy stages fit in the remainder.

1. FAST-LIO2 per-scan time (single-threaded, `MP_EN` disabled on aarch64) →
   fewer registered scans per second.
2. Exporter voxel de-dup (NumPy `lexsort`/`searchsorted`/`np.insert`) and DSM
   vector maths (both memory-bandwidth-heavy).
3. GeoTIFF/JSON writes on an SD card (every 20 s).
4. Driver + converter CPU (driver is C++, converter fast path is nearly free,
   so this is smaller than the estimator cost).
5. Thermal throttling under sustained load, which can outweigh all of the
   above.
6. Only if the browser runs on the Nano: WebGL rendering, which is why the
   documented deployment keeps the browser on the laptop.

---

## 3. RAM and disk: is everything stored in RAM? Where are `.bag` / `.pcd` saved?

### 3.1 During `.bag` playback

* `rosbag play` **streams** the bag from disk; it does not load the whole file
  into RAM. The 4.8 GB recording is read sequentially.
* Everything downstream holds only **bounded** buffers:
  * `ros_bridge`: at most 2 live frames (≈0.64 MB).
  * FrameHub: the latest frame only (≈0.32 MB).
  * `slam_web_bridge`: ROS queue 2 clouds, outbound queue **4096** messages,
    and a voxel index capped at 4 M keys (~32 MB of keys, plus per-tile point
    arrays).
  * `map_hub`: capped by `LIDAR_MAP_MAX_POINTS` (default **6,000,000** points,
    ≈96 MB of raw point bytes + Python overhead) and `LIDAR_MAP_MAX_TILES`
    (20,000); the event log is a `deque(maxlen=512)`.
  * `dem_service`: one batch buffer (20k points) plus the DSM grid
    (~21k cells × several float arrays in the Gate A run ≈ 1.5 MB).
  * Viewer JS: live buffers 300k points capacity (positions+colours ≈7 MB),
    map buffers bounded by the "Map budget" selector (default 1 M points
    rendered).
* The map therefore **does** grow in RAM while mapping, up to those caps. It
  is not the bag that is in RAM; it is the derived map/DSM state.
* Nothing is written to disk by a replay run except the DSM exports
  (`current.tif`, `dem_meta.json`) and logs, if the DEM worker is enabled.

### 3.2 In live mode — are we continuously saving anything?

**No, not by default.** This matches your observation.

* The dashboard itself never records `/livox/lidar` or the SLAM output.
* FAST-LIO2 is configured `pcd_save: pcd_save_en: false`
  (`config/mid360_web.yaml`), so it does **not** dump per-scan PCDs.
* The only continuous disk write in the documented live stack is the DSM
  GeoTIFF/JSON rewrite every `--export-interval` (20 s) by `dem_service.py`.
* A `.bag` is written **only if you launch the recorder**,
  `recording_scripts/record_sensors.sh` (or `--lidar`). It runs one
  `rosbag record -O <session>/lidar_data/livox_<stamp>.bag /livox/lidar
  /livox/imu`, with **no `--split`**; rosbag writes chunk-by-chunk to disk as
  it records, so the file itself is not held in RAM.
* A `.pcd` is produced **on demand**:
  * `GET /api/map/export.pcd` — serialises the in-memory `map_hub` tiles into a
    PCD download. It is not written to disk by the server.
  * The DSM GeoTIFF is `LIDAR_DEM_DIR/current.tif`.
  * There is no continuous PCD accumulation in live mode.

Caveat already documented in `AGENTS.md`: `/api/map/export.pcd` writes the
`POINTS` header from `stats()` and then streams the tile snapshot, so exporting
while mapping is still running can produce a header one or two tiles larger
than the body. Export from a finished run (or stop SLAM first).

---

## 4. How are TOP / FRONT / BACK / LEFT / RIGHT / FREE views constructed?

They are **camera presets over one shared scene**, not separate renderings and
not derived from FREE VIEW. All six views draw exactly the same geometry
buffers (`viewer.js`):

* One `THREE.Points` object for the live cloud (`this.points`), one for the
  map tiles (`this.mapGroup`) and one trajectory line.
* Two cameras are created once:
  * `this.camera` — `PerspectiveCamera(BASE_FOV = 72°)`, used by FRONT, BACK,
    LEFT, RIGHT and FREE.
  * `this.topCamera` — `OrthographicCamera`, used only by TOP.
* `setView(mode)` (`viewer.js:395`) only switches `this.viewCamera` and moves
  the camera:
  * TOP: `viewCamera = topCamera`, positioned at `(0,0,120)` in live mode or
    `(pose.x, pose.y, pose.z + 900)` in GLOBAL MAP, looking straight down; +X
    is "up" on screen (`topCamera.up = (1,0,0)`), so +Y points left.
  * FRONT/BACK/LEFT/RIGHT: the perspective camera is placed **at the sensor
    origin** and `lookAt` a unit direction (`+X`, `−X`, `+Y`, `−Y`); in
    GLOBAL MAP it is offset to the current pose and rotated by the pose
    quaternion.
  * FREE: the same perspective camera, but OrbitControls is enabled and can
    move its position/target (no longer pinned to the origin).
* Wheel zoom: the four side views narrow the **FOV** (camera does not move);
  TOP scales `topCamera.zoom`; FREE uses OrbitControls dolly.
* Colour modes, range rings and max-points apply to the shared buffers, so
  switching views costs no re-upload and cannot change the point count.

### 4.1 Why TOP looks less dense than FREE

There are four independent reasons, none of which is frame loss:

1. **Point sprite size collapses in an orthographic camera.** The cloud
   material is `size: 0.075, sizeAttenuation: true` (`viewer.js:253-259`,
   map material 0.11 m). Three.js r128 only applies size attenuation for a
   **perspective** projection. In the perspective views a point within a few
   metres covers many screen pixels (0.075 m at 2 m is several pixels at 1080p),
   so neighbouring points visually merge. In the orthographic TOP camera the
   sprite is `0.075 × devicePixelRatio ≈ 0.1–0.15 px`, which the GPU clamps to
   **1 pixel**. Every point is therefore a single dot, and the sampling pattern
   becomes visible. Zooming TOP changes the ortho extent, not the sprite size,
   so the dots stay 1 px and spread further apart.
2. **Default TOP framing shows only a 12 m box (live cloud only).** In the live
   cloud `TOP_HALF = 6` (`viewer.js:28`), i.e. ±6 m on the short axis, chosen to
   fit the 5 m ring. In GLOBAL MAP the TOP view instead fits the whole map:
   `setView('top')` calls `_fitTopToMap()` (`viewer.js:405`, `923`), which sets
   `zoom = TOP_HALF / max(radius*1.1, TOP_HALF)`. So this reason applies to the
   live view, not to the map.
   A Mid-360 scan reaches ~40 m, so most of the frame's points are outside the
   default view. You must zoom out (down to 0.15×, half-height 40 m) to see the
   whole cloud. In FREE VIEW the default camera is 24 m back and can be dollied
   in/out freely, so it naturally shows the whole cloud.
3. **A single scan is not a filled surface.** The Mid-360 has four laser
   lines; the lowest beam at about −7° reaches the ground at roughly 9–13 m for
   a 1.1–1.6 m sensor height (measured in `AGENTS.md`). Projected from above,
   one 10 Hz frame is a set of arcs/rings plus walls, not a dense carpet. FREE
   VIEW's perspective foreshortening and enlarged near sprites hide that.
4. **Depth testing stacks heights.** Looking down, the image at each pixel
   keeps the nearest (highest) point, so ground and wall points behind the roof
   or canopy are hidden.

In GLOBAL MAP, TOP additionally applies the **map budget** decimation:
`_mapStrideFor()` decimates when the map exceeds `mapMaxPoints` (default
1,000,000 rendered points, `viewer.js:663-665`). The live cloud does not hit its
decimation at 20k points (default cap 120,000 → `stride = 1`), so the live TOP
sparsity is **not** caused by the max-points control.

If you want TOP to look denser without changing data: raise the point size for
the ortho camera (or use a high perspective camera instead of ortho), or view
the accumulated map rather than one scan. Neither is implemented today.

---

## 5. "Are we losing frames?" — every place a frame can be dropped

| Place | Behaviour | At 20k pts / 10 Hz |
|---|---|---|
| Livox driver | fixed `publish_freq = 10.0`; no decimation setting | 10 frames/s |
| `rosbag play` | real-time replay | timing source |
| Converter subscription | ROS queue (default small); a slow consumer drops | normally 0 |
| FAST-LIO2 input | ROS queue 2; **drops** if the estimator is slower than input | 0 on the laptop at 9.999 Hz; **on the Nano: 7.74–8.51 Hz in 5 W (15–23 % of scans skipped), 9.99–10.09 Hz in MAXN (none skipped) (§8)** |
| Exporter (`slam_web_bridge`) | queue 4096, drop-on-full, counted in `dropped` and shown in stats | 0 in the 967 s run |
| Exporter voxel cap | drops new voxels once `max_voxels` is reached (warn once) | cap 4 M; map reached 2.02 M |
| Live bridge | per-topic ROS queue 1, internal queue max 2, oldest dropped | can drop under CPU starvation |
| FrameHub → `/ws/points` | **latest frame only**; a slow browser skips frames by design | browser may skip; server ingest is unaffected |
| Viewer `maxPoints` | stride decimation above the cap | 20k < 120k → stride 1 |
| Viewer map budget | stride decimation above 1 M rendered map points | depends on map size |
| DSM worker | consumes only **new voxels** the exporter sends (already de-duplicated at 0.15 m) | by design; not a frame-count path |

So: **no frames are lost merely by switching to TOP**, and none are lost in
the normal 20k-point live view. Frames *are* deliberately dropped by
latest-only hubs so one slow client cannot stall the pipeline, and FAST-LIO2
will drop scans if it cannot keep up — which is exactly the thing to watch on
the Nano.

---

## 6. Quick answer summary

| Question | Answer |
|---|---|
| Why is the global map slow on the Nano? | The map is slaved to FAST-LIO2's realised scan rate. On a slow/contended host FAST-LIO2 falls below 10 Hz, ROS queues drop scans, and the map grows in a decimated form. Not a map-rendering bug. **Measured on the Nano (2026-12-14): 5 W → 7.74 Hz `/Odometry`, 7.93 Hz `/cloud_registered`, 8.51 states/s; MAXN → 9.99 / 9.996 / 10.09 Hz, i.e. no decimation — §8.** |
| Driver frame time | ~100 ms (10 Hz `publish_freq`), same on both machines. |
| Converter time | 0.2 ms/scan on the laptop fast path (was 44.8 ms). |
| FAST-LIO2 frame time | ~100 ms/state on the laptop (9.999 Hz, 74–90 % of one core); ~446 ms/state (2.24 Hz) on the same laptop when contended; Nano unmeasured, expected slower. |
| Exporter time | 17.5 ms/scan at 2 M existing voxel keys on the laptop. |
| DSM time | 26 ms median / 65–90 ms p95 per 20k-point batch; the 2.24 s `publish_latency` is the 2 s batching delay, not compute. |
| Is the bag loaded into RAM? | No — `rosbag play` streams it. The derived map/DSM state grows in RAM up to explicit caps. |
| Does live mode save `.bag`/`.pcd` continuously? | No. No bag unless `record_sensors.sh` is run; no PCD unless FAST-LIO2 `pcd_save_en` is enabled (it is false) or `/api/map/export.pcd` is downloaded; only the DSM GeoTIFF is rewritten every 20 s. |
| Why is TOP sparser than FREE? | Same buffers. Orthographic projection makes every point a 1-pixel sprite, the default TOP framing is only ±6 m, and a single 4-line scan is ring-shaped. Not frame loss. |
| Are TOP/FRONT/... derived from FREE? | No. They are camera presets over one shared scene/geometry. |

---

## 7. Recommended verification on the Nano (read-only, no code change)

> **This was done on 2026-12-14 — results in §8.** The commands below are kept
> because they are the reproducible recipe; `tools/nano_bench_slam.sh` and
> `tools/nano_bench_full.sh` automate steps 1–3.

```bash
# 1. Is the estimator keeping up?
rostopic hz /livox/lidar /livox/lidar_custom /Odometry /cloud_registered
# expect ~10 Hz for the first two; if /Odometry and /cloud_registered are lower,
# the map rate is limited by FAST-LIO2.

# 2. Which process owns the CPU?
top -H -b -n1 | head -25
tegrastats

# 3. Is the dashboard dropping or decimating?
curl -s http://127.0.0.1:5000/api/status | python3 -m json.tool
# cloud.fps, cloud.total_frames, slam pose age, map.points, map.tiles

# 4. Is it thermal?
cat /sys/devices/virtual/thermal/thermal_zone*/temp
```

Compare those numbers with the laptop table in §2 before changing any
parameter. The runtime knobs that trade quality for Nano speed are documented
in `optimization.md` §3 (`point_filter_num` 3→5, `max_iteration` 3→2,
`det_range` 100→60, `cube_side_length` 1000→200).

---



---

## 8. Measured on the Jetson Nano (2026-12-14) — replaces every "expected" above

This section is **measured on the Nano**, not estimated. Same bag as the laptop
Gate A runs, so the comparison is apples-to-apples:

`~/sayooj/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag`
(967.5 s, 4.8 GB, `/livox/lidar` 10 Hz, `/livox/imu` 201.7 Hz).

It was measured **twice — 5 W and MAXN** — because the first pass was taken in
5 W by accident. The short version: **5 W is what made the Nano look slow.** In
MAXN the Nano runs FAST-LIO2 at the full 10 Hz, exactly like the laptop.

### 8.1 The machine (measured)

| item | value |
| --- | --- |
| host | `tegra-ubuntu`, aarch64, Ubuntu 18.04.6, ROS Melodic |
| power mode | **MAXN** (`nvpmodel -q` → `NV Power Mode: MAXN`, id 0). The first pass below was taken in **5 W mode**, hence `nproc = 2` / `online = 0-1`; in MAXN it is `nproc = 4` / `online = 0-3` |
| cores | MAXN: `nproc = 4`, `/sys/devices/system/cpu/online = 0-3`. 5 W: `nproc = 2`, `online = 0-1` (the two extra cores are powered down by the 5 W nvpmodel entry, **not** by `maxcpus`/kernel config) |
| RAM | 3,955 MB total, ~2,365 MB available; swap active (`kswapd0` during runs) |
| disk | 59 GB total, 43 GB used, **13 GB free (77 %)** on the SD card |
| governor | `schedutil`, 921.6 MHz idle (5 W); MAXN idles at 1224 MHz, max 1479 MHz; `/usr/bin/jetson_clocks` present (not used in either run) |
| thermals | 19–50 °C, no throttling |
| repo / SLAM | `~/sayooj/LiDARdashboard` @ `4b4df74` (has the 2026-12-10 Flask fixes), `~/mx_ws`, `livox_ros_driver2`, loop closure off |
| laptop (reference) | Intel i5-6300U, 2C/4T, 9.999 Hz on this bag |

Both modes were measured with the *same* bag and the *same* two harnesses, so
5 W → MAXN is a clean A/B of the power mode alone. Raw logs:
`/tmp/nano_bench/5w/` (5 W) and `/tmp/nano_bench/maxn/` (MAXN).

Method: `tools/nano_bench_slam.sh` (SLAM half) and `tools/nano_bench_full.sh`
(full `start_all.sh`), copied to the Nano and run detached with results written
incrementally to `/tmp/nano_bench/`. The 5 W pass is in `.../5w/`, the MAXN pass
in `.../maxn/`; the Nano's network dropped twice under load (no reboot). Before
the MAXN pass the mode was verified with `nvpmodel -q`, `nproc` and
`/sys/devices/system/cpu/online`.

### 8.2 Rate: how slow is it?

| signal | Nano **5 W** | Nano **MAXN** | laptop | ideal |
| --- | ---: | ---: | ---: | ---: |
| `/livox/lidar` (input) | 9.994 Hz | 9.999 Hz | 10.0 Hz | 10 Hz |
| `/livox/lidar_custom` (converter out) | 9.987 Hz | 10.003 Hz | 10.0 Hz | 10 Hz |
| **`/Odometry`** | **7.743 Hz** | **9.994 Hz** | 9.999 Hz | 10 Hz |
| `/cloud_registered` | 7.932 Hz | 9.996 Hz | ~10 Hz | 10 Hz |
| `mat_pre.txt` state rate (55 s) | 8.51 Hz | **10.09 Hz** | 9.999 Hz | 10 Hz |
| frame budget per scan | 129 ms | **~99 ms** | ~100 ms | ≤ 100 ms |

**In MAXN the Nano reaches 10 Hz: no scans are skipped, and the rate matches the
laptop.** In 5 W mode FAST-LIO2 only managed 7.7–8.5 Hz (15–23 % of scans
dropped by the queue-2 subscriber, launch logs `No point, skip this scan!`).
Everything else was already fine in both modes (converter ~10.0 Hz out), so the
5 W deficit was purely the estimator running out of clock/core.

So the earlier "the Nano can only do ~8 Hz" conclusion was really **"a 5 W Nano
can only do ~8 Hz"**. In the mode people actually run mapping in (MAXN), the
front end keeps up with the sensor.

### 8.3 Full stack (`start_all.sh`) — same conclusion, live view unaffected

90 s of the same bag, `/api/status` every 10 s, **MAXN** (previous run was 5 W):

| t | live cloud | SLAM | map | DSM |
| --- | --- | --- | --- | --- |
| +10 s | 10.19 fps / 20,064 pts | offline (still booting) | — | — |
| +20 s | 9.93 fps / 20,064 pts | mapping, connected | 41,098 pts / 33 tiles | 1,343 cells |
| +30 s | 9.94 fps / 19,968 pts | mapping, connected | 56,404 pts / 36 tiles | 1,556 cells |
| +50 s | 9.94 fps / 20,064 pts | mapping, connected | 73,355 pts / 37 tiles | 1,661 cells |
| +70 s | 9.93 fps / 19,968 pts | mapping, connected | 138,058 pts / 47 tiles | 3,216 cells |
| +90 s | 9.94 fps / 19,968 pts | mapping, connected | **182,648 pts / 51 tiles** | **3,800 cells** |

Compared with the 5 W run at the same +90 s, the map is **182,648 vs 116,812
points (+56 %)** and the DSM **3,800 vs 2,391 cells (+59 %)** — i.e. the map now
grows at the full 10 Hz instead of ~8 Hz. Pose age is **0.09 s** in MAXN
(5 W ≈ 0.13 s).

* **Live cloud holds 9.90–10.19 fps at ~20k points** in both modes. It comes from
  `ros_bridge` straight off `/livox/lidar`, so it does not depend on FAST-LIO2 —
  this is why the dashboard looks live even when the map lags (5 W).
* `slam.status = mapping`, `connected = true`, DSM `error = null`, exporter
  `dropped = 0`, `queue` never full.
* `map.trajectory_points` is the correct status key (not `map.trajectory`);
  `slam.pose_age_s` (not `pose_age`) is the pose-age key.

### 8.4 What else causes the delay (measured, in order of size)

CPU is in % of **one** core, `top -b`, full stack. `fastlio_mapping` is the only
process that rises with the extra frames (it does 10/s instead of 7.7/s); the
others move by a few points either way, i.e. noise:

| process | 5 W % | MAXN % |
| --- | ---: | ---: |
| `fastlio_mapping` | **76.5** (84.2 SLAM-only) | **89.5** |
| converter `python2` | 13.6 | 15.5 |
| `lidar_web_bridge` `python2` | 13.3 | 11.5 |
| Flask `python3` | 12.4 | 7.9 |
| `rosbag play` | 10.2 | 8.6 |
| exporter `python2` | 8.7 | 7.2 |
| `dem_service` `python3` | 5.6 | 6.2 |
| `kswapd0` (swap) | 2.5 | — |
| `mmcqd/1` (SD I/O) | 1.5 | 0.7 |

1. **FAST-LIO2 frame cost.** At 5 W it was ~129 ms/frame against a 100 ms
   budget, so 15–23 % of scans were dropped. MAXN raises the clock (up to
   1479 MHz vs the 5 W cap) and restores all 4 cores, bringing the cost to
   ~99 ms/frame — just inside budget. `MP_EN` is still x86-only
   (`slam_ws/src/FAST_LIO/CMakeLists.txt`), so ARM preprocessing stays
   single-threaded; MAXN wins through clock, not through extra threads.
2. **The 2 cores were a power-mode artefact, not a hardware/kernel limit.**
   `nvpmodel` in 5 W powers down `cpu2`/`cpu3`; MAXN brings them online. There
   is nothing to "fix" in the kernel, and `maxcpus=4` in the cmdline is not the
   cause.
3. Everything else shares the cores: bridge + Flask + converter + exporter + DSM
   ≈ 45 % of a core combined in MAXN — comfortably inside the remaining 3 cores.
4. Swap and SD I/O on 3.9 GB RAM and a 4.8 GB bag: not a limiting factor in
   MAXN (kswapd0/memcqd dropped out of the top table).
5. No thermal throttling observed in either mode.

Latency picture (MAXN): live cloud ≈ one frame (~0.1 s) + TCP hop; map pose
≈ 0.09 s; DSM ≈ flush (2 s) + publish. The map is never delayed by seconds; in
5 W it was **decimated in count**, in MAXN it is not decimated at all.

### 8.5 Why TOP looks sparser than FREE (now confirmed, not estimated)

Root cause is in `webapp/static/js/viewer.js` + the vendored three.js r128, and it
is a **rendering** effect, not lost data:

* live material `size: 0.075, sizeAttenuation: true` (`viewer.js:253-259`); map
  material `size: 0.11` (`viewer.js:274-276`).
* three r128 applies the attenuation only for perspective cameras:
  `if (isPerspective) gl_PointSize *= (scale / -mvPosition.z);`. TOP uses
  `OrthographicCamera`, so `gl_PointSize` stays at 0.075 **pixels** and the GPU
  clamps it to **1 px**. In FREE/FRONT/etc. the same 0.075 m becomes several
  pixels.
* Live TOP also frames only ±6 m (`TOP_HALF = 6`) → ~50 px/m, so 20k points are
  isolated 1-px dots. In GLOBAL MAP, `_fitTopToMap()` fits the whole map instead,
  so this part is live-only.

**Fixes, cheapest first (not implemented):**
1. camera-aware material: in TOP set `size ≈ 1.6–2.0` with
   `sizeAttenuation = false`, restore on leaving TOP (live and map) — makes TOP
   look as dense as FREE;
2. a user point-size slider;
3. an `onBeforeCompile` minimum-pixel-size shader for ortho cameras;
4. raise the browser map budget (`mapMaxPoints`, default 1 M) if the map is large.

### 8.6 How long can we record?

Recording rate is unchanged by power mode (it is the driver writing the bag):
**5.28 MB/s ≈ 19.0 GB/h**, so 13 GB free ≈ **41 min**. What changed in MAXN is
the *map* growth rate: **182,648 points / 90 s ≈ 2,030 voxels/s**, up from
~1,300–1,460/s at 5 W and now essentially the laptop's 2,090/s.

| limit | cap | time (MAXN ≈ 2,030/s) |
| --- | ---: | ---: |
| **SD card free space** | **13 GB** | **≈ 41 min**; stop by ~35 min |
| exporter `max_voxels` | 4,000,000 | ≈ 33 min |
| `map_hub.max_points` | 6,000,000 | ≈ 49 min |
| browser `mapMaxPoints` | 1,000,000 | ≈ 8 min, then the map visibly thins (stride decimation) |
| `MAP_MAX_TILES` | 1,600 | well over an hour |

**Practical answer: ~33–40 minutes per recording on this Nano.** In MAXN the
exporter's 4 M-voxel cap (~33 min) now arrives slightly before the SD card
(~41 min); at 5 W it was the SD card that bound first. Either way the *displayed*
map starts thinning after ~8–10 minutes because of the browser's 1 M point
budget.

### 8.7 Two defects found while measuring (not fixed)

* `slam_web_bridge.py:256` `self.sock.sendall(message)` raises
  `AttributeError: 'NoneType' object has no attribute 'sendall'` when
  `_reader_loop`'s `finally` clears `self.sock` mid-send; `except socket.error`
  does not catch it, so the **sender thread dies**. It fired only at teardown in
  these runs (no number affected), but a Flask restart mid-session would stop
  map/trajectory updates until the exporter node restarts. Fix: guard
  `if self.sock is not None` and catch `(socket.error, AttributeError)`.
* `/api/status` exposes `map.trajectory_points`, not `map.trajectory` — benchmark
  scripts must use the former.

### 8.8 Limits of these numbers

* Windows measured: 120 s SLAM-half and 90 s full-stack, not the whole 967 s bag;
  no Nano drift/gravity/loop-closure numbers.
* Both modes were measured the same way. The SLAM-half run carries ~50 % of a
  core of `rostopic hz` measurement overhead; the full-stack run does not.
* **Power mode is the dominant variable.** 5 W (`nproc 2`, `online 0-1`) gives
  7.7–8.5 Hz; MAXN (`nproc 4`, `online 0-3`) gives 10.0 Hz. The 2-core state was
  caused by the 5 W nvpmodel entry, not by `maxcpus`/kernel configuration.
* `jetson_clocks` was **not** run in either mode, so these are the stock
  schedutil numbers, not the absolute ceiling.
* MAXN is a high-power mode: expect more heat and shorter battery life. Nothing
  about the application changes between modes — only `nvpmodel`. Worth knowing
  that the framing "the Nano is too slow" only holds if it is left in 5 W.

---

## 9. Your own full-bag Nano run (2026-12-14): 6.1 Hz, a six-minute backlog — not dropped frames

§8 measured 90–120 s windows under a controlled bench. This section is the
**whole 967.5 s bag** (`recording_204159`, the same bag the laptop Gate A runs
used) played on the Nano the way a user does it:
`SLAM_BACKEND=fastlio2 ./scripts/start_all.sh <bag>` in `~/sayooj/LiDARdashboard`,
FAST-LIO2 from `~/mx_ws` (`livox_ros_driver2`), loop closure off, Flask + DSM +
bridge all running.

### 9.1 Where the numbers come from

| source | what it gives |
| --- | --- |
| `~/mx_ws/src/FAST_LIO/Log/mat_pre.txt` | one row per **registered** scan: bag time, Euler, position, velocity, biases, gravity (`laserMapping.cpp:939`). Truncated per run, so it is exactly this run. |
| `/api/status` sampled every 10 s (96 samples, 955 s) | `map.points`, `map.tiles`, `map.trajectory_points`, exporter `dropped`, `queue`, DSM counters |
| converter frame counter, sampled every 5 s (192 samples) | how many CustomMsg frames actually reached FAST-LIO2 |

`mat_pre.txt` is the ground truth for FAST-LIO2 throughput: it is written by the
estimator itself and cannot be confused with what the exporter or the browser
received. Its path is `DEBUG_FILE_DIR("mat_pre.txt")` =
`ROOT_DIR + "/Log/"`, i.e. **the workspace `scripts/fastlio2_ws.sh` selects**,
not a fixed path.

### 9.2 The two rates, measured

| signal | value |
| --- | ---: |
| converter → FAST-LIO2 | **9,600 frames / 955 s = 10.05 Hz** (median interval rate 10.00, range 9.85–10.15, 0 zero-count intervals) |
| FAST-LIO2 registered | **5,874 scans**, covering bag time **0.30 → 587.60 s** of 967.5 s = **60.7 %** |
| effective registration rate | **6.15 Hz** over the 955 s sampled run (5,874 / 955 s) |
| wall cost per registered scan | **163 ms** (955 s / 5,874) |
| input rate | 10 Hz = 100 ms budget |

So FAST-LIO2 consumed **61 % of the bag before the run ended**. The converter
was clean (10.05 Hz, no gap) — **the estimator is the wall**, and it is 1.6× too
slow for real time.

### 9.3 Backlog, not skipped scans — and why that matters

A frame-skipping estimator (processing newest, discarding old) would show
**gaps** in `mat_pre` time: `dt = 0.2 s`, `0.3 s`, … Instead:

| `mat_pre` interval statistic | value |
| --- | ---: |
| median `dt` | **0.100 s** (10.0 Hz) |
| max `dt` | **0.107 s** |
| intervals > 0.15 s | **0** |
| intervals > 0.5 s | **0** |

The 5,874 rows are a **contiguous prefix** of the bag with no holes, ending at
t = 587.6 s. The `No point, skip this scan!` message appears **once**, at
startup, not 3,700 times.

The missing 3,726 frames (9,600 − 5,874) were therefore **still queued** when
the run was torn down:

```
3,726 frames of bag ≈ 373 s of lag  ≈ 1.38 GB of CustomMsg
      (19 B/point × ~19,968 points ≈ 379 KB per frame)
```

They fit because FAST-LIO2 subscribes with an unbounded queue:

```cpp
// slam_ws/src/FAST_LIO/src/laserMapping.cpp:845-848
nh.subscribe(lid_topic, 200000, livox_pcl_cbk);   // 200,000 messages
nh.subscribe(imu_topic, 200000, imu_cbk);
```

That is why the failure is invisible: `/Odometry` keeps publishing, the exporter
reports `dropped=0, queue=0`, the DSM keeps growing, and the only symptom is
that **the global map is ~6 minutes behind the bag** at the end and the last
39 % of the walk is never mapped.

### 9.4 What the dashboard showed

| t (end of run) | value | meaning |
| --- | ---: | --- |
| `map.points` | 1,185,898 | 1,240 voxels/s (bench MAXN: 2,030/s, laptop: 2,090/s) |
| `map.tiles` | 105 | map is still growing, not capped |
| `map.trajectory_points` | 2,221 | ≈ 6 Hz of poses |
| exporter `dropped` / `queue` | 0 / 0 | **no evidence of a problem** — the backlog is upstream of it |
| live cloud | ~10 fps, ~20k pts | unaffected (the bridge reads `/livox/lidar` directly) |

This is exactly the trap: every number the dashboard exposes looks healthy. Only
the estimator's own log reveals the 39 % shortfall.

### 9.5 The estimate itself was fine

On the 61 % it did process:

| check | value | verdict |
| --- | ---: | --- |
| \|g\| first / last | 9.8090 / 9.8090 m/s² | correct |
| gravity drift over 587 s | **0.881°** | small |
| position z span | −0.661 … +0.660 m (1.32 m) | level walk, no climb |
| max inter-scan position jump | **0.079 m** | no divergence |
| end pose | (2.64, −23.10, 0.62) m | agrees with the laptop run to 0.4–1.6 m over the same prefix |

So this is **not** an estimator-quality problem and not a "map looks wrong"
problem — it is a **deadline** problem. FAST-LIO2 is doing correct work, just
not fast enough, and nothing tells you that.

### 9.6 Why this run was slower than the bench (163 ms vs 99 ms)

| comparison | ms/scan | ratio |
| --- | ---: | ---: |
| this full-bag run | **163** | 1.00 |
| MAXN bench (§8, SLAM half) | 99 | 1.65× faster |
| 5 W bench (§8, SLAM half) | 129 | 1.26× faster |

It is slower than **either** measured mode, so it is not simply "the Nano was in
5 W". Honest statement of what is and is not known:

* the power mode **during this run could not be recovered** — `journalctl` has no
  `nvpmodel` records for that window (the mode was changed afterwards, and the
  Nano now reports MAXN);
* the **full stack** was running (Flask, DSM worker, bridge, exporter), unlike
  the SLAM-half bench;
* the **Cloudflare tunnel was up** (`/tmp/lidar_cf_tunnel.log`, 06:50) —
  `cloudflared` plus a browser tab is extra load the bench did not have;
* the bag is read from the SD card (5.28 MB/s) while the map and DSM write to
  the same card.

Most likely it is a combination of a low-power mode and full-stack contention.
The measurement that would settle it is the same bag with `nvpmodel` pinned and
`top` sampled — which is what the proposed logger below does automatically.

### 9.7 What to do about it (proposed, not implemented)

**1. Record the evidence on every run.** `start_all.sh` should start a small
sampler that writes `logs/run_<timestamp>/`:

* `/api/status` at 1 Hz (cloud fps/points, SLAM status, pose age, map
  points/tiles/trajectory, DSM cells/batches, `dropped`, `queue`);
* per-process CPU %, RSS and swap from `/proc` for `fastlio_mapping`,
  the converter, bridge, exporter, Flask and `dem_service`;
* `nvpmodel -q`, `nproc`, `/sys/devices/system/cpu/online`, governor;
* FAST-LIO2 backlog = converter frames delivered − `mat_pre` rows, plus
  `mat_pre` Hz over sliding windows;
* an end-of-run summary line such as
  `FAST-LIO2 processed 5874 of 9600 scans (61.2 %), mean 163 ms/scan, backlog 373 s`.

The `mat_pre` path must be resolved through `scripts/fastlio2_ws.sh`, never
hardcoded, because the laptop (`~/pdal_dem/fastlio_ws`) and the Nano (`~/mx_ws`)
differ.

**2. Make the backlog visible instead of silent.** A 200,000-message queue
(a) hides the shortfall and (b) holds ~1.4 GB of stale scans on a 3.9 GB board.
Bounding it (e.g. 2–5, or `ros::TransportHints().tcpNoDelay()`) turns the same
situation into an explicit "dropped N scans" line in the log, and caps memory.
It does **not** make the Nano faster — it makes the failure honest.

**3. Only then** decide whether the Nano needs to be faster (MAXN + full stack
measured, cheaper `point_filter_num`, smaller `max_iteration`, or the laptop for
long sessions). Shortening the queue first is what makes those experiments
trustworthy.

### 9.8 Reproducing this check on any run

```bash
# 1. where FAST-LIO2 wrote its state log for the workspace it used
source scripts/fastlio2_ws.sh
ws="$(fastlio2_find_workspace "$PWD")"
ls -l "$ws/src/FAST_LIO/Log/mat_pre.txt"

# 2. scans registered and the bag time they cover
python3 - "$ws/src/FAST_LIO/Log/mat_pre.txt" <<'PY'
import sys, numpy as np
t = np.loadtxt(sys.argv[1], usecols=0)
dt = np.diff(t)
print("rows      :", len(t))
print("bag t     : %.1f s" % t[-1])
print("median dt : %.3f s  (%.2f Hz)" % (np.median(dt), 1/np.median(dt)))
print("gaps>0.15s:", int((dt > 0.15).sum()), "  -> >0 means frames were SKIPPED")
PY

# 3. compare with the converter (input) rate
rostopic hz /livox/lidar_custom -w 100
```

A `mat_pre` span that stops early with **zero gaps** is a backlog. A `mat_pre`
span with **gaps** is frame skipping. The two have different fixes.
