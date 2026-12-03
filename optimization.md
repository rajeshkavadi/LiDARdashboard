# Optimization backlog — LiDAR web dashboard

Everything that can be done to make this project faster or lighter, ordered by
where the time actually goes. Written for the current stack (ROS Melodic, Python
2 bridge, Python 3 Flask backend, Three.js front end, FAST-LIO2 or the bundled
ICP odometry, PDAL DEM worker), and aimed at the weak end of the deployment
range: **Jetson Nano (4 GB, aarch64)** feeding a browser on another machine.

> Nothing in this file has been implemented or measured as part of writing it.
> "Expected" gains are engineering judgement from the code as it stands, not
> benchmark results. Section 1 tells you how to measure before/after on your own
> hardware — do that first, then pick from the ranked list in section 2.

---

## 1. What to measure, and where

### 1.1 Establish the baseline

```bash
# sensor rates and the SLAM output rate
rostopic hz /livox/lidar /livox/imu /Odometry /cloud_registered

# who is eating the CPU (Nano)
top -H -b -n1 | head -25
tegrastats                       # Jetson only: RAM, EMC bandwidth, temperatures
cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq

# backend health (frame rate, drops, map size, DEM state)
curl -s http://127.0.0.1:5000/api/status | python3 -m json.tool
```

Known numbers from earlier sessions (`README.md` §13.6, `context.md`):

| Quantity | Measured before |
|---|---|
| Live cloud, Mid-360 bag | ~10 fps, ~20,064 points/frame |
| Live cloud, dense `demo1.bag` | ~10 fps, 152,400 points rendered (167,616/frame at source) |
| Bundled ICP odometry, `OutdoorRoad_cut1.bag` | 36.8–41.7 fps offline |
| Dashboard in headless Firefox | ~16 fps (TOP, default zoom), ~7–8 fps fully zoomed out |
| DEM grid on the 45 s bag | ~170×170 @ 0.5 m, 122k ground points |
| Map after ~60 s | 800k–1.07M voxel points over 160–644 tiles |

### 1.2 Per-stage timing you can add cheaply

- **ROS side:** wrap callbacks with `time.time()` and print a 5 s rolling
  average (the bridge and exporter already log a periodic line; extend it).
- **Bridge→backend:** `ss -tin` shows the TCP queue on 8765/8766. A standing
  queue means the consumer is slow.
- **Backend:** Flask dev server logs per request; add a counter around the
  `/ws/points` and `/ws/map` send loops.
- **Browser:** DevTools → Performance, record 10 s. Watch for garbage-collection
  spikes (buffer churn) and long `requestAnimationFrame` frames.
- **Nano build size:** `size slam_ws/devel/lib/fast_lio/fastlio_mapping`.

---

## 2. Ranked shortlist

| # | Change | Where | Expected effect | Effort | Risk |
|---|---|---|---|---|---|
| 1 | Don't run RViz on the Nano | `fast_lio/mapping_mid360.launch` starts RViz by default (`rviz:=true`); pass `rviz:=false` | Frees a whole core and a large amount of RAM | 0 | none |
| 2 | `point_filter_num` 3 → 5, `max_iteration` 3 → 2 | FAST-LIO2 config / launch | ~25–40% less SLAM CPU | minutes | small accuracy loss |
| 3 | `pcd_save_en: false` | `FAST_LIO/config/mid360.yaml` | stops unbounded disk writes and I/O stalls | 1 line | none |
| 4 | Skip `livox_pc2_to_custom.py` when the driver can emit `CustomMsg` | launch/config | removes a full Python per-point loop at 10 Hz | minutes | needs driver config |
| 5 | Vectorise the exporter's voxel loop | `slam_web_bridge.py` | 3–10× less CPU on the map export path | ~1 h | medium |
| 6 | Cap map tiles / points sent to the browser | `LIDAR_MAP_MAX_POINTS`, `LIDAR_MAP_MAX_TILES` | bounds browser memory and GC | minutes | loses far-away detail |
| 7 | GPU-side colouring (shader) instead of per-point JS loops | `viewer.js` | large frame-time win in GLOBAL MAP | ~half a day | medium |
| 8 | Merge map tiles into batched geometries | `viewer.js` | fewer draw calls when there are hundreds of tiles | ~half a day | medium |
| 9 | Enable frustum culling for map tiles | `viewer.js` (`frustumCulled = false` today) | skip off-screen tiles | ~1 h | needs bounding spheres |
| 10 | DEM resolution 0.5 → 1.0 m, or `NO_DEM=1` | `scripts/start_dem.sh`, `dem_service.py` | 4× fewer cells, PDAL much faster | minutes | coarser products |
| 11 | Run the web front end from the laptop, only data from the Nano | deployment | offloads all WebGL to the viewer | 0 | none |
| 12 | Halve the live frame density (`POINT_STRIDE=2`) | `scripts/start_bridge.sh` / `ros_bridge.py` | halves bridge/backend/browser work | minutes | sparser LIVE view |
| 13 | Build FAST-LIO2 as `Release`, strip, `-march=native` | `FAST_LIO/CMakeLists.txt` | 10–30% faster estimator | minutes | repo-wide edit |
| 14 | Widen `MP_EN` to aarch64 (preprocess only) | `FAST_LIO/CMakeLists.txt` | some parallel preprocessing on 4 cores | ~1 h | CPU contention with the rest |
| 15 | `jetson_clocks`, 10 W mode, better cooling | Nano OS | avoids thermal throttling (a 2× difference under load) | minutes | power/heat |

---

## 3. SLAM / FAST-LIO2

### 3.1 Reduce the point budget (highest leverage)

`point_filter_num` decides how many raw returns enter the ESIKF. At 3, the
Mid-360 delivers ~20k points/frame → ~6.7k into the filter; at 6 it is ~3.3k.
This is close to a linear saving in `preprocess + h_share_model + ikd-Tree
insert`, which is most of `laserMapping`'s CPU.

```yaml
# slam_ws/src/lidar_slam_bridge/config/mid360_web.yaml
preprocess:
  point_filter_num: 5        # was 3
mapping:
  det_range: 60.0            # was 100.0; shorter range, smaller tree
```

Also lower `max_iteration` (launch file, currently 3) to 2, and raise
`filter_size_surf`/`filter_size_map` from 0.3 to 0.4–0.5. Do **not** go below
`point_filter_num: 3` or above `filter_size_*: 0.6` — registration quality drops
visibly on the Mid-360's already sparse (4-line) scan pattern.

### 3.2 Map extent

`cube_side_length` (launch, currently 1000 m) bounds the local-map cube around
the sensor. The ikd-Tree only holds what is in the cube, so 1000 m keeps far more
history than a 45 s indoor/outdoor run needs. 200 m is enough for this dataset
and cuts tree size and rebuild cost.

`det_range: 100.0` in the config feeds FOV/range checks; 40–60 m is plenty for a
Mid-360 indoors and shortens the effective working set.

### 3.3 Publish-side costs

- `dense_publish_en: true` makes `/cloud_registered` carry the dense map
  contribution. Set `false` — the web exporter voxelises at 0.15 m anyway, so
  the extra points are discarded downstream.
- `scan_bodyframe_pub_en: true` (Path B config) builds and publishes a **second**
  full cloud per scan in the IMU frame. Nothing in the web stack subscribes to
  `/cloud_registered_body`; turn it off unless RViz needs it.
- `pcd_save_en: true` writes every scan to disk (`FAST_LIO/PCD/`). On a Nano SD
  card that is a guaranteed stall and eventually a full disk.

### 3.4 Build flags

`slam_ws/src/FAST_LIO/CMakeLists.txt` sets `CMAKE_BUILD_TYPE "Debug"` and then
overrides the flags with `-O3`. Clean that up:

```cmake
set(CMAKE_BUILD_TYPE "Release")          # instead of Debug
add_compile_options(-O3 -DNDEBUG)        # drop the debug assertions
```

then `catkin_make -DCMAKE_BUILD_TYPE=Release -j2` and optionally
`strip slam_ws/devel/lib/fast_lio/fastlio_mapping` (debug symbols can be most of
the binary size). `-march=native` helps on the target, but **only** build it on
the target — an `-march=native` x86 binary will not run on the Nano and vice
versa.

The ARM branch of the CMakeLists deliberately leaves `MP_EN` undefined
(`MP_PROC_NUM=1`): preprocess/ikd-Tree stay single-threaded on aarch64. Enabling
it for aarch64 is possible (the code only needs OpenMP), but on a 4-core Nano the
extra threads compete with the web backend; measure before keeping it.

### 3.5 Remove the PointCloud2→CustomMsg hop

`slam_ws/src/lidar_slam_bridge/scripts/livox_pc2_to_custom.py` builds a
`CustomPoint` Python object **per point** (`for i in xrange(count)`) at 10 Hz. On
a Nano that is a measurable chunk of one core, purely as an adapter. If the Livox
driver can publish `CustomMsg` natively, run FAST-LIO2 on that topic directly
(`fastlio2_guide.md` Path B) and delete the hop from the launch.

### 3.6 Odometry backend choice

If the Nano simply cannot run FAST-LIO2 at 10 Hz, the bundled ICP backend
(`lidar_odometry.py`, no build) is far cheaper but drifts and has no loop
closure. Keep FAST-LIO2 as the mapping backend and consider the ICP backend only
for quick field checks — do not mix the two on the same master (two `/Odometry`
publishers confuse the exporter).

---

## 4. ROS plumbing (bridge + exporter)

### 4.1 Live path (`ros_pkg/lidar_web_bridge/scripts/ros_bridge.py`)

- It already keeps at most **2** frames and drops stale ones, and it already
  ships **binary** `float32` XYZI. Good — don't reintroduce JSON.
- `POINT_STRIDE` (default 1) decimates at the source. On a Nano, `POINT_STRIDE=2`
  halves TCP bytes, numpy work, backend copies and browser upload with no
  visible change at typical view distances.
- `~max_points` caps a single frame; use it when a multi-LiDAR bag delivers
  150k+ point frames.
- `_extract` is already vectorised (`np.frombuffer` + slice assignment). The
  remaining cost is the Python-side `np.dtype` construction per frame; cache the
  dtype when `msg.fields`/`point_step` are unchanged (they practically always
  are). Small but free.
- Both bridge and backend copy the frame at least twice (header + payload). A
  single `bytearray`/`memoryview` send would save one copy. Micro-optimisation;
  only worth it if profiling shows memcpy on the stack.

### 4.2 Map path (`slam_web_bridge.py`)

- **The voxel loop is Python.** For each incoming cloud it iterates points,
  floors coordinates, packs a 63-bit key and queries a `set` per tile. At 10 Hz ×
  20k points this is the exporter's dominant cost and the first thing to
  vectorise:
  ```python
  keys = np.floor(points[:, :3] / voxel).astype(np.int64)   # Nx3
  packed = ((keys[:, 0] & 0x1FFFFF) << 42) | ((keys[:, 1] & 0x1FFFFF) << 21) | (keys[:, 2] & 0x1FFFFF)
  new = np.unique(packed)                                   # dedupe in C
  ```
  then subtract the existing per-tile set with `np.setdiff1d` (or keep a single
  global `set` and update it from the vectorised result). This moves the tracker
  from a Python loop to a handful of C loops and is where most of the exporter's
  frame budget sits.
- Trajectory sampling runs `sqrt` per pose; negligible today but it runs under a
  lock. Keep the lock window short.
- Queue depth is 4096 with drop-on-full; that is what protects the backend. Do
  not raise it on a Nano — dropping old scans is the correct behaviour when the
  map path falls behind.
- `~voxel_size` 0.15 m is already coarse for a Mid-360; 0.2–0.25 m cuts voxel
  count ~2–3× at modest visual cost, and `max_voxels` (2M) then binds later.
  Tile size 20 m is fine; larger tiles mean fewer messages but bigger ones.

### 4.3 Protocol / backend

- `webapp/protocol.py` framing is binary and compact; no change needed.
- `frame_hub.py` keeps only the newest frame and shares the bytes object with
  every client — already optimal for this design.
- `/api/status` polling is cheap, but the front end polls on a timer; if you add
  more fields, push them over the existing WebSocket instead of adding pollers.

---

## 5. Web backend (Flask, port 5000)

- `app.run(threaded=True)` is the Flask **development** server. It is fine for
  one viewer; for several concurrent viewers use a real WSGI setup
  (`gunicorn --threads 4 -k gthread webapp.app:app`) — flask-sock needs a
  threaded worker, so do **not** use `gevent`/`eventlet` workers naively.
- Static files: confirm `webapp/static/vendor/` ships the **minified** Three.js
  build; if not, the parse cost is paid on every page load. Add long
  `Cache-Control` headers for `/static/vendor/*` and the versioned CSS/JS.
- Gzip: Flask does not compress responses by default. Three.js and `viewer.js`
  compress ~3–4×. A reverse proxy or `flask-compress` removes that from the
  tunnel's bill (the tunnel compresses too, but not on loopback).
- The map hub holds every tile in memory (`LIDAR_MAP_MAX_POINTS` default 6M,
  `LIDAR_MAP_MAX_TILES` 20000). On a Nano, 6M points × 16 B ≈ 96 MB before
  Python object overhead — set 1–2M and 2–4k tiles when RAM is tight.
- Exports (`current.tif`, `ground_points.pcd`, `dem_meta.json`) are served with
  `send_file`; enable conditional requests so repeated downloads are 304s.

---

## 6. Web front end (`viewer.js`, `app.js`, `dem_view.js`)

This is where a browser on a laptop, not the Nano, usually becomes the
bottleneck — and it is the easiest place to lose frame rate for no reason.

### 6.1 Colour computed on the CPU, per point, per update

`_updateRange`, `_recolorMap`, `_refreshTile` walk every point in JavaScript to
fill the colour attribute (and the distance mode runs a `sqrt` per point).
Move the ramp into a small `ShaderMaterial`: pass `z` (or range) as an attribute
and compute the colour in the vertex shader. This removes the largest JS loop in
GLOBAL MAP and makes colour-mode switches free.

### 6.2 Draw calls from tiles

The map is one `THREE.Points` per spatial tile (`mapTiles`). A long run produces
hundreds to thousands of tiles, and each is a draw call with its own geometry.
Options, in order of effort:

1. Merge tiles that are large-zoom neighbours into one buffer, rebuilt only when
   a tile changes (amortised).
2. Keep per-tile buffers but share **one** material and one geometry attribute
   layout — already partly true.
3. Cap visible tiles by distance in FREE VIEW and by a frustum check in the fixed
   views.

### 6.3 Frustum culling is disabled

`this.points.frustumCulled = false` and `tile.pointsMesh.frustumCulled = false`
are deliberate — the bounding sphere is not maintained as buffers grow. Compute
and update `geometry.boundingSphere` when a tile changes, then let Three.js cull.
With six fixed camera views looking at a small part of the map, this removes a
lot of off-screen work.

### 6.4 Render loop

- The loop redraws every `requestAnimationFrame` (60 Hz) even when no frame has
  arrived and nothing moved. Render on demand: mark dirty on a new frame, a
  camera change, a colour change or a resize, and skip otherwise. Idle CPU on the
  viewer machine drops to ~0.
- Pause on `document.hidden` (tab backgrounded). Browsers throttle rAF anyway,
  but the WebSocket handler keeps allocating.
- `renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5))` — on a HiDPI
  screen the default 2–3× pixel ratio quadruples fill cost for a point cloud
  that gains almost nothing. Also set `powerPreference: 'high-performance'`.
- Point size / `sizeAttenuation` directly drives fill rate; in GLOBAL MAP a
  slightly larger point size with fewer points looks better and is cheaper than
  the reverse.

### 6.5 Buffers and GC

`_ensureTileGeometry` grows a tile's typed arrays (allocating and copying the
old contents) when it outgrows its capacity, and `_recolorMap` rewrites every
colour buffer. Preallocate to the tile's expected maximum and use
`setDrawRange` (the pattern already used for the live cloud at
`geometry.setDrawRange(0, count)`), and mark buffers with
`setUsage(THREE.DynamicDrawUsage)`. Upload only the changed slice with
`attribute.updateRange` + `needsUpdate`. This kills the GC pauses that show up as
periodic stutter once the map is large.

### 6.6 HUD and DOM

`app.js` updates HUD text and legend from the frame callback. Throttle DOM writes
to 2–5 Hz; per-frame `textContent` writes force layout and are invisible to the
eye at 10 Hz data anyway.

### 6.7 Max-points control

The 50k / 120k / 250k / Unlimited selector (`viewer.setMaxPoints`) is the correct
user-facing lever, and GLOBAL MAP has its own "Map budget" selector (250k … 2M,
default 1M). Default 120k is generous; on integrated GPUs 50k looks identical at
the default camera distances. Persist both choices (localStorage) so users do not
re-set them every session.

---

## 7. DEM worker (`webapp/dem_service.py`)

- **Resolution is the whole cost.** 0.5 m → 1.0 m quarters the grid: 4× fewer
  cells for the min-filter, the SMRF mask and the GeoTIFF. For terrain products
  at Mid-360 range, 1.0 m is usually enough.
- **PDAL SMRF is the CPU hog.** The pipeline batches tiles into PDAL, which
  spawns work per batch and allocates heavily. Options: increase
  `--batch-points` (fewer, larger PDAL invocations), reduce `--tile-size` so
  batches complete earlier, or use the numpy fallback
  (`_match_ground`-style) for interactive runs and PDAL only for final exports.
- **Exports are full rewrites.** `current.tif` is rewritten in full every
  `--export-interval` (20 s). On a Nano with an SD card this is the difference
  between a responsive pipeline and one that stalls. Raise the interval, or write
  to `/tmp`/tmpfs and copy off-box afterwards.
- **Don't run the DEM at all unless you need it.** `NO_DEM=1 ./scripts/start_all.sh`
  removes the worker, the `/ws/dem` traffic and the GeoTIFF writes; the LIVE and
  GLOBAL MAP views are unaffected.
- The browser side (`dem_view.js`) draws the whole grid; send a decimated grid
  (every 2nd–4th cell) for display and keep full resolution only in the exported
  files.

---

## 8. Deployment and network

- **View from another machine.** Run the backend on the Nano, open the dashboard
  from a laptop. This moves all WebGL, colour computation and tile management off
  the Nano and is the single biggest "free" win for a Nano deployment.
- **Cloudflare Tunnel costs CPU and adds latency.** The Quick Tunnel terminates
  TLS, proxies WebSockets and runs on the Nano. For local use,
  `--no-tunnel` / `NO_TUNNEL=1`. When remote, tunnel only the control pages and
  not the point-cloud socket if you can help it (the current design tunnels the
  web app only, which is already the right split).
- **Bind to the LAN interface for LAN viewing** (`LIDAR_WEB_HOST=0.0.0.0`) instead
  of going through the tunnel; it cuts a hop and a TLS handshake per frame.
- **Wired Ethernet to the viewer**, 5 GHz Wi-Fi otherwise. The cloud stream is
  ~20k points × 16 B × 10 Hz ≈ 3.2 MB/s raw; it compresses poorly, so bandwidth
  (not CPU) becomes the limit on Wi-Fi.
- `TCP_NODELAY` is not set on the two loopback sockets (8765/8766) or the
  WebSocket today. Setting it on the bridge/exporter sockets removes the
  small-frame + Nagle combination that shows up as ~40 ms latency spikes.

---

## 9. The Nano itself (Jetson-specific)

```bash
sudo nvpmodel -m 0        # max performance mode (10 W)
sudo jetson_clocks        # pin clocks to max
tegrastats                # watch RAM, EMC, and the thermal zone
```

- **Thermal throttling is real.** A Nano without a heatsink/fan drops its clock
  within a minute of sustained load, and that effect can outweigh every software
  item in this list. Watch `/sys/devices/virtual/thermal/thermal_zone*/temp`
  while the stack runs.
- **Swap/zram.** 4 GB is tight when FAST-LIO2, Flask, Python 2 nodes and PDAL all
  run together. A 2 GB swapfile prevents OOM kills (the build and the DEM worker
  are the usual victims) at the cost of SD-card wear.
- **Build on the Nano, not on the PC.** Never copy `slam_ws/build`/`devel` between
  x86 and aarch64; the binaries are not compatible (see `fastlio2_guide.md` §5).
- **CPU pinning.** `taskset -c 0,1` on the FAST-LIO2 process and `-c 2,3` on the
  web backend reduces cache thrash and scheduler churn; measure, it can also hurt
  by serialising bursts.
- **Logging.** Console logging at 10 Hz per node is not free. Cap `rospy` log
  level to `INFO`, and avoid per-frame `print` in the exporter (it already logs
  once every 5 s).

---

## 10. Data collection and replay

- **Record with one `rosbag record --split` session.** The stitched-clip path
  (`tools/stitch_clips.py`) removes dead time at seams but cannot recover motion
  that was never recorded; a re-recorded continuous bag is cheaper for both SLAM
  accuracy and CPU.
- **Reduce what you record** if the Nano is the recorder: record only the topics
  you need, and lower `publish_freq` where the downstream consumers allow it.
  (The Livox driver's `publish_freq` controls output rate, not per-frame point
  count; there is no decimation setting, so rate and topic choice are the only
  levers at recording time.)
- **Don't replay through the tunnel** if you are testing performance; loopback is
  the only way to see the true backend cost.
- `demo1.bag` (167k points/frame) is a useful stress test but not representative
  of a Mid-360 at 10 Hz; use it to find the ceiling, not to tune defaults.

---

## 11. Don't do these (easy ways to make it worse)

- Raising `point_filter_num` above ~6 or `filter_size_*` above 0.6: registration
  degrades before the CPU saving is worth it.
- Lowering `~voxel_size` below 0.15 m for the *web* map: memory and bandwidth
  grow cubically-ish with no visible gain at browser zoom levels.
- Disabling `frustumCulled` further, or adding a second `Points` copy of the same
  data for a "fade" effect.
- Re-enabling `pcd_save_en` to "keep a copy" on the Nano.
- Running two SLAM backends at once (builtin + external): two `/Odometry`
  publishers, one confused exporter.
- Running `BAG_LOOP=--loop` with a stateful SLAM backend (see `context.md`,
  2026-11-29): it is not a performance problem, it is a correctness one.
- Using `pkill -f` patterns when benchmarking scripts; you will kill your own
  shell and misread the result.
