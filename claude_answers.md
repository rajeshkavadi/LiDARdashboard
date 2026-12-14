# Livox Mid-360 → FAST-LIO2 → PDAL → DEM worker → Three.js
## Outdoor validation on recorded data — 2026-12-07

Nothing is committed or pushed. Files changed: `webapp/dem_service.py`,
new `tests/test_dem_halo.py` (plus the tracked `.pyc` regenerated as a side
effect). The live sensor stack was stopped for the bag runs. Outputs were
written to `~/lidar_dem_bag_*` and `/tmp` — no existing dataset or production
output was overwritten.

---

## 1. Confirmed halo bug and implemented correction

`process_tile()` used to do:

```python
halo = self._halo_points(key)
if halo is None:
    halo = points          # only when NO neighbour was pending
mask = self.classifier.classify(halo)
```

`_halo_points()` scans `self.pending` for the 3×3 neighbourhood *including the
centre key*, but the centre tile's own batch was already popped from `pending`
when it was queued. So whenever any neighbour still had pending points,
`halo` was the neighbour-only cloud and the queued batch was silently dropped.
With 20 m tiles and a map only ~20 m across, that is every tile.

Correction (`webapp/dem_service.py`):

```python
halo = self._halo_points(key)
if halo is not None and halo.shape[0]:
    combined = np.vstack([points, halo])   # batch ALWAYS first
else:
    combined = points
...
mask = self.classifier.classify(combined)
ground = combined[mask]
# then filtered to the centre tile, exactly as before
```

The batch is never discarded, the halo is collected separately, both reach
classification, and the centre-tile filter still keeps halo points out of the
committed grid. `_halo_points()` now documents that it returns context only.

Also added (diagnostics, no behaviour change): per-tile log line
`tile (x,y): N batch + M halo = K pts -> G ground (P%)`.

## 2. Regression test

`tests/test_dem_halo.py` (4 tests, no ROS, no PDAL, no backend):

| test | asserts |
| --- | --- |
| `test_queued_batch_reaches_classifier_with_pending_neighbour` | with a pending neighbour, classification receives `batch + halo`, every batch point is present, ground > 0, status `ready` |
| `test_batch_classified_when_no_neighbour_is_pending` | bare batch still classified |
| `test_neighbour_ground_is_not_committed_to_this_tile` | halo returns never enter the centre tile's grid |
| `test_no_ground_status_is_distinct_from_processing` | a tile that classifies nothing yields `no_ground`, not `processing` |

```
$ python3 -m unittest discover -s tests -v
test_batch_classified_when_no_neighbour_is_pending ... ok
test_neighbour_ground_is_not_committed_to_this_tile ... ok
test_no_ground_status_is_distinct_from_processing ... ok
test_queued_batch_reaches_classifier_with_pending_neighbour ... ok
Ran 4 tests in 3.081s — OK
```

Run against the pre-fix module (`git show HEAD:webapp/dem_service.py`), the same
scenario gives:

```
baseline: classified rows = 30  expected 70
baseline: batch points present in classification: False
baseline: ground_points = 0  grid width = 0
```

So the regression test does fail on the original implementation and passes on
the fix.

## 3. DEM status reporting

The worker used to sit on `"processing"` forever when nothing was classified.
Statuses are now meaningful and additive (existing keys unchanged, so the
existing API and the JS that just upper-cases `dem.status` keep working):

| status | meaning |
| --- | --- |
| `idle` | nothing received yet |
| `processing` | a batch is queued/running |
| `ready` | grid holds ground and is being published |
| `no_ground` | batches processed, zero ground points — the old live-run signature |
| `pdal_failure` | PDAL errored on the last batch (numpy fallback used) |
| `error` | processing exception (tile/loop) — unchanged |

Added to `/api/status` → `dem` and to `dem_meta.json`: `points_received`,
`points_classified`, `ground_ratio`, `batches_no_ground`,
`batches_pdal_failed`, `tiles_skipped`, `queue`, `pending_points`,
`ground_filter`, `pdal_failures`, `has_grid`.

Note: the frontend status dot only highlights `PROCESSING/IDLE/ERROR/OFFLINE`,
so `NO GROUND` and `PDAL FAILURE` display as plain text. Renderer untouched.

## 4. Why the indoor test could not validate this pipeline

Three independent reasons, all measured earlier:

1. **Geometry, not parameters.** In the room, 45 % of 1 m cells had their
   lowest return above 1.5 m and only 13 % had any return below 0.3 m. SMRF
   builds a minimum surface; with the floor visible in 13 % of cells, that
   surface settles at ≈ 2.0 m and the dense plane there (σ = 1.7 cm) is
   labelled ground. That is correct behaviour for a ceiling.
2. **No terrain to be right about.** The room has two horizontal surfaces 2 m
   apart. Any ground filter must pick one; whichever it picks, the result
   says nothing about road/terrain classification.
3. **Halo bug dominated it.** 4 batches → 0 ground points, so the indoor run
   never even reached the rasterisation stage.

Tuning SMRF to force a floor DEM indoors would fit the room, not the target.

## 5. Outdoor bag metadata

| bag | size | duration | topics | usable? |
| --- | --- | --- | --- | --- |
| `/home/rajesh/pdal_dem/OutdoorRoad_cut1.bag` | 3.1 GB | 45.27 s | `/mid360/livox/lidar` 453 PointCloud2 (10 Hz), `/mid360/livox/imu` 9055 Imu (200 Hz), plus `/avia/livox/*`, `/ouster/*`, `/gnss_pose` | **yes** |
| `/home/rajesh/pdal_dem/demo1.bag` | 517 MB | 10.0 s | `/livox/lidar` 101 PointCloud2 only | **no — no IMU at all**, so FAST-LIO2 cannot initialize |

Playback used the repository's existing path, no new procedure invented:
`scripts/play_bag.sh <bag> <topic remaps>` (driven by `scripts/start_all.sh
<bag>`), with `BAG_TOPICS` restricted to the Mid-360 topics and
`/mid360/livox/lidar:=/livox/lidar`, `/mid360/livox/imu:=/livox/imu` so the
existing `mid360_slam_web.launch` wiring (`livox_pc2_to_custom.py` →
`/livox/lidar_custom`, `imu_topic: /livox/imu`) is used unmodified.

Two harness details worth knowing: `play_bag.sh` treats `-d` as its own
`--folder` flag (use `--delay=3`), and a stale `rosmaster` from a previous run
makes `roslaunch` abort with `run_id ... does not match` — the bag runs used an
isolated master on `:11312`.

The bridge accepted the bag's PointCloud2, i.e. it carries the `timestamp`
field FAST-LIO2 needs.

## 6. Original vs corrected pipeline (identical input)

Live run through the corrected stack (45 s bag, 10 Hz):

```
dem: 17 batches, 13 tiles, 27 336 ground points, grid 168×167 @0.5 m,
     elevation -12.84 … +15.43 m, status "ready", pdal_failures 0
map: 138 305 points, 105 tiles, trajectory 46.6 m / 214 poses, dropped 0
```

For the A/B comparison both versions were fed the *same* exported map
(`/tmp/bag_map_fixed.pcd`, 138 305 points) through the real
`ingest → flush_idle → process_tile → write_exports` path
(`/tmp/offline_dem.py`), so only the bug differs:

| metric | A: original (HEAD) | B: corrected |
| --- | --- | --- |
| input points | 138 305 | 138 305 |
| batches / tiles processed | 32 / 57 | 32 / 57 |
| **ground points** | **3 892** | **20 391** |
| ground % of input | 2.81 % | 14.74 % |
| tiles with zero ground | many (unlogged) | 0 |
| grid | 301×300 | 295×298 |
| filled cells | 1 993 (2.2 %) | 5 438 (6.2 %) |
| elevation range | −34.86 … +47.75 m | −14.63 … +42.19 m |
| `current.tif` written | **no** | **yes, 664 668 B** |
| classify time | 0.23 s | 3.26 s |
| rasterise time | 0.01 s | 0.12 s |

The fix is worth **5.2× more ground points and an actual GeoTIFF**. Baseline's
0.23 s is not efficiency — it is classifying 30-point neighbour clouds instead
of the data.

## 7. DEM quality — the surface is not yet a terrain DEM

This is the important negative result. A non-empty DEM is not a correct DEM.

Classified ground on the bag map:

```
ground z:  p1 -8.40  p25 -1.57  median -0.13  p75 +5.26  p99 +11.27 m
map extent: 188.6 x 169.8 x 117.2 m
```

A road surface should be a narrow band. A 19 m spread of "ground" is not.

**Tile seams are severe.** Comparing the median ground elevation of adjacent
20 m tiles:

```
adjacent-tile offsets: median 3.17 m, p90 9.34 m, max 26.80 m, 84% > 1 m
worst tiles: (5,-1) z=+36.5 from 11 points, (4,-2) z=+30.5 from 34 points,
             (0,4) z=-12.5 from 1 point
cell-to-cell neighbour dz: median 0.17 m, p95 0.71 m, p99 1.25 m, max 6.38 m
```

You can see it in `~/lidar_dem_bag_fixed_offline/dem_preview.png`: rectangular
blocks at the 20 m tile grid, each at its own elevation. 107 of 5 437 cells sit
more than 8 m above the local terrain level.

**Cause is input density, not the classifier.** The map holds 138 305 points
over roughly 188 × 170 m ≈ **0.004 points per 1 m cell** — the SMRF window
(1 m cells, 18 m window) needs many points per cell. Most tiles therefore
contain 8–100 points, and SMRF's minimum surface becomes noise. The
downsampling happens before the DEM ever sees the data: `point_filter_num: 3`,
`filter_size_surf/map: 0.3 m` in the launch, and the bridge's 0.15 m voxel grid.
That is a configuration/density issue on the map, not a DEM-logic bug, and
changing it is not authorised at this stage.

So: the pipeline is **mechanically validated outdoors** (bag → SLAM → map →
DEM worker → GeoTIFF, with the correct number of tiles and no crashes), but the
**elevation surface is not yet trustworthy** and must not be used as a terrain
product.

### Output locations

- Corrrected, from the live bag run: `~/lidar_dem_bag_fixed/`
  (`current.tif` 12.5 KB, `ground_points.pcd`, `dem_meta.json`)
- Corrected, full offline pass: `~/lidar_dem_bag_fixed_offline/`
  (`current.tif` 664 668 B, `ground_points.pcd`, `dem_meta.json`,
  `run_summary.json`, `quality.json`, `dem_preview.png`)
- Baseline: `~/lidar_dem_bag_baseline/` (no GeoTIFF, as shown above)

## 8. Coordinate-frame assessment

No transformation was introduced and FAST-LIO2 was not modified.

- **Z is gravity-aligned.** The bag's IMU averages
  `(0.053, -0.013, 1.019) g`, |a| = 1.02 g — 200 Hz, median dt 4.9 ms,
  `frame_id livox_frame`. Gravity is essentially all on +z, tilt ≈ 3°.
- **The map frame is the first IMU pose**: FAST-LIO2 initializes orientation
  from the gravity vector at startup, so world z *is* up for this bag.
- **The bag carries enough IMU to establish vertical alignment** (9055 messages
  at 200 Hz for the Mid-360).
- **The DEM worker assumes z is elevation** — `DemGrid.update()` bins on
  `points[:,0:2]` and takes `points[:,2]` as height. That assumption is
  consistent with the frame, so no gravity-alignment step is required before
  mounting the sensor at an angle.
- `coordinate_mode` stays `LOCALIZED`: x/y are metres from the map origin, no
  CRS, no georeferencing. The bag's `/gnss_pose` was deliberately not fused.

## 9. Memory and performance

| observation | value |
| --- | --- |
| RAM with live stack stopped | 980 MB → 1023 MB available of 3733 MB |
| swap during the live sensor run | 999 MB used of 2047 MB |
| biggest consumer | Firefox: 643 + 445 + 282 MB ≈ 1.4 GB (Three.js dashboard client) |
| FAST-LIO2 (`fastlio_mapping`) | ~140 MB RSS |
| `livox_pc2_to_custom.py` (python2) | ~78 MB |
| DEM worker | modest — accumulates per-tile point lists, bounded by `max_pending_points` (3 M) and `max_ground_points` (1.5 M); no growth observed across 17 batches |
| map cap | 2 000 000 voxels configured, 138 305 used (6.9 %), `dropped_points: 0` |

No leak found in the DEM worker; the memory pressure is the browser plus an
unrelated 3.1 GB bag being read. The DEM is not the bottleneck — 3.26 s of
classification for 32 batches, rasterisation 0.12 s.

## 10. Remaining issues and recommended next steps

1. **Density before parameters.** The DEM cannot work at 0.004 points/m².
   Mail the bridge/Fast-LIO downsampling (`point_filter_num`, `filter_size_*`,
   exporter voxel 0.15 m) or feed the DEM the raw registered cloud, and measure
   points per 1 m cell again. Target ≳ 20–50 points/m² on the ground.
2. **Per-tile seams.** Even with density, per-tile SMRF at 20 m tiles with an
   18 m window and a halo of *pending* points only will leave steps. Options
   (not implemented): larger tiles, a guaranteed halo from already-processed
   data, or one global classification pass per region.
3. **Small-tile policy.** 25 tiles were skipped (<30 points) and 4 PDAL
   failures fell back to numpy. With dense data this disappears; the new
   `tiles_skipped` / `batches_pdal_failed` counters now report it.
4. **`demo1.bag` is unusable** for SLAM validation — PointCloud2 only, no IMU.
5. **Elevation accumulation is still first-observation-wins**
   (`np.fmin.at`). Left untouched per your Phase 8; it is the next thing to
   change once density is fixed.
6. **Verify the surface against something.** Once density is adequate, compare
   the DEM heights against the bag's `/gnss_pose` or surveyed points before
   trusting it.

### What you should do next

Fix density first (step 1) and re-run this same bag: the A/B harness
(`/tmp/offline_dem.py`) makes that a two-minute repeatable check, and the metric
that matters is "points per 1 m cell", not "ground points".

---

# Four offline diagnostics on the corrected map — 2026-12-08

Read-only analysis. No repository code, FAST-LIO2 setting, DEM parameter or
existing dataset was changed or committed. The only files written are this
answer file, `context.md`, and diagnostics under `~/lidar_dem_diagnostics/`
(plus temporary read-only scripts in `/tmp`).

## 11.0 Inputs and provenance

| input | value / role |
| --- | --- |
| `/tmp/bag_map_fixed.pcd` | 2,213,074 B, **138,305 points**, FAST-LIO2 global map exported from the corrected live bag run (2026-12-07 21:09) |
| `~/lidar_dem_bag_fixed_offline/ground_points.pcd` | 20,391 ground-classified points from the corrected offline pass |
| `~/pdal_dem/fastlio_ws/src/FAST_LIO/Log/mat_pre.txt` | 214 FAST-LIO2 state rows: time, Euler angle, position, extrinsics, velocity, biases, gravity |
| `/mid360/livox/imu` in `OutdoorRoad_cut1.bag` | 9,055 IMU samples, 200 Hz, 45.27 s |
| map extents reported by the pipeline | 188.6 x 169.8 x 117.2 m; DEM ground z range -14.63 .. +42.19 m |

The PCD was present when the map-level pass ran. It was no longer on disk when
this write-up was finished (`/tmp` was cleared); the map statistics below are
from the diagnostic artefacts generated from that exact 138,305-point file
(`~/lidar_dem_diagnostics/diagnostics.json`), and the ground set and trajectory
were re-read and independently re-analysed for this report. Nothing was
reconstructed or guessed.

Trajectory coordinates were **not** taken from a separate ground-truth file.
They were recovered from FAST-LIO2's own state log, `mat_pre.txt`. Its columns
were confirmed against the FAST-LIO2 source (`laserMapping.cpp` line 939):
`time, euler(3), position(3), extrinsic euler(3), T_L_I(3), velocity(3),
gyro bias(3), accel bias(3), gravity(3)`. Row 1 is at the origin and row 214
ends at `(23.547, -5.984, 6.486)`, matching the live status pose. This is the
real recorded trajectory (214 poses, 48.45 m in XY, 50.70 m in 3D).

## 11.1 Trajectory corridor (±30 m)

**Trajectory:**

| quantity | value |
| --- | --- |
| poses | 214 |
| duration | 45.20 s |
| XY length / 3D length | 48.45 m / 50.70 m |
| XY extent | 24.90 x 14.31 m |
| z range | -0.630 .. +6.486 m |
| mean climb | 0.135 m/m (7.7 deg) |
| start / end | (-0.001, -0.027, -0.044) / (23.547, -5.984, 6.486) |

**Elevation distribution (30 m corridor vs outside):**

| set | n | min | p01 | median | mean | p99 | max | std |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| map, all | 138,305 | -34.858 | -7.261 | 0.885 | 2.069 | 20.562 | 82.343 | 5.498 |
| map, corridor | 133,484 | -34.858 | -7.196 | 0.776 | 1.624 | 14.637 | 37.007 | 4.465 |
| map, outside | 4,821 | -25.690 | -8.532 | 17.902 | 14.388 | 46.678 | 82.343 | 12.567 |
| ground, all | 20,391 | -14.633 | -8.400 | -0.126 | 1.598 | 11.268 | 42.190 | 4.882 |
| ground, corridor | 19,795 | -12.843 | -8.143 | -0.232 | 1.442 | 10.864 | 16.957 | 4.462 |
| ground, outside | 596 | -14.633 | -11.079 | 2.681 | 6.761 | 36.702 | 42.190 | 11.257 |

The corridor contains **96.5 % of map points and 97.1 % of ground points**.
Outside it, the spread is much larger (ground std 11.26 m vs 4.46 m), but it is
only 3.5 % of the data.

**Tile offsets (20 m tiles, median ground z per tile):**

| set | occupied tiles | adjacent pairs | median | p90 | max | pairs > 1 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| all ground | 32 | 43 | 3.17 m | 9.34 m | 26.80 m | 83.7 % |
| corridor ground | 17 | 25 | 2.56 m | 6.65 m | 9.87 m | 84.0 % |

This is where the previous report needs a refinement. A tile-median difference
is not the same thing as a seam, because the ground is sloping across the whole
map. Measuring points in 1 m strips on either side of every 20 m boundary gives
a much smaller local discontinuity:

| local boundary measure (corridor) | value |
| --- | ---: |
| strips compared | 47 |
| median | 0.37 m |
| p90 | 0.97 m |
| p99 | 3.49 m |
| max | 3.83 m |
| strips > 1 m | 11 % |

So **hard tile seams exist but are not the main cause of the 19 m ground
spread**; most of the 3.17 m "tile offset" is the real 20 m slope plus sparse
tiles at different levels. The DEM still has a visible step near x = 20 m and
some bad cells, but it is not simply a 20 m chessboard.

**Sparse tiles (all ground; distance is to nearest trajectory pose):**

| tile | ground pts | median z | nearest traj. distance |
| --- | ---: | ---: | ---: |
| (0, 4) | 1 | -12.54 m | 74.6 m |
| (2, -1) | 3 | +8.27 m | 24.4 m |
| (2, -2) | 5 | +10.38 m | 26.4 m |
| (1, -3) | 6 | +10.50 m | 39.9 m |
| (1, 4) | 6 | -9.06 m | 75.8 m |
| (2, 0) | 8 | +6.10 m | 17.9 m |
| (3, 2) | 8 | +16.90 m | 58.4 m |
| (3, -1) | 9 | +4.39 m | 36.7 m |
| (4, -1) | 11 | +31.18 m | 61.5 m |
| (5, -1) | 11 | +36.54 m | 77.8 m |
| (4, -2) | 34 | +30.49 m (max +42.19) | 59.0 m |

15 of 32 tiles have fewer than 20 ground points, 2 have fewer than 5. Inside
the corridor only 4 of 17 tiles are under 20 points. **Almost all very sparse
tiles are 25-80 m from the trajectory**; the true near-path tiles are dense
(median 532 points/tile).

**Worst adjacent tile pairs:** 26.80 m between (3,-1) z=+4.39 and (4,-1)
z=+31.18; 10.98 m between (2,1) and (3,1); 10.45 m between (2,-3) and (2,-2);
10.33 m between (1,-3) and (2,-3); 9.87 m between (0,-1) z=-1.54 and (1,-1)
z=+8.33. The first four are all far from the trajectory; the last is near it
but lies on the mapped slope.

**Does corridor restriction improve the DEM?** Yes for the tails, no for the
core. It removes the +82 m map point and the +42 m ground cluster, lowers ground
max from 42.19 to 16.96 m, and lowers map std from 5.50 to 4.47 m. But the
corridor still has a **29.8 m ground range** (-12.84 .. +16.96), a 72 m map
range, a 21 deg ground-plane tilt, and local tile steps up to 3.8 m. Corridor
restriction is a useful guard, not a fix.

**Is the large variation primarily caused by sparse distant points?** No. It
is worsened by them, but the core variation is already present in the 30 m
corridor. Distant sparse tiles create the extreme +36 to +42 m ground and the
+82 m map outliers; the near-path corridor still contains the -12.8 m ground
cluster, the ~9 m height step at s~34 m, and the tilted surface.

Plots: `p1_corridor.png`, `p1_tiles.png`.

## 11.2 Gravity and coordinate-frame analysis

**Measured IMU facts.**

- The bag has 9,055 IMU messages at 200 Hz for 45.27 s.
- The Livox driver stores acceleration in **g**, not m/s². The driver header
  documents `acc_x ... Unit:g`, and `lddc.cpp` copies it straight into
  `sensor_msgs/Imu.linear_acceleration` without multiplying by 9.81. The data
  confirm this: over the whole moving bag the vector is
  `(0.032, 0.001, 1.011)`, norm **1.012**, which is 1 g only if the unit is g.
- The whole-bag mean points almost exactly along +z (1.8 deg tilt). **This is
  not usable as gravity**: it is an average over 45 s of driving, and the
  motion averages out. It is reported here only to show why it must not be
  used.

**Startup window (what FAST-LIO2 actually initialized from).**

`MAX_INI_COUNT = 10` in `IMU_Processing.hpp`; initialization ends after just
over 10 IMU samples, i.e. the first ~10-20 samples / 0.04-0.09 s.

| window | mean accel (g) | norm | tilt from +z | mean gyro |
| --- | --- | ---: | ---: | ---: |
| first 10 samples (0.044 s) | (-0.368, +0.498, +1.437) | 1.565 | 23.3 deg | 1.474 rad/s |
| first 20 samples (0.094 s) | (-0.112, -0.133, +1.254) | 1.266 | 7.9 deg | 1.484 rad/s |
| first 100 samples (0.494 s) | (-0.001, +0.002, +1.080) | 1.080 | 0.14 deg | 0.804 rad/s |

The first 10-20 samples have |a| from 1.39 to 6.25 g and are not static:
mean gyro is ~1.48 rad/s and the acceleration norm never approaches 1 g. The
bag starts while the sensor is moving violently. FAST-LIO2's gravity direction
is therefore taken from a motion-dominated window.

There is a second, larger consequence. FAST-LIO2 normalizes every acceleration
with `acc_avr *= G_m_s2 / mean_acc.norm()`. With a true 1 g input this is 9.81;
with the startup mean of 1.27-1.56 g it becomes **6.3-7.8 m/s² per g**, i.e.
21-36 % too small. The filter still sets gravity to 9.81 m/s², so the
propagated specific force and gravity are inconsistent from the first scan.

**FAST-LIO2 gravity state (`mat_pre.txt`):**

| state | gravity vector | tilt from -z |
| --- | --- | ---: |
| first logged | (+0.488, -0.630, -9.777) | 4.66 deg |
| mean over run | (+2.077, -1.023, -9.482) | 13.72 deg |
| last logged | (+3.059, -1.447, -9.207) | 20.18 deg |

The gravity state drifts by **2.76 m/s²**, or 16.2 deg, between the first and
last logged state. A correctly estimated, fixed gravity vector in an inertial
map frame should not rotate by 16 deg over 45 s.

**Plane fits to near-trajectory ground.** Robust plane fits (iterative clipping)
give a consistent answer on every subset:

| subset | points used | tilt from map z | angle normal to mean gravity | residual std |
| --- | ---: | ---: | ---: | ---: |
| all ground | 17,650 | 21.81 deg | 8.22 deg | 0.317 m |
| 30 m corridor | 17,403 | 21.81 deg | 8.23 deg | 0.311 m |
| within 10 m of path | 10,000 | 21.50 deg | 7.83 deg | 0.299 m |
| within 5 m of path | 4,294 | 20.94 deg | 7.30 deg | 0.297 m |
| within 15 m, |dz| <= 2 m | 3,474 | 21.26 deg | 7.83 deg | 0.079 m |
| corridor 1 m cell minima | 1,718 | 21.06 deg | 7.41 deg | 0.580 m |

Local 5 m plane fits along the trajectory vary between 14.95 and 23.17 deg from
map z, and 2.73-9.94 deg from the filter's mean gravity. The surface is
consistently non-horizontal in the map frame; it is not one contaminated fit.

**Frame and extrinsic facts.**

- FAST-LIO2 initializes `rot = I`; the line that would rotate the world frame
  onto gravity is commented out. **The map frame is the IMU/body frame at the
  first pose.** The map z-axis is therefore the sensor's z-axis at startup, not
  gravity by construction.
- `extrinsic_T = [-0.011, -0.02329, 0.04412]` m, `extrinsic_R = I`
  (`mid360_web.yaml`), consistent with the Mid-360 manual (IMU at
  +11.0/+23.29/-44.12 mm in LiDAR axes). The 1-4 cm translation cannot explain
  a 21 deg tilt; the identity rotation is only correct if the IMU and LiDAR
  axes really are aligned.
- First map state: position ~0, Euler (0,0,0), offset_T as above. So the map
  origin is the first pose and map axes equal the initial IMU axes.

**Required rotation and conclusion.** No rotation was applied. The data say
the map z-axis is not gravity-aligned: the filter's own gravity estimate is
13.7 deg away from map z on average (4.7 deg at the first state, 20.2 deg at
the last), and the ground plane is 21 deg from map z. Depending on what one
trusts:

- rotate map z to the **fitted ground normal**: about **21 deg**;
- rotate map z to the **filter's mean gravity**: about **13.7 deg**;
- even after that, the ground plane is still about **7-8 deg** away from being
  perpendicular to the filter's gravity.

The defensible statement is: *a gravity/frame correction of order 14-21 deg is
needed before z can be treated as elevation, and the exact value must come from
a static IMU interval or an external ground reference.* Gravity alignment is
necessary, but fixing the startup/units is more fundamental than bolting on a
post-hoc rotation.

Plots: `p2_imu_init.png`, `p2_plane.png`, `p5_plane_robust.png`.

## 11.3 Point-density histogram (occupied 1 m x 1 m cells)

Only occupied cells are counted; this is not a bounding-box average. The old
"0.004 points/m²" figure divides a 138k cloud by the whole 188 x 170 m box and
is misleading.

| set | occupied cells | min | p25 | median | mean | p75 | max | <5 | <10 | <20 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| entire map | 4,501 | 1 | 3 | 10 | 30.73 | 26 | 984 | 1,543 | 2,226 | 3,038 |
| map in 30 m corridor | 3,509 | 1 | 5 | 14 | 38.04 | 34 | 984 | 835 | 1,358 | 2,092 |
| ground in corridor | 1,889 | 1 | 2 | 6 | 10.48 | 13 | 188 | 814 | 1,183 | 1,647 |
| all ground | 2,136 | 1 | 2 | 5 | 9.55 | 12 | 188 | 1,029 | 1,422 | 1,893 |

Key fractions:

- entire map: 34 % of occupied cells have <5 points, 50 % <10, 68 % <20;
- corridor map: 24 % <5, 39 % <10, 60 % <20;
- corridor ground: **43 % <5, 63 % <10, 87 % <20**, only 13 % have >=20.

So the point cloud is not uniformly empty: the dense core has 50-984 points per
cell, and the median corridor tile holds 532 ground points. It is, however,
**highly non-uniform**, and most individual ground cells are below the 10-20
points needed for a stable 1 m minimum surface. For SMRF with an 18 m window,
that is genuine under-sampling in most of the classification area.

Plots: `p3_density_hist.png`, `p3_density_map.png` (all map and corridor
ground density, 1 m cells, log colour).

## 11.4 Z height versus trajectory distance

**Distance-correlated trend.** Using distance along the 48.45 m XY trajectory:

- ground z vs distance: Pearson **r = 0.803**;
- least-squares slope: **+0.223 m per metre** of trajectory;
- implied rise over the run: **+10.79 m**;
- trajectory itself rises 6.49 m over the same distance (0.135 m/m).

So elevation is strongly correlated with distance, but the ground rises about
4.3 m more than the trajectory does. This is larger than a plausible road
grade and is not a smooth monotonic drift: the 2 m bin medians go from -3.96 m
at s=0, through -1.47 m at s=8, +0.53 m at s=16, ~+3.2 m at s=20-26, then drop
to -1.11 m at s=32, jump to +6.97 m at s=34, and sit at +7.6 to +9.4 m from
s=35 to s=48.

**Ground relative to the trajectory at the nearest pose** (corridor only):

| statistic | value |
| --- | ---: |
| median | -2.10 m |
| p25 / p75 | -3.60 / +0.05 m |
| p01 / p99 | -8.29 / +4.44 m |
| min / max | -12.80 / +10.47 m |
| std | 2.94 m |
| more than 2 m below | 51.9 % |
| more than 2 m above | 11.8 % |
| |dz| > 5 m | 17.7 % |

**Largest bin-to-bin jumps (2 m bins):** +8.08 m at s=34, -4.40 m at s=32,
+2.76 m at s=18, +2.76 m at s=30, -2.52 m at s=28, +1.42 m at s=2, +1.40 m at
s=42, +1.09 m at s=6. The +8 m / -4 m pair around s=32-34 is the strongest
discontinuity, and the ground plot shows vertical columns of ground points at
fixed s through that region (multiple layers at the same trajectory distance).

**Extreme elevations.**

- Map highest: **+82.343 m** at `(38.27, 48.42)`, 42.7 m from the trajectory,
  s=31.0 m. It is a detached far cluster, not road.
- Ground highest: **+42.190 m** at `(97.76, -28.58)`, **77.6 m** from the
  trajectory, 35.7 m above the local trajectory z. A whole family of ground
  points at x~98-106, y~-29..0 sits at +36..+42 m.
- Map lowest: **-34.858 m** at `(8.87, -11.00)`, only **10.2 m** from the
  trajectory, s=9.5 m. This is a near-path negative outlier, not a distant one.
- Ground lowest: **-14.633 m** at `(-30.10, -5.23)`, 30.5 m from the
  trajectory; a cluster around `(-17..-19, +5..+14)` sits at about -12.7 m,
  20-22 m from the path.
- Further map lows at x~-70..-81, y~-1..-6 (-22 to -26 m) are 70-81 m away.

The **117.2 m** map extent is `(-34.858 .. +82.343)`. It is not terrain relief:
the map p01-p99 span is only **27.8 m**, and the +82 m point appears only
outside the 30 m corridor. Within 30 m the map range is 72 m and the ground
range is 29.8 m. The corridor removes the single highest ghost cluster, but not
the near-path negative outliers or the s~34 m step.

**Where does the problem originate?** In the **map first**, and the DEM
classification second:

- Upstream: the global map contains detached clusters (x~75-106), near-path
  outliers (-34.9 m at 10 m from the path), a ground surface tilted ~21 deg in
  map z, and a gravity state drifting 16 deg. These are SLAM/map symptoms.
- Downstream: SMRF treats several far elevated clusters as ground (up to
  +42 m) and produces multiple ground layers at the same trajectory distance.
  A spatial/corridor prior and an outlier rejection step are missing. The
  classifier is being asked to build a minimum surface from 63 % of ground
  cells with fewer than 10 points, so its per-tile minimum is intrinsically
  unstable.
- The 117 m number itself is **outlier-driven**, not evidence of 117 m of real
  vertical terrain. But the presence of those outliers *is* evidence of mapping
  problems.

Plot: `p4_z_vs_distance.png`, `p6_height_profile.png`.

## 11.5 Final report

### Facts (measured)

1. FAST-LIO2 trajectory: 214 poses, 48.45 m XY, z 0..6.49 m, from
   `mat_pre.txt`; end pose matches the live status.
2. 30 m corridor contains 96.5 % of map points and 97.1 % of ground points.
3. Ground z: all -14.63..+42.19 m (std 4.88); corridor -12.84..+16.96 m
   (std 4.46); outside -14.63..+42.19 m (std 11.26).
4. Tile median offsets: 3.17 m median / 26.80 m max (all ground); 2.56 m /
   9.87 m inside corridor. Local boundary strip discontinuity: 0.37 m median,
   0.97 m p90, 3.83 m max. The tile-median metric is inflated by real slope.
5. 15 of 32 ground tiles have <20 points; only 4 of 17 corridor tiles do.
   Almost all very sparse tiles are 25-80 m from the path.
6. Occupied 1 m cells: entire map median 10, corridor map median 14,
   corridor ground median 6; 63 % of corridor ground cells have <10 points,
   87 % have <20.
7. Raw IMU is in g. The first 10-20 samples are highly dynamic (|a| 1.4-6.3 g,
   gyro ~1.48 rad/s), so FAST-LIO2's gravity initialization is contaminated.
   Its acceleration normalization uses a startup norm of 1.27-1.56 g, giving
   6.3-7.8 m/s² per g instead of 9.81.
8. FAST-LIO2 gravity state tilts from 4.7 deg to 20.2 deg from -z (mean
   13.7 deg); drift 2.76 m/s² / 16.2 deg.
9. Robust ground plane: 21.8 deg from map z, 7-8 deg from perpendicular to the
   filter's mean gravity, residual std 0.04-0.32 m on clean subsets.
10. Ground z vs trajectory distance: r=0.803, slope +0.223 m/m, +10.8 m over
    the run; trajectory climb is only 6.49 m. Largest 2 m bin jump +8.08 m at
    s=34 m.
11. Map z extremes: +82.34 m at 42.7 m from the path; -34.86 m at 10.2 m from
    the path. Ground extremes: +42.19 m at 77.6 m from the path; -14.63 m at
    30.5 m.

### Hypotheses (not proven here)

- The g-vs-m/s² unit mismatch plus a dynamic startup window is the main reason
  the gravity state and map scale drift. This is the strongest candidate for
  the 21 deg plane tilt and the s~34 m step, but a controlled static-start run
  is needed to prove it.
- The detached far clusters at x~75-106 and the near-path -34.9 m point are
  SLAM ghost/duplicate or dynamic-object artefacts, not terrain.
- SMRF's per-tile minimum surface mislabels those far clusters as ground
  because it has no distance-to-trajectory or connected-component prior.
- The 21 deg plane tilt is at least partly map distortion rather than a real
  21 deg road slope: the road climbs 7.7 deg, local plane fits are 15-23 deg,
  and the filter's gravity itself rotates 16 deg during the run. A real
  hillside could contribute, so this must be checked against an external
  reference.

### Answers to the requested questions

- **Does corridor restriction improve the DEM?** Modestly. It removes the
  +82 m map outlier and the +42 m ground cluster, lowers ground max to 17 m and
  std from 4.88 to 4.46 m. It does not remove the 30 m ground spread, the 21 deg
  tilt, or the near-path negative outliers. Useful, not sufficient.
- **Is gravity alignment necessary?** Yes. Map z is the initial body z, not
  gravity; the filter's gravity is 13.7 deg from map z on average and the
  ground plane is 21 deg from map z. A rotation of roughly 14-21 deg is
  indicated, but do not apply a hand-tuned value before fixing/validating the
  IMU startup and units.
- **Is point density genuinely insufficient?** Yes for reliable per-tile SMRF
  over most of the map: 63 % of corridor ground cells have <10 points and 87 %
  have <20. It is not uniformly empty; the dense core has hundreds of points
  per cell, so this is a non-uniform sampling problem, not "no data".
- **Does the 117 m Z extent indicate mapping problems?** Yes, but the 117 m
  number itself is outlier-driven: map p01-p99 is 27.8 m, and the +82 m high is
  a far detached cluster. The map still has 72 m of z range inside the 30 m
  corridor. That is a mapping/ghost-point problem, not real terrain relief.
- **Does the problem originate in SLAM or DEM classification?** Primarily the
  SLAM map (ghost clusters, near-path outliers, tilted/distorted surface,
  gravity/IMU startup), amplified by DEM classification (far elevated clusters
  labelled ground, multiple layers) and by sparse non-uniform sampling.

### Suspicious tiles

`(0,4)`, `(2,-1)`, `(2,-2)`, `(1,-3)`, `(1,4)`, `(2,0)`, `(3,2)`, `(3,-1)`,
`(4,-1)`, `(5,-1)`, `(4,-2)` all have 1-34 ground points and/or extreme median
z. The worst elevation discontinuities are between `(3,-1)`/`(4,-1)`
(26.8 m), `(2,1)`/`(3,1)` (11.0 m), `(2,-3)`/`(2,-2)` (10.5 m),
`(1,-3)`/`(2,-3)` (10.3 m), and `(0,-1)`/`(1,-1)` (9.9 m). The first four are
far-field sparse tiles; the last is a real near-path slope step.

### Outputs

Diagnostics are in `~/lidar_dem_diagnostics/`:

- `diagnostics.json` — map/corridor/ground/tile/gravity/density/z-vs-distance
- `p1_corridor.png` — trajectory corridor and ground-elevation histogram
- `p1_tiles.png` — tile offsets and corridor ground map
- `p2_imu_init.png` — first 2 s IMU acceleration vs 1 g
- `p2_plane.png` — corridor plane fit
- `p5_plane_robust.png` — robust plane and ground-minus-trajectory histogram
- `p3_density_hist.png` — occupied 1 m cell density histograms
- `p3_density_map.png` — density maps for map and corridor ground
- `p4_z_vs_distance.png` — z vs distance for all map and ground points
- `p6_height_profile.png` — 2 m binned ground vs trajectory height profile
- `/tmp/diag_extra.json`, `/tmp/tiles_all.json`, `/tmp/tiles_corridor.json`,
  `/tmp/density_seams.json`, `/tmp/local_planes.json`, `/tmp/imu_stats.json`

No repository file, SLAM setting, DEM parameter or dataset was modified.


---

# Loop-recording diagnostic — `recording_204159` (2026-12-09)

Read-only validation of the controlled loop recording requested after the
`OutdoorRoad_cut1.bag` distortion. No repository source, FAST-LIO2 config,
launch file, DEM parameter or existing recording was modified. The only repo
files touched are this report and `AGENTS.md`; all generated artefacts live in
`~/lidar_dem_diagnostics/loop1/`.

## 12.0 Scope, inputs and provenance

| item | value |
| --- | --- |
| bag | `/home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag` |
| bag size / duration | 4.8 GB / 967.52 s (16:07) |
| start / end | 1796742742.44 (2026-12-08 20:42:22.44) / 1796743709.96 (20:58:29.96) |
| topics | `/livox/lidar` 9,675 `sensor_msgs/PointCloud2`; `/livox/imu` 193,505 `sensor_msgs/Imu` |
| FAST-LIO2 workspace used | `/home/rajesh/pdal_dem/fastlio_ws` (auto-selected by `scripts/fastlio2_ws.sh`) |
| message package | `livox_ros_driver` |
| FAST-LIO2 state log | `~/lidar_dem_diagnostics/loop1/mat_pre.txt`, md5 `dcb09f22faa6680b48e44944a48ebac7` (identical to the `Log/mat_pre.txt` copy) |
| map point cloud | `~/lidar_dem_diagnostics/loop1/bag_map.pcd`, 1,474,701 points (export at bag time ≈ 930 s) |
| DEM ground points | `~/lidar_dem_diagnostics/loop1/dem_offline/ground_points.pcd`, 68,839 points |
| live DEM exports | `~/lidar_dem_diagnostics/loop1/dem_live/` |
| analysis JSON | `logs/stage1_bag_imu.json`, `stage456.json`, `stage78.json`, `stage_final_stillness.json`, `stage_motion_profile.json`, `extra_stats.json`, `dem_corridor_robust.json`, `dem_status_block.json` |

`mat_pre.txt` columns were used as `time, euler(3), position(3), extrinsic
euler(3), T_L_I(3), velocity(3), gyro bias(3), accel bias(3), gravity(3)`, per
`laserMapping.cpp`. The replay was performed on 2026-12-08 with
`LOOP_CLOSURE=0` so the map, DEM and `mat_pre.txt` remain in the raw FAST-LIO2
frame (loop closure would move the map into a corrected frame and hide
return-to-start drift). `bag_map_end.pcd` is truncated (download interrupted)
and was **not** used.

## 12.1 Stage 1 — recording inspection (item 1)

`rosbag info` is intact and readable. Topic statistics from
`logs/stage1_bag_imu.json`:

| measurement | value | target | verdict |
| --- | --- | --- | --- |
| LiDAR messages / rate | 9,675 / 9.987 Hz (frame-to-frame 10.000 Hz) | continuous | PASS |
| IMU messages / rate | 193,505 / 201.70 Hz (frame-to-frame 200.00 Hz) | ≥100 Hz | PASS |
| LiDAR inter-message dt | median 0.1000 s, min 0.0921 s, max 0.1075 s | no gaps | PASS |
| IMU inter-message dt | median 0.00495 s, max 0.0204 s | no gaps | PASS |
| IMU gaps > 0.05 s | 0 | 0 | PASS |
| points per LiDAR frame | median 19,968 (17,280–22,848) | — | PASS |
| GPS topics | **none** | disabled | PASS |
| LiDAR vs first IMU | LiDAR starts 0.0825 s before the first IMU | — | PASS |
| continuous single bag | one bag, no splits | one file | PASS |

**Recording-condition verification (measured, not assumed):**

| intended condition | measured | verdict |
| --- | --- | --- |
| fixed during startup | gyro ≤ 0.0168 rad/s in every 10 s window from 0–30 s; \|a\| ≈ 0.995 g | PASS |
| ~10 s initial stillness | actually still for ~30 s; motion starts at t≈30 s | PASS (exceeded) |
| picked up slowly | gyro mean 0.054 rad/s in 30–40 s, 0.33 rad/s in 40–50 s | PASS (gradual) |
| walking loop 50–100 m | **255.1 m** 3D (251.0 m XY), 16 min, extent 55.0 × 39.4 m | **FAIL (not matched)** |
| returned to original position | endpoint − first pose = 0.106 m (3-D) | PASS |
| ~10 s final stillness | only the last **~4.2 s** are still; the 15–6 s tail contains motion, gyro peaks at **4.96 rad/s** at −5 s | **FAIL** |
| carried upright | map Z is gravity-aligned (initial gravity 0.68° from −Z) | PASS |
| chest height ≈1.5 m | fitted ground is 1.57 m below the sensor at the origin; ground-minus-trajectory median −1.13 m | consistent (indirect, no direct measurement) |

The two failed conditions matter: the loop was ~2.5–5× longer than requested,
and the trailing "static" window is not static. Stage 5 therefore also reports a
valid last-4.2 s window (see 12.5).

## 12.2 Stage 2 — IMU initialization (item 2)

Driver units are **g** (Livox `lddc.cpp` copies `linear_acceleration` in g
without multiplying by 9.81). Startup window statistics:

| window | mean acceleration (x,y,z) [g] | \|a\| [g] | std \|a\| [g] | mean gyro [rad/s] | max \|gyro\| [rad/s] |
| --- | --- | --- | --- | --- | --- |
| first 20 samples | (0.01115, 0.00166, 0.99502) | **0.9951** | 0.0158 | (0.00386, −0.00107, −0.00213) | **0.01236** |
| first 1 s (200) | (0.01108, 0.00113, 0.99537) | 0.9955 | 0.0158 | (0.00386, −0.00160, −0.00172) | 0.01426 |
| first 10 s (2,000) | (0.01113, 0.00119, 0.99508) | 0.9952 | 0.0158 | (0.00368, −0.00151, −0.00168) | 0.01444 |

Successive 0.5 s windows over 0–20 s give \|a\| = 0.9946–0.9957 g and max gyro
0.0126–0.0144 rad/s. Gyro std components over the first 20 samples are
(0.00484, 0.00437, 0.00100) rad/s.

| criterion | expected | measured | verdict |
| --- | --- | --- | --- |
| acceleration magnitude | 1.00 ± 0.02 g | 0.9951 g (first 20), 0.9952 g (first 10 s) | **PASS** |
| max gyro magnitude | < 0.05 rad/s | 0.01236 rad/s (first 20), 0.01444 rad/s (10 s) | **PASS** |
| startup duration | ~10 s | stationary ~30 s | **PASS** |

**FAST-LIO2 source in this checkout** (not assumed from another version):

- `slam_ws/src/FAST_LIO/src/IMU_Processing.hpp:30` — `#define MAX_INI_COUNT (10)`.
- `IMU_Processing.hpp:366` — initialization ends when `init_iter_num > MAX_INI_COUNT`, i.e. after ~11 IMU samples received with the first LiDAR frame (~0.05 s).
- `IMU_Processing.hpp:196` — `init_state.grav = -mean_acc / mean_acc.norm() * G_m_s2`.
- `IMU_Processing.hpp:266` — `acc_avr = acc_avr * G_m_s2 / mean_acc.norm()`.
- `IMU_Processing.hpp:368` — `cov_acc *= pow(G_m_s2 / mean_acc.norm(), 2)`.

With a true startup norm of 0.995 g the acceleration scale is
`9.81 / 0.995 = 9.86 m/s² per g`, i.e. 0.5 % high, not the 6.3–7.8 m/s²
seen on `OutdoorRoad_cut1.bag`. The initialization window here is genuinely
static, so both the direction and the scale are correct.

## 12.3 Stage 3 — replay through FAST-LIO2

The recording was replayed on 2026-12-08 through the existing pipeline, against
an isolated ROS master on port 11312 (the default 11311 had a stale
root-owned `rosmaster`). Command actually used:

```bash
# one background master (roscore wrapper refuses when 11311 is stale)
python2 /opt/ros/melodic/bin/rosmaster --core -p 11312 -w 3 \
  __log:=~/lidar_dem_diagnostics/loop1/logs/roslog/ms12/master.log

ROS_MASTER_URI=http://127.0.0.1:11312 \
ROS_LOG_DIR=~/lidar_dem_diagnostics/loop1/logs/roslog \
LOOP_CLOSURE=0 SLAM_BACKEND=fastlio2 NO_TUNNEL=1 \
./scripts/start_all.sh \
  /home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag
```

Evidence from `logs/start_all_loop1.log`:

- `play_bag: .../livox_20261208_204159.bag`, `play_bag: playing once`.
- `[slam] backend: FAST-LIO2 (workspace: /home/rajesh/pdal_dem/fastlio_ws)`.
- `[slam] FAST-LIO2 message package: livox_ros_driver`.
- `play_bag: topics ...: /livox/imu /livox/lidar`.
- zero `Traceback` / `ERROR` lines in the 15 MB run log.

`mat_pre.txt` and `mat_out.txt` were copied out of
`~/pdal_dem/fastlio_ws/src/FAST_LIO/Log/` immediately after the run; the copies
in `loop1/` are md5-identical to the originals.

Throughput limitation measured on this 4-core host: FAST-LIO2 logged **2,163
states over 964 s = 2.24 Hz** (median dt 0.151 s, max 1.499 s) against 9,675
LiDAR scans at 10 Hz. About 78 % of scans were therefore not registered in real
time, so the global map/trajectory are decimated. The live cloud and the IMU
stream were unaffected.

## 12.4 Stage 4 — initialization time and gravity (items 3, 4)

| measurement | value | target | verdict |
| --- | --- | --- | --- |
| first FAST-LIO2 state | **t = 0.900 s** after bag start, pos ≈ (−0.0006, 0.0024, −0.0011) m | inside initial stillness | **PASS** |
| initial gravity | (−0.11651, +0.01118, −9.8083) m/s², \|g\| = 9.8090 | — | — |
| final gravity | (−0.16284, −0.08840, −9.80725) m/s², \|g\| = 9.8090 | — | — |
| initial → final angular change | **0.6416°** | < 1° | **PASS** |
| max angle from first estimate | 0.8076° | < 1° | **PASS** |
| mean estimate vs first | 0.6600° | — | — |
| tilt from map −Z (first / last / mean) | 0.684° / 1.082° / 1.105° | — | — |
| gravity component std | (0.0225, 0.0219, 0.00044) m/s² | small | **PASS** |
| magnitude stability | 9.8090 → 9.8090 m/s² | constant | **PASS** |

Calculation: `angle = arccos(g0·g1 / (|g0||g1|))`, in degrees. This is a
**direction** comparison; the magnitudes are reported separately. The single
visible step in `plots/10_gravity_direction.png` at t≈30 s coincides with the
sensor being picked up (not a filter instability), and the total excursion stays
below the 1° target for the whole 16 min.

## 12.5 Stage 5 — return-to-start drift (item 5)

Two 10 s average windows were requested; because the final 10 s are not static
(12.1), a valid last-4.2 s window is given as well.

| window pair | ΔX (m) | ΔY (m) | ΔZ (m) | horizontal (m) | vertical (m) | 3-D (m) | verdict |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| first 10 s vs last 10 s (as requested) | +0.0617 | +0.0104 | +0.0949 | **0.0625** | **0.0949** | 0.1136 | PASS (<1.0 / <0.3) |
| first 10 s vs last **4.2 s** (truly static) | +0.0818 | +0.0151 | −0.0180 | 0.0832 | 0.0180 | 0.0851 | PASS |
| raw endpoint − first pose (no averaging) | +0.1009 | −0.0097 | −0.0304 | 0.1014 | 0.0304 | 0.1058 | PASS |

Window means: first 10 s `(0.00522, −0.02390, −0.01564)` m (n=44 states); last
10 s `(0.06690, −0.01351, +0.07923)` m (n=22). The last-10 s mean has std
(0.048, 0.030, 0.166) m because it includes the −6…−4 s handling motion, which
is exactly why the 4.2 s window is the honest stationary comparison. The final
pose logged by FAST-LIO2 is `(0.1003, −0.0073, −0.0315)` m. The live exporter
independently reported the same end pose at bag time 967 s,
`(0.0883, −0.0121, −0.0302)` m, in `logs/status_timeline.log`.

The dominant uncertainty is not drift: the 0.11 m residual is small compared
with a body-width. Sensor mounting offset and the map-frame convention
(first IMU frame) cannot be separated from true drift without a surveyed
reference, but both are of the same sub-decimetre order.

## 12.6 Stage 6 — ground plane and trajectory (items 6, 7)

Ground selection method: the DEM pipeline's own PDAL SMRF ground mask was used
(`dem_offline/ground_points.pcd`, 68,839 points). Points within 10 m (XY) of the
FAST-LIO2 trajectory were kept (**38,684**), then a robust total-least-squares
plane was fitted with iterative MAD clipping (2.5σ, 5 iterations,
`logs/analysis_lib.py:robust_plane`). This avoids assuming that every low point
is ground.

| measurement | value | target | verdict |
| --- | --- | --- | --- |
| ground plane normal | (0.028268, 0.000880, 0.999600) | — | — |
| plane centroid | (16.117, −7.706, −1.1215) m | — | — |
| tilt from map Z | **1.621°** | ~1–2° on flat ground | **PASS** |
| tilt from **initial gravity** | **0.946°** | ~1–2° | **PASS** |
| tilt from mean gravity | 0.806° | — | PASS |
| plane inlier ratio / residual RMS | 87.6 % / **0.103 m** | small | PASS |
| plane height at map origin | −1.5705 m | ≈ −1.5 m (chest) | consistent |
| trajectory height range | −0.750 … +0.763 m, range **1.514 m** | — | — |
| trajectory elevation change (start→end) | **−0.0304 m** | ~0 | PASS |
| ground relative to trajectory | median **−1.133 m**, mean −1.103, std 0.622, p05 −1.379, p95 −0.551 | ≈ −1.5 m | consistent |
| ground Z within 10 m (points) | p01 −2.221, median −1.180, p99 +0.116 m; spread **2.337 m** | — | — |
| same, detrended by fitted plane | p01 −0.198, p99 +0.242 m; spread **0.439 m** | <0.3 m (aspirational) | near miss |
| low/high outliers | ground min −25.389 m, max +10.147 m | — | outliers present |

This is the key improvement over `OutdoorRoad_cut1.bag`: the map frame **is**
gravity-aligned here (plane 0.95° from the filter's initial gravity, versus
~21° before), and the walk is essentially level (1.51 m of Z for 255 m of path,
mean 0.43 % grade). The 2.34 m point spread is dominated by a small low-ghost
population; after plane detrending the 1–99 % spread is 0.44 m. Median ground
1.13 m below the sensor and the plane intercept 1.57 m are both consistent with
carrying the sensor at chest height, though there is no direct height
measurement.

## 12.7 Stage 7 — DEM analysis (items 8, 9)

The existing DEM pipeline was used unchanged: 20 m tiles, 3×3 halo, PDAL 1.6.0
SMRF (1.0 m cell, slope 0.15, threshold 0.3 m, 18 m window), only the centre
tile committed, lowest ground return per 0.5 m cell (`np.fmin`), nodata
−9999.0, GeoTIFF/PCD/JSON exports. Offline input is the exported map
(1,474,701 points). `webapp/dem_service.py` was imported and driven through its
public ingest/process_tile/write_exports path; no parameter was changed.

| offline DEM measurement | value |
| --- | --- |
| points classified / ground | 1,474,578 / **68,839 (4.67 %)** |
| tiles / batches | 47 / 47 |
| PDAL failures | **5** (SIGSEGV) → numpy fallback for the remaining tiles |
| grid / resolution / origin | 327 × 358 / 0.5 m / (−71.0, −101.5) |
| valid / invalid cells (whole grid) | 10,682 / 106,384 |
| grid elevation range | −26.582 … +26.254 m |
| **DEM cells within 10 m of trajectory** | **3,919 valid**; 6,711 invalid (63.1 %) of 10,630 corridor cells |
| p01 / p50 / p99 | **−11.108 / −1.187 / +0.014 m** |
| **spread p99−p01** | **11.122 m** (std 1.817) |
| min / max | −25.154 / +10.860 m |
| robust bulk (p05 / p95 / IQR) | −2.229 / −0.321 / 0.904 m |
| low-tail cells | 8.32 % < −2 m, 2.76 % < −5 m, 1.22 % < −10 m |
| high-tail cells | 0.10 % > +2 m |
| ground points within 10 m | 38,684 |
| ground points per m² | **14.56** (raster corridor area 2,657.5 m²) or 7.25 (analytic 10 m buffer) |
| ground points per occupied 1 m cell | **30.08** (1,286 occupied cells) |
| ground points per occupied 0.5 m DEM cell | 9.87 |
| **stacked ground layers > 0.5 m in one 0.5 m cell** | **3 of 3,987 cells (0.075 %)** |

| expected criterion | target | measured | verdict |
| --- | --- | --- | --- |
| DEM height spread within 10 m | < 0.3 m | **11.12 m p1–p99** (p5–p95 1.91 m) | **FAIL** |
| stacked ground layers | ≈ 0 | 3 / 3,987 (0.08 %) | PASS |

**Live `/api/status` dem block** (preserved verbatim in
`logs/api_status_near_end.json` and `logs/dem_status_block.json`, bag time
≈ 930 s):

```json
{
  "status": "ready", "coordinate_mode": "LOCALIZED", "error": null,
  "resolution": 0.5, "nodata": -9999.0,
  "origin": [-62.0, -82.0], "width": 288, "height": 282,
  "batches": 150, "tiles_completed": 32, "ground_points": 144527,
  "min_elevation": -6.15443229675293, "max_elevation": 10.18929672241211,
  "has_grid": true, "reset_count": 1,
  "pdal_version": "pdal 1.6.0 (git-version: Release)"
}
```

The live DEM is narrower (−6.15…+10.19 m) than the offline one
(−26.58…+26.25 m) because it had **0 PDAL failures** and classified with a halo
as tiles streamed; the offline pass lost 5 tiles to SIGSEGV and then used the
numpy fallback. Both are reported rather than mixing them.

Why the requested 0.3 m criterion fails: the DEM cell value is the **minimum**
ground return in that cell, so a handful of isolated low returns (ground min
−25.4 m) set the tails. The bulk is far tighter (p5–p95 = 1.91 m, IQR = 0.90 m)
and, after removing the fitted plane, the ground-point spread is 0.44 m. The
tail is not uniform under-sampling: 63 % of 0.5 m corridor cells are empty,
while occupied cells have ~10 points, so the per-cell minimum is intrinsically
sensitive to any low outlier.

## 12.8 Stage 8 — tile-boundary discontinuities (item 10)

Method identical to the previous diagnostic: 20 m tiles; (a) adjacent-tile
median ground heights for tiles with ≥20 ground points; (b) local 1 m strips
(±0.5 m) either side of every tile boundary in the same tile row/column.

| metric | measured | target | verdict |
| --- | --- | --- | --- |
| tiles ≥20 ground pts / adjacent pairs | 13 / 17 | — | — |
| tile-median difference: median | 0.2984 m | — | — |
| tile-median difference: p90 / max | 0.6335 m / 0.6695 m | — | — |
| tile-median pairs > 1 m | 0 | 0 | PASS |
| **local 1 m-strip difference: median** | **0.0892 m** | **< 0.1 m** | **PASS** |
| local strip p90 / max | 0.2136 m / 0.2658 m | — | — |
| local strip pairs > 1 m (significant) | **0** | 0 | PASS |

The requested median criterion passes on the physically meaningful local-strip
metric. The 0.298 m tile-median value is inflated by real slope across a 20 m
tile, not by a stitching step: no individual boundary exceeds 0.27 m locally
and none exceeds 1 m in either metric. Tile seams are therefore **not** the
remaining DEM problem.

## 12.9 Stage 9 — diagnostic images (item 11)

All ten required images were generated into
`~/lidar_dem_diagnostics/loop1/plots/` and visually checked (non-empty,
labelled, units shown):

| # | file | content |
| --- | --- | --- |
| 1 | `01_dem_preview.png` | DEM (0.5 m cells, terrain colour, elevation m) with trajectory |
| 2 | `02_cloud_topdown.png` | top-down 1.47 M-point map coloured by Z (m), start/end |
| 3 | `03_cloud_3d_trajectory.png` | 3-D map + FAST-LIO2 trajectory |
| 4 | `04_trajectory_start_end.png` | trajectory coloured by time, start/end, 0.11 m error annotation |
| 5 | `05_height_profile.png` | trajectory Z vs distance along path (m) |
| 6 | `06_ground_plane.png` | DEM ground points + robust fitted plane, tilt annotated |
| 7 | `07_ground_height_dist.png` | ground Z within 10 m and ground-minus-sensor histograms |
| 8 | `08_dem_height_dist.png` | DEM cell elevation histogram within 10 m (p1/p99 labelled) |
| 9 | `09_tile_boundaries.png` | local 1 m-strip boundary jumps (bar + histogram) |
| 10 | `10_gravity_direction.png` | gravity components (gz on right axis) and angle to initial g |

Supporting JSON: `logs/stage456.json`, `logs/stage78.json`,
`logs/stage1_bag_imu.json`, `logs/stage_final_stillness.json`,
`logs/stage_motion_profile.json`, `logs/dem_corridor_robust.json`,
`logs/extra_stats.json`, `logs/dem_status_block.json`.

## 12.10 Twelve-item summary (item 12 inputs/outputs included)

| # | evidence requested | measured value (units) | target | verdict | source / method |
| --- | --- | --- | --- | --- | --- |
| 1 | `rosbag info`, frequencies, gaps | 967.52 s; LiDAR 9,675 @ 9.99 Hz, IMU 193,505 @ 201.7 Hz; max LiDAR dt 0.107 s; 0 IMU gaps >0.05 s; no GPS | complete, continuous | PASS | `rosbag info`; `stage1_bag_imu.json` |
| 2 | startup IMU (first 1 s / first 20) | \|a\| 0.9951 g (20) / 0.9955 g (1 s); max gyro 0.0124 / 0.0143 rad/s | 1.00±0.02 g; <0.05 rad/s | PASS | `stage1_bag_imu.json`; `stage_motion_profile.json` |
| 3 | FAST-LIO2 first state timestamp | **0.900 s** after bag start | inside 10 s stillness | PASS | `stage456.json`; `mat_pre.txt` |
| 4 | initial/final gravity, angular change | (−0.1165,+0.0112,−9.8083) → (−0.1628,−0.0884,−9.8073) m/s²; **0.642°** | <1° | PASS | `stage456.json` |
| 5 | return-to-start X/Y/Z | +0.0617 / +0.0104 / +0.0949 m; horiz **0.0625**; vert **0.0949**; 3-D 0.1136 (static-window 0.083/0.018/0.085) | horiz <1.0, vert <0.3 | PASS | `stage456.json` |
| 6 | ground-plane tilt vs map Z / gravity | **1.62°** / **0.95°** (mean gravity 0.81°); residual RMS 0.103 m | 1–2° | PASS | robust plane, `stage456.json` |
| 7 | ground height relative to trajectory | median **−1.133 m**; std 0.622 m; p05–p95 −1.379…−0.551 m; detrended spread 0.439 m | consistent with ~1.5 m mount | PASS (consistency) | `stage456.json`; `07_ground_height_dist.png` |
| 8 | `/api/status` dem + DEM percentiles | live: 144,527 ground, −6.15…+10.19 m, ready, error null. Offline corridor: p1/p50/p99 = **−11.11 / −1.19 / +0.014 m**; spread **11.12 m**; 3,919 valid / 6,711 invalid | spread <0.3 m | **FAIL** | `dem_status_block.json`; `stage78.json` |
| 9 | stacked ground layers >0.5 m | **3 / 3,987** occupied 0.5 m cells (0.075 %) | ≈0 | PASS | `stage78.json` |
| 10 | tile-boundary discontinuity | local strip median **0.089 m**, p90 0.214 m, max 0.266 m; 0 pairs >1 m (tile-median 0.298/0.633) | median <0.1 m | PASS (local) / FAIL (tile-median) | `stage78.json`; `09_tile_boundaries.png` |
| 11 | required images | 10 PNGs, all non-empty and labelled | 10 images | PASS | `~/lidar_dem_diagnostics/loop1/plots/` |
| 12 | commands and paths | see 12.11 below | reproducible | PASS | this file |

## 12.11 Exact commands and output paths

Replay (executed 2026-12-08, recorded in `AGENTS.md`):

```bash
python2 /opt/ros/melodic/bin/rosmaster --core -p 11312 -w 3 \
  __log:=~/lidar_dem_diagnostics/loop1/logs/roslog/ms12/master.log
ROS_MASTER_URI=http://127.0.0.1:11312 \
ROS_LOG_DIR=~/lidar_dem_diagnostics/loop1/logs/roslog \
LOOP_CLOSURE=0 SLAM_BACKEND=fastlio2 NO_TUNNEL=1 \
./scripts/start_all.sh \
  /home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag
```

Analysis executed 2026-12-09 (all read-only, outputs permanent):

```bash
# Stage 1 (already captured): rosbag info + IMU/LiDAR timeline
source /opt/ros/melodic/setup.bash
rosbag info /home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag

# Stage 4-6: gravity, return-to-start, ground plane
cd ~/lidar_dem_diagnostics/loop1/logs
python3 stage456_gravity_traj_plane.py \
  /home/rajesh/lidar_dem_diagnostics/loop1/mat_pre.txt

# Stage 7-8 (already captured 2026-12-08): real DemService on bag_map.pcd
python3 stage78_dem_tiles.py

# Extra today: final stillness, motion onset, corridor density
source ~/rviz_web_app/scripts/ros_py2_env.sh && ros_py2_sanitize
source /opt/ros/melodic/setup.bash
python2 final_stillness.py
python2 motion_profile.py

# Stage 9: plots
python3 stage9_plots.py
```

## 12.12 Final engineering conclusions

**A. Was the sensor stationary during FAST-LIO2 initialization?**
**Confirmed yes.** FAST-LIO2's first state is at t = 0.900 s. The IMU is still
from 0–~30 s (gyro ≤ 0.017 rad/s, \|a\| = 0.995 g), far exceeding the ~10 s
static period. The filter's initialization window (11 IMU samples from 0.9 s)
falls inside it.

**B. Correct gravity direction and acceleration scaling?**
**Confirmed yes.** Initial gravity is 0.684° from map −Z and its magnitude is
9.809 m/s². The startup acceleration norm of 0.995 g gives a normalization
factor of 9.86 m/s²/g (0.5 % from 9.81), versus 6.3–7.8 m/s²/g on the
problematic bag. The map frame ends up gravity-aligned.

**C. Was gravity stable?**
**Confirmed yes.** Direction changed by 0.642° first→last and never exceeded
0.808° from the first estimate, below the 1° target, with constant magnitude.

**D. Did the trajectory return to its starting position?**
**Confirmed yes.** Requested 10 s windows give 0.063 m horizontal / 0.095 m
vertical (3-D 0.114 m); the genuinely static last 4.2 s gives 0.083 / 0.018 /
0.085 m; the raw endpoint is 0.106 m from the first pose. All within target.

**E. Is the map geometrically consistent with flat ground?**
**Confirmed near the trajectory, not in the far field.** The robust plane on
38,684 ground points fits with 0.103 m RMS and 87.6 % inliers; the detrended
ground spread is 0.44 m. But ground/dem minima reach −25 m and there are
detached elevated clusters out to +26 m and 30–80 m from the path. The local
surface is consistent; the global map still contains ghost/low outliers.

**F. Is the ground plane aligned with gravity?**
**Confirmed yes.** 0.946° from the initial gravity vector, 0.806° from the mean,
1.62° from map Z. This is the clearest difference from `OutdoorRoad_cut1.bag`
(~21°).

**G. Is the DEM now trustworthy for terrain-height estimation?**
**Partially — not yet as a terrain product.** The bulk agrees with the ground
plane and the tile seams are negligible (0.089 m local median), but the
requested 0.3 m spread fails at 11.12 m p1–p99 because per-cell minimum
aggregation turns isolated low returns into 8 % of cells below −2 m; 63 % of
0.5 m corridor cells are also empty. Use it qualitatively (surface shape, slope)
near the trajectory; do not use it for absolute heights without outlier
rejection and a coverage mask.

**H. What causes the remaining error — SLAM, classification, rasterisation, or
insufficient evidence?**
**Ground classification / low outliers are the dominant cause, amplified by
per-cell minimum aggregation.** SLAM drift, gravity and tile stitching are
measured and pass their criteria. Evidence is sufficient for this attribution;
the exact physical source of the low returns (multipath from glass/wet or
specular surfaces, dynamic objects, grazing incidence) is **not** proven.

**I. Does the evidence justify changes to FAST-LIO2 or the DEM?**
**No change is justified for FAST-LIO2** based on this recording. For the DEM,
the evidence *supports* (but does not authorize here) robust per-cell
aggregation (e.g. lowest-cluster median or a low percentile instead of
`np.fmin`), a distance-to-trajectory/connected-component prior, and a coverage
mask; re-tuning SMRF is not indicated because the bulk surface is already
consistent.

**J. What should be done next?**
1. **Re-record the bookends:** hold still ~10 s at the end and stop recording
   before moving; the last ~4 s were static and the 10 s window included
   handling motion. Keep the ~30 s static start.
2. **Match the intended loop:** this was a 255 m, 16 min walk over 55 × 39 m,
   not 50–100 m; a shorter loop makes drift/closure comparison cleaner.
3. **Attack the low outliers:** inspect the −25 m returns (coordinates, local
   geometry, intensity), then add robust cell aggregation and a
   trajectory-proximity mask to the DEM worker. Measure the same p1–p99 spread
   again; the target is 0.3 m.
4. **Fix the offline harness:** 5 of 47 tiles hit a PDAL SIGSEGV and silently
   fell back to numpy; the live run had 0 failures. Prefer the live DEM or a
   single global classification pass for evaluation, and log which classifier
   produced each tile.
5. **Validate against a reference:** no direct ground truth exists for this
   site. Use surveyed points or a level/GNSS reference before declaring any DEM
   absolute accuracy.
6. **Throughput:** FAST-LIO2 registered only 2.24 Hz on this host (78 % of
   scans skipped), so the global map is decimated. If dense maps matter, run
   the export offline or reduce the front-end load.

### Confirmed vs likely vs unverified

- **Confirmed by measurement:** startup stillness; correct gravity direction and
  scaling; gravity stability (<0.81°); return-to-start (≤0.11 m); gravity-aligned
  ground plane (0.95°); trajectory is level (1.51 m over 255 m); tile seams
  negligible (0.089 m median, 0.27 m max); 3/3,987 stacked-layer cells.
- **Likely (not proven):** the low DEM outliers are ghost/multipath returns
  from reflective or wet surfaces and/or dynamic objects; per-cell minimum
  aggregation is what lifts them into the DEM.
- **Unverified:** sensor height (no direct measurement; 1.13–1.57 m inferred);
  absolute terrain accuracy (no survey/GNSS reference); exact cause of each low
  outlier; the final map export covers ~96 % of the bag because the end
  download was truncated; the "10 s final stillness" was not met (only 4.2 s).



---

# Second-stage follow-up — `recording_204159` (2026-12-09)

Read-only. Only this file and `AGENTS.md` were modified; all new artefacts are
in `~/lidar_dem_diagnostics/loop1/followup/`.

## 13.0 What was measured, and against what

| item | value |
| --- | --- |
| bag | `/home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag` |
| baseline replay | preserved 2026-12-08 run, `LOOP_CLOSURE=0`, master `127.0.0.1:11312` |
| trajectory | `logs/stage456_data.npz` `pos`, 2,163 poses |
| live DEM | `dem_live/current.tif`, 280 × 274 @ 0.5 m, nodata −9999 |
| offline DEM | `dem_offline/current.tif`, 349 × 318 @ 0.5 m |
| corridor | cells whose centre is ≤ 10.0 m from the trajectory |
| reports | `followup/{live_dem_analysis,converter_throughput_analysis,native_custommsg_architecture,loop_closure_review,followup_diagnostics}.md` |
| plots | `followup/plots/01…08` (8 PNGs, see 13.7) |
| logs/scripts | `followup/logs/`, `followup/scripts/` |

## 13.1 Live DEM validation (A)

The live DEM **fails** the 0.3 m corridor criterion by ~12×:
p1 −3.432 m, p50 −1.107 m, p99 +0.147 m → **spread 3.579 m**; 9,693 valid of
10,631 corridor cells; 707 cells (7.3 %) below −2 m, 23 below −5 m, min −6.154 m.
The offline DEM is worse (p1 −16.237, spread 16.249 m) and the in-memory
offline grid is −11.108…+0.014 (spread 11.122 m).

`current.tif` is a `writers.gdal` re-rasterisation (`output_type: min`,
radius filling, `webapp/dem_service.py:857-885`). It reproduces the backend per
cell (offline same 3,911 cells: grid spread 10.91 vs TIF 10.87; diff median
−0.026 m) and only adds interpolated cells. Splitting the live TIF into
observed cells (4,052, spread **2.331 m**) and interpolated-only cells (5,641,
4.385 m) shows the failure is real, not an export artefact.

Low cells are **not** at the start/end: 0 within 2 m of either pose (the poses
are 0.10 m apart), 11 within 5 m, 29 within 10 m. They form 78 clusters led by
3,122 cells at (54.08, 2.88), z min −5.213, 17.1 m from the path; median
distance to the trajectory is 18.33 m, max 55.13 m. The deepest corridor cells
are near the path — (40.77, 5.76) z −6.154 at 2.95 m, (7.27, −0.24) z −5.749 at
1.34 m — so there are two populations: a far-field radial ghost field east of
x ≈ +45 m and a small near-path component.

## 13.2 PDAL fallback history (A3)

Reproduced with the real `DemService` and a monkey-patched `classify` (no repo
change): PDAL SMRF succeeded on **3** tiles, SIGSEGV on **5**
(`[-2,-1]`, `[-1,-2]`, `[-1,-1]`, `[0,-1]`, `[0,0]`), after which the
`pdal_failures < 5` gate (`webapp/dem_service.py:111`) permanently forced the
numpy fallback for **39 of 47** tiles. The earlier "5 fallback tiles" wording is
wrong: 5 crashed, 39 more never tried PDAL again.

Spatially, only 2.9 % of live low cells (115/4,010) fall in the 5 crashed tiles
(26.9 % of mapped area) while **96.9 %** (3,884) fall in numpy tiles (59.3 % of
area). Cell-by-cell, 81 % (3,266/4,030) of offline low cells are also below
−2 m live, but the deepest offline outliers (z −99…−10 m, n = 280) map to live
median −1.17 m — numpy artefacts absent from the live DEM. The live DEM had
**0 PDAL failures** and still fails, so the classifier is not the root cause of
the live failure.

## 13.3 Converter throughput (C)

90 s replays, arrival-timestamp monitor, isolated master:

| case | native | converted | lost |
| --- | ---: | ---: | ---: |
| no converter | 10.007 Hz (900) | — | — |
| converter only | 9.999 Hz (900) | 7.062 Hz (637) | 263 (29.2 %) |
| converter + FAST-LIO2 | 10.000 Hz (900) | 5.566 Hz (504) | 396 (44.0 %) |

FAST-LIO2 `/Odometry` = 5.566 Hz = **99.2 % of the converted scans**, so it is
not dropping; the loss is upstream. Cost breakdown on 15 real frames: parse
0.21 ms + **Python per-point loop 79.7 ms** + serialize 12.8 ms = **93.2 ms**
(10.7 Hz ceiling); the real `_on_cloud` is 105.8 ms median (9.45 Hz). The
converter's subscriber is `queue_size=2`; when FAST-LIO2 takes ~180 ms/scan,
`publish()` blocks and the input queue overflows. Driver side is clean (10.00 Hz,
max gap 137 ms).

## 13.4 Native CustomMsg (D)

`livox_ros_driver2` supports `xfer_format=1` and publishes
`livox_ros_driver2::CustomMsg` on the same topic name `/livox/lidar`
(`src/lddc.cpp:568-593`); upstream's MID-360S launch defaults to it
(`launch_ROS1/msg_MID360s.launch:6`). The field layouts of
`livox_ros_driver/CustomMsg` and `livox_ros_driver2/CustomMsg` are identical,
but ROS 1 types differ by name, so FAST-LIO2 must be rebuilt against driver2.

Flipping `xfer_format` alone breaks the dashboard and recorder, which need
`sensor_msgs/PointCloud2` (`ros_bridge.py:41,269`); a CustomMsg → PointCloud2
adapter is mandatory. On this host it would **not** raise the frame rate: the
pipeline is limited by FAST-LIO2 at ~5.5 Hz, not by the converter's ~9.5 Hz
ceiling. Exact change list in `native_custommsg_architecture.md` D6. The
low-risk fix is to rewrite the converter (C++/vectorised) and keep
`xfer_format=0`.

## 13.5 Loop closure (F)

Default is **on**: `loop_closure=true` (`mid360_slam_web.launch:16`),
`LOOP_CLOSURE=1` (`scripts/start_slam.sh:67`). Controlled A/B on the same 120 s
slice with the exporter attached: `loop_closure=false` → 5.347 Hz converted /
5.346 Hz `/Odometry`; `loop_closure=true` → 5.456 / 5.458 Hz, i.e. **+2.0 %**
(no loop accepted in the slice, `keyframes=38 loops=0`). So steady-state
overhead is ≤2 %.

The correction path is expensive: in the captured loop-enabled run two
corrections landed 1.3 s apart and the rebuilt map kept only **40 % of the
voxels** (40,642 of 102,075) and **30 % of the trajectory vertices** (28 of 94),
because `_rebuild_corrected_map` replays keyframe clouds, not every scan.
Crucially, each correction sends `MAP_RESET`, and
`map_ingest.py:135-141` → `app.py:355` → `DemService.reset()`
(`dem_service.py:788-810`) **clears the whole DEM**. The baseline never hit this
(`LOOP_CLOSURE=0`, `reset_count: 1`), but the default would.

Corrected attribution: the 2.24 Hz registered rate in §12 was **not** loop
closure (it was off); it was Flask + DEM + exporter + bridge contention on 4
cores. Without those consumers the same pipeline runs at 5.35–5.57 Hz.

## 13.6 Near-path sparsity (E)

Not a beam-geometry blind zone: ground coverage is **densest near the path**
(28.2 pts per occupied 1 m cell at 0–2 m, 33.9 at 6–8 m) and declines with
distance (5.7 at 38–40 m). Empty DEM cells rise from 4.8 % at 0–2 m to 19.7 % at
8–10 m, 58 % at 20–22 m and 84.7 % at 38–40 m. The Mid-360 lowest beam (−7°)
touches the ground at 9.20–12.79 m for the inferred 1.13–1.57 m sensor height,
so a *single* scan only sees that annulus; the near field is filled by
accumulation across thousands of scans. Beam geometry explains the 9.2–12.8 m
ring, not the observed distance profile.

## 13.7 Plots and logs

```
followup/plots/01_live_dem_low_outliers.png
followup/plots/02_low_outliers_vs_start_end.png
followup/plots/03_live_vs_offline_hist.png
followup/plots/04_pdal_fallback_tiles.png
followup/plots/05_density_empty_vs_distance.png
followup/plots/06_ground_density_vs_distance.png
followup/plots/07_empty_cells_vs_distance.png
followup/plots/08_native_vs_converted_frequency.png
```

Key logs: `logs/a12_live_dem.json`, `logs/a2_clusters.json`,
`logs/a3_offline_tiles.json`, `logs/b_near_start_end.json`,
`logs/c_summary.json`, `logs/c_profile.json`, `logs/c_profile_breakdown.json`,
`logs/e_density.json`, `logs/f_summary.json`, `logs/pdal_availability.log`,
`logs/bag_info.log`, `logs/exact_commands.md`.

## 13.8 Prioritized plan (no code changed)

1. **P1 — reject low outliers before the per-cell minimum.** `dem_service.py`
   has no outlier stage (`filters.smrf` → `filters.range` only); PDAL 1.6.0
   here offers `filters.outlier` and `filters.elm`. Target: corridor
   p99 − p1 < 0.3 m with ground points down ≤20 %.
2. **P2 — stop wiping the DEM on every loop correction** (`map_ingest.py:135-141`,
   `app.py:355`). Re-seed or patch cells instead of a full reset.
3. **P3 — rewrite the converter without the per-point Python loop**
   (`livox_pc2_to_custom.py:143-155`). Target: ≥9.9 Hz with 0 loss.
4. **P4 — native CustomMsg** (`xfer_format=1` + FAST-LIO2 rebuild + a
   PointCloud2 adapter), only after P3 or as a deliberate architecture change.
5. **P5 — move pose-graph optimisation off the cloud callback**
   (`slam_web_bridge.py:366-380`).
6. **P6 — make the offline classifier deterministic** (remove/replace the
   `pdal_failures < 5` silent switch at `dem_service.py:111`).
7. **P7 — document the DEM export caveat** (TIF includes radius-interpolated
   cells and is more pessimistic than the backend grid).

## 13.9 Confirmed vs likely vs unverified

**Confirmed:** live corridor spread 3.579 m (FAIL); low cells far-field, none
within 2 m of start/end; 3 PDAL successes / 5 SIGSEGV / 39 forced numpy tiles;
81 % overlap of offline and live low cells; TIF faithful per cell (grid 10.91 vs
TIF 10.87 offline; observed-only live spread 2.331 m); converter loss 29.2 % /
44.0 % with 99.2 % consumption; 93.2 ms conversion (79.7 ms loop); driver
supports `xfer_format=1`; loop closure default on, +2.0 % steady-state, 40 %
voxel retention after a correction; MAP_RESET → DEM reset; density highest near
the path.

**Likely:** FAST-LIO2's 5.5 Hz ceiling is CPU-bound on this 4-core host; the
Nano loop correction takes seconds; the far-field cluster is ghost/multipath.

**Unverified:** native CustomMsg frame-rate gain on a faster host; the live
in-memory `DemGrid` statistics (only TIF + meta preserved); exact reproduction
of the 47-tile offline run beyond tile 16; any absolute DEM accuracy (no
survey/GNSS); a real second-machine/Jetson test.

---

# 14. 2026-12-09 — DSM-only pipeline + SLAM performance implementation report

Implementation of the DSM migration and the converter/exporter optimisation.
No commit or push was made. Laptop/Nano parity and hardware setup were not
touched.

## A. Changes implemented

| File | Change | Why |
| --- | --- | --- |
| `webapp/dem_service.py` | Rewritten around a DSM-only pipeline: `TrajectoryCorridor`, `voxel_neighbour_mask`, `robust_cell_elevation`, robust incremental `DemGrid`, 5x5 pit/spike diagnostics, tifffile GeoTIFF. Removed `GroundClassifier`, PDAL/SMRF, `_match_ground`, halo, `pdal_failures`, `ground_points.pcd`. | DTM dropped; DSM must not depend on ground classification. |
| `webapp/dem_hub.py` | DSM status fields (`surface`, `dsm_cells`, `seen_cells`, diagnostics); ground-only fields removed. | Match the new service payload. |
| `webapp/app.py` | Removed `/api/dem/export/ground.pcd`. | No ground-point product any more. |
| `webapp/static/js/dem_view.js` | DSM labels; nodata sentinel → NaN (no geometry); skip quads whose corner elevation difference exceeds `maxStep` (default 1.5 m, `options.maxStep`). | No-data must not render as surface; no stretched ghost triangles. |
| `webapp/static/js/app.js`, `webapp/templates/index.html` | DEM→DSM labels, DSM counters, Ground PCD link removed. | UI consistency. |
| `scripts/start_dem.sh` | Header documents DSM/NumPy, no PDAL. | Stale docs. |
| `scripts/start_slam.sh` | `LOOP_CLOSURE` default `0`. | Loop correction rebuilds the map and resets the DSM; opt-in. |
| `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch` | `loop_closure` default `false`. | Same. |
| `slam_ws/src/FAST_LIO/CMakeLists.txt` (submodule) | Respect an explicit `CMAKE_BUILD_TYPE`; default `Release` (upstream hardcoded `Debug`, so `-DCMAKE_BUILD_TYPE=Release` was ignored). | Correct build configuration. |
| `slam_ws/src/lidar_slam_bridge/scripts/livox_pc2_to_custom.py` | Vectorised field preparation (`.tolist()` arrays, numpy clip/trunc), one `CustomPoint` per point. Layout/timing/ordering unchanged. | 93 ms/scan conversion cost. |
| `slam_ws/src/lidar_slam_bridge/scripts/slam_voxel.py` (new) | Vectorised voxel packing/dedup: floor, packed 21-bit keys, `lexsort`, unique tile/voxel boundaries, one set test per unique voxel. | Per-point `xrange` loop in the exporter. |
| `slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py` | Calls `slam_voxel.pack_new_voxels`; same voxel/tile size, caps, drop accounting, LVM1 payload. | Use the vectorised path. |
| `tests/test_dsm.py` (new) | 20 DSM tests (see D). | Replace the obsolete DTM halo test. |
| `tests/test_dem_halo.py` | Deleted. | Tested removed DTM behaviour. |
| `tests/synthetic_feed.py` | DSM status fields. | Keep the synthetic feed consistent. |
| `.gitignore` | `*.pyc`, `__pycache__/`. | Requested. |

Bugs found and fixed while testing the new code:

- `DemGrid.aggregate` set `previous = old estimate`, so the "median of three"
  was frozen at the first contribution. It now stores the last accepted
  contribution, making the estimate a real 3-sample median.
- `pit_spike_report` allocated a 9-slot stack but iterated 25 neighbours
  (5x5), raising `IndexError` on every call with the default window.
- `DemGrid.stats()` returned `confirmed_cells: 0` whenever no cell was valid
  yet, hiding the first-batch progress.
- GeoTIFF tag 42113 (`GDAL_NODATA`) held the citation; it now holds `-9999`
  and the citation moved to 42112 (`GDAL_METADATA`).

## B. Performance results

Benchmarks on this host (4-core x86-64, Python 2.7.17 for ROS nodes, Python
3.6.9 for the web app), 19,968-point scan, best of 5:

| Stage | Before | After | Speed-up |
| --- | ---: | ---: | ---: |
| Converter inner loop (py2) | 115.4 ms | 31.8 ms | 3.6x |
| Converter inner loop (py3) | 83.6 ms | 17.8 ms | 4.7x |
| Exporter voxel packing (py2) | 243.2 ms | 17.5 ms | 13.9x |
| Exporter voxel packing (py3) | 151.0 ms | 9.0 ms | 16.8x |

The converter's remaining cost is ROS 1 message construction/serialisation
(one `CustomPoint` object per point; ROS 1 has no typed message array), not the
numpy work. The exporter numbers exclude TCP send.

Live full-stack replay, `recording_204159` (967.5 s, 9,675 LiDAR frames),
FAST-LIO2 Release, loop closure off, `NO_DEM=1`:

| Metric | Value | Target |
| --- | ---: | --- |
| `/livox/lidar` | 10.03 Hz | — |
| `/livox/lidar_custom` | 10.04 Hz | ≥ 9.9 Hz — PASS |
| Dropped converted scans | 0 (rates equal over a 20 s window) | 0 — PASS |
| `/Odometry` | 10.04 Hz live; 9,618 states / 967.1 s = **9.94 Hz** | ≥ 9.5 Hz — PASS |
| End-to-start (10 s window means) | 0.070 m horizontal, **0.143 m 3-D** | ≤ 0.15 m — PASS |
| Gravity change (first→last) | **0.574°**, \|g\| 9.809 m/s² | < 1° — PASS |
| CPU | fastlio ~90 %, converter ~80 %, exporter ~5 %, bridge ~5 %, Flask ~1 % | — |
| RAM / swap | 2.88 / 3.73 GB used, 0.70 GB swap | — |
| Build | `CMAKE_BUILD_TYPE=Release`, `-O3 -DNDEBUG`; FAST_LIO commit `7cc4175` + local CMake change | — |

The earlier 2.24 Hz registration on the same bag was CPU contention from the
DEM worker plus the old converter/exporter; with the DSM worker off and both
hot loops vectorised, every scan is registered. The exporter reached its
2,000,000-voxel cap (148 tiles) and then dropped new voxels by design.

DSM offline run (`~/lidar_dem_diagnostics/loop1/bag_map.pcd`, 1,474,701
points, 74 batches of 20,000, 0.5 m cells):

| Stage (per batch) | median | p95 |
| --- | ---: | ---: |
| Corridor | 1.2 ms | 1.8 ms |
| Voxel noise filter | 15.0 ms | 17.6 ms |
| Robust elevation | 4.2 ms | 5.4 ms |
| Grid aggregation | 0.5 ms | 0.8 ms |
| Pit/spike diagnostics | 3.4 ms | 52.4 ms |
| Publish serialisation | 0.1 ms | 0.2 ms |
| **Whole batch** | **26.3 ms** | **66.1 ms** |

Publish payload 216 KB (248x218 grid). With the 2 s / 20,000-point flush the
worker is far below real time; the measured end-to-end publish latency is the
flush interval plus the batch time, well under the 5 s target.

## C. DSM quality results

Same offline map, 30 m corridor:

| Metric | Value | Target |
| --- | ---: | --- |
| Corridor points kept | 1,441,423 / 1,474,701 (97.7 %) | — |
| Occupied 0.5 m cells, raw → noise-filtered | 22,755 → 21,653 | — |
| Published DSM cells | 11,299 (49.7 % of raw, 52.2 % of noise-filtered) | — |
| Cells >1 m below 5x5 median (pit ratio) | **9.08 %** | < 0.5 % — **FAIL** |
| Cells >2 m above 5x5 median (spike ratio) | 7.89 % | diagnostic |
| Flat-patch P1–P99 spread | **5.75 m** | < 0.3 m — **FAIL** |
| Cells at x > 45 m (ghost field) | **114** | ~0 — **FAIL** |
| Elevation range | −1.73 … +18.82 m | — |
| GeoTIFF | 218x248 Float32, 0.5 m, nodata −9999, 42,798 nodata cells | valid |

Rank comparison on the same data (before the final pit masking): rank 3 →
13,645 cells, rank 2 → 14,368, rank 1 → 15,337. The 3rd-highest rule costs
~11 % coverage relative to the highest return, so it was kept as the default
rather than replaced by a fallback.

**These targets are not met, and the numbers must not be read as a DSM defect
alone.** The input is the raw FAST-LIO2 map from the earlier 2.24 Hz run
(2026-12-08), which the previous diagnostics already showed to contain ghost
clusters (ground p1 −11 m, +42 m outliers) and a tilted surface. The DSM
inherits that map: the low cells are far-field ghosts, not tile seams, and the
"flat patch" search never found a genuinely flat 10 m window. A clean,
loop-closed or better-registered map is required before judging the DSM
thresholds. Artefacts: `~/lidar_dem_diagnostics/loop1/dsm_eval/`
(`dsm_eval.json`, `dsm_current.tif`, `dem_meta.json`, `dsm_top_view.png`,
`dsm_3d.png`).

## D. Tests

Executed and passing:

- `python3 -m unittest tests.test_dsm -v` — **20/20 OK**: stray high point does
  not raise a cell; ghost pit detected/masked; supported depression kept;
  spike counted; corridor inside/outside; noise filter rejects isolated point
  and handles empty/small batches; 3rd-highest rank; <3 points ignored; two
  batches required; same batch reprocessed does not increment; 3-sample median
  follows the data; >3 m jump rejected; grid growth preserves cells; empty
  batch safe; short batch leaves grid empty; full batch produces cells; LVD1
  FULL+PATCH round trip; PATCH without FULL rejected; GeoTIFF metadata,
  orientation, nodata and values.
- `python2 tests/test_loop_closure.py -v` — 1/1 OK (unchanged back end).
- `python3 -m py_compile` on `webapp/app.py`, `dem_hub.py`, `dem_service.py`,
  `protocol.py`, `tests/test_dsm.py`; `python2 -m py_compile` on
  `livox_pc2_to_custom.py`, `slam_voxel.py`, `slam_web_bridge.py`;
  `bash -n` on `start_slam.sh`, `start_dem.sh`, `start_all.sh`;
  `node --check` on `dem_view.js` and `app.js`.

Not executable here:

- No hardware-in-the-loop DSM run against a live sensor (the 967.5 s bag was
  replayed, but the DSM worker was disabled to measure Gate A cleanly; the DSM
  was evaluated offline on the real map instead).
- No second-machine/Nano run.
- Absolute DSM accuracy is unverified (no survey/GNSS reference).

## E. Remaining issues

- DSM quality targets fail on the available map (see C). Re-run the offline
  evaluation on a clean loop-closed map before tuning thresholds.
- The pit mask (`hits <= 2`) removed 33 cells in the final grid-wide pass but
  the per-batch pass masks more; on a noisy map this can erase barely
  confirmed cells. `--pit-max-hits` and `--max-jump` are the tuning knobs.
- The 3rd-highest-per-batch rule needs ≥3 points per cell per batch; with
  sparse scans this costs ~11 % coverage versus rank 1 (measured above).
- The converter is still ~32 ms/scan in Python 2; the remaining cost is ROS 1
  message construction/serialisation. Removing the adapter entirely needs
  native `CustomMsg` (`xfer_format=1`) plus a FAST-LIO2 rebuild against
  `livox_ros_driver2` and a PointCloud2 adapter for the dashboard/recorder.
- The exporter hit its 2,000,000-voxel cap on the 16-minute run; raise
  `max_voxels` only with the RAM cost in mind.
- `README.md` still describes the old DTM/PDAL worker; it was not rewritten in
  this change (AGENTS.md and this report are authoritative).
- Tracked `.pyc` files remain in git (the new `.gitignore` only prevents new
  ones); removing them from the index was not requested.

## F. Commands

```bash
# tests
python3 -m unittest tests.test_dsm -v
python2 tests/test_loop_closure.py -v

# compile / syntax
python3 -m py_compile webapp/app.py webapp/dem_hub.py webapp/dem_service.py \
  webapp/protocol.py tests/test_dsm.py
python2 -m py_compile slam_ws/src/lidar_slam_bridge/scripts/livox_pc2_to_custom.py \
  slam_ws/src/lidar_slam_bridge/scripts/slam_voxel.py \
  slam_ws/src/lidar_slam_bridge/scripts/slam_web_bridge.py
bash -n scripts/start_slam.sh scripts/start_dem.sh scripts/start_all.sh
node --check webapp/static/js/dem_view.js

# benchmarks (isolated, no ROS)
python2 /tmp/bench_slam.py
python3 /tmp/bench_slam.py

# DSM offline evaluation on the real map
python3 /tmp/eval_dsm.py

# Gate A: full replay (isolated master, no tunnel, no DSM worker)
mkdir -p /tmp/gateA/roslog
setsid env ROS_MASTER_URI=http://127.0.0.1:11312 ROS_LOG_DIR=/tmp/gateA/roslog \
  NO_TUNNEL=1 NO_DEM=1 SLAM_BACKEND=fastlio2 bash -c \
  'python2 /opt/ros/melodic/bin/rosmaster --core -p 11312 -w 3 & sleep 3; \
   exec ./scripts/start_all.sh /home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag' \
  > /tmp/gateA/run.log 2>&1 &
# rates
source scripts/ros_py2_env.sh; ros_py2_sanitize
export ROS_MASTER_URI=http://127.0.0.1:11312
source ~/pdal_dem/fastlio_ws/devel/setup.bash
rostopic hz /livox/lidar /livox/lidar_custom /Odometry

# rebuild FAST-LIO2 as Release (if building in this checkout)
cd slam_ws && catkin_make -DCMAKE_BUILD_TYPE=Release
```

---

# 15. 2026-12-10 — review close-out: DSM acceptance metrics, Gate A with the DSM worker, tornado diagnosis

Nothing was committed or pushed. The working tree holds the 2026-12-09 DSM /
converter / exporter work plus the small evaluation and documentation changes
from today. No sensor, config, FAST-LIO2 source or dataset was modified.

## A. What was finished today

1. `tools/eval_dsm.py` now reports a **primary** block that matches the review:
   - ground-plane violation (% of valid cells >1 m below the fitted plane);
   - trajectory height on `ground_like` cells only
     (`ground_like_median`, `ground_like_p90`), with canopy cells (>2 m above
     the path) counted separately;
   - a **stable ghost definition** (`ghost_cells_far` = valid cells farther
     than `--ghost-distance`, default 30 m, from the walked path) alongside the
     historical `ghost_cells_x_gt` (x > 45 m). Distance is independent of how
     far the map extends, so it is comparable between runs; the x > 45 m count
     is not.
   - `delta_median` is kept for historical comparison only and is explicitly
     labelled canopy-inclusive in the JSON.
   New CLI flag: `--ghost-distance` (default 30.0 m).
2. `tests/test_eval_dsm.py` updated for the new argument and now asserts
   `primary` and `ghost_cells_far`.
3. Gate A was re-run **with the DSM worker enabled** (the previous Gate A used
   `NO_DEM=1`), and the map/trajectory/DSM were exported before the stack
   stopped at the end of the bag.
4. `README.md` §11.1 now contains copy-paste-ready commands: canonical
   FAST-LIO2 start, a deliberate `builtin` A/B reproduction in terminal order,
   the RViz fixed frame (`camera_init`), and commands to stop the stack.

## B. Environment and exact commands

Host: Ubuntu 18.04, 4 cores, 3.7 GB RAM, ROS Melodic, Python 2.7 / 3.6.
FAST-LIO2: `~/pdal_dem/fastlio_ws`, Release, message package
`livox_ros_driver`. Loop closure: **off** (`LOOP_CLOSURE=0`), so the map is the
raw FAST-LIO2 frame for the plane/drift comparison.

```bash
# master (a stale roscore can be left over; stop it first)
pkill -INT -f '[r]oscore' || true

# Gate A with DSM enabled, no tunnel, FAST-LIO2, loop closure off
cd /home/rajesh/rviz_web_app
setsid env NO_TUNNEL=1 SLAM_BACKEND=fastlio2 LOOP_CLOSURE=0 \
  ROS_LOG_DIR=/tmp/opencode/gateA/roslog \
  LIDAR_DEM_DIR=/tmp/opencode/gateA/dem \
  ./scripts/start_all.sh \
  /home/rajesh/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag \
  > /tmp/opencode/gateA/run.log 2>&1 &

# while it runs: sample /api/status; download the map near the end
curl -s http://127.0.0.1:5000/api/status
curl -s http://127.0.0.1:5000/api/map/export.pcd -o map.pcd
curl -s http://127.0.0.1:5000/api/map/export.trajectory -o traj.csv

# A/B on the exported map (same plane, same trajectory)
python3 tools/eval_dsm.py map.pcd --trajectory traj.csv \
  --label corrected --out ~/lidar_dem_diagnostics/gateA_dsm_run2
python3 tools/eval_dsm.py map.pcd --trajectory traj.csv \
  --label previous --legacy --min-cell-hits 2 --max-jump 3.0 \
  --out ~/lidar_dem_diagnostics/gateA_dsm_run2
```

Artefacts (kept): `~/lidar_dem_diagnostics/gateA_dsm_run2/`
`map.pcd` (1,967,105 points), `traj.csv` (4,604 poses), `mat_pre.txt`
(9,671 states), `dem_live/current.tif`, `dem_live/dem_meta.json`,
`api_status_final.json`, `status_timeline.log`, both eval JSONs and eight PNGs.

## C. Gate A with the DSM worker — measured (PASS/FAIL)

Bag: `recording_204159`, 967.52 s, 9,675 `/livox/lidar`, 193,505 `/livox/imu`.

| item | measured | verdict |
| --- | --- | --- |
| `/Odometry` states | 9,671 over 967.1 s = **9.999 Hz** | PASS |
| live cloud | 9.96 fps, 9,494 frames, 19,968 pts | PASS |
| global map | 2,022,203 points, 148 tiles, **0 dropped** | PASS |
| end-to-start (first/last 10 s means) | 0.0707 m horizontal, 0.1259 m vertical, **0.1444 m 3-D** | PASS |
| raw last − first pose | 0.1048 m 3-D | PASS |
| gravity change | **0.5765°** initial→final, max 0.78° vs first; \|g\| 9.8090 m/s² | PASS |
| DSM worker | 16,928 cells, 284 batches, flush p95 **77.7 ms**, publish p95 **2.246 s**, `error: null`, `geotiff_error: null` | PASS |
| DSM elevation | −3.067 .. +20.543 m | — |

This reproduces the 2026-12-09 Gate A improvement: ~10 Hz registration with
zero dropped scans, sub-0.15 m return-to-start error, and stable gravity. It
also shows the DSM worker does not perturb SLAM (map 2.02 M points, 0 dropped,
no flush errors). The map was downloaded at bag time 873.4 s (31.5 MB PCD);
the final in-memory map had 2.02 M points when the bag ended.

## D. DSM A/B on the Gate A map (primary metrics first)

Same input map, same trajectory, same fitted ground plane
(normal `(0.0283, 0.0009, 0.9996)`, point `(16.117, −7.706, −1.1215)`).

| metric | corrected (median3, hits 1, no jump gate) | previous (legacy, hits 2, jump 3 m) |
| --- | ---: | ---: |
| raw cells | 23,575 | 23,575 |
| valid / published cells | **21,070 (89.4 % of raw)** | 15,846 (67.2 % of raw) |
| cells >1 m **below** plane | **0 (0.0 %)** PASS | 0 (0.0 %) PASS |
| plane median offset | +8.16 m | +4.06 m |
| trajectory cells within 1 m | 1,062 | 1,006 |
| canopy cells (>2 m above path) | 839 | 303 |
| **ground_like median** | **−1.072 m** | −1.087 m |
| **ground_like P90** | **0.445 m** | 0.479 m |
| ghost cells >30 m from path | 1,413 (6.71 %) | 516 (3.26 %) |
| ghost cells x > 45 m (historical) | 3,603 | 2,425 |
| batch time median / p95 | 26.8 / 65.2 ms | 57.5 / 75.1 ms |
| grid memory | 1.46 MB | 0.72 MB |

Interpretation:

- **Primary acceptance passes.** The DSM never puts a surface >1 m below the
  fitted ground plane in either configuration, and the near-path ground-like
  cells sit 1.07 m below the walked trajectory — the expected hand-held sensor
  height. This is the metric that replaces the old pit/spike ratio.
- **Trajectory height is only meaningful on `ground_like`.** 839 of 1,062
  near-path cells are canopy (the walk is under trees); including them gives
  `delta_median` +10.66 m, which is a tree, not an error. The JSON says this
  explicitly; only `ground_like_*` is acceptance.
- **The corrected configuration publishes more surface, not fewer ghosts.**
  It accepts single-observation cells (hits 1) and has no 3 m upward gate, so it
  keeps 89 % of raw cells instead of 67 %. That extra coverage includes far
  cells: 1,413 vs 516 at >30 m, i.e. the far-cell *fraction* rises from 3.3 % to
  6.7 %. That is an honest trade-off, not a ghost reduction. The 3 m upward
  gate is what suppresses far upward outliers in the legacy config; it also
  blocks real roofs/rises, which is exactly why it was removed.
- **The x > 45 m count is not a reduction claim.** It grows with coverage
  (3,603 vs 2,425) and the two configs do not publish the same cell set.

## E. Tornado diagnosis (documented; live A/B NOT RUN today)

The "tornado" is an accumulation-frame failure, not a FAST-LIO2 registration
bug. `README.md` §11.1 now has the full procedure. Summary:

- **Wrong backend:** without `SLAM_BACKEND=fastlio2`, `start_all.sh` runs the
  bundled ICP `builtin` backend. It has no IMU/gravity constraint and no loop
  closure, so yaw drifts and the global map/`/path` wind around while the live
  scan stays correct.
- **Looping a stateful backend:** `BAG_LOOP=--loop` rewinds header stamps;
  FAST-LIO2 integrates a negative dt and corkscrews upward. Loop only with
  `NO_SLAM=1`, or restart `laserMapping` per pass.
- **Duplicate publishers:** two `rosbag play`, a leftover `laserMapping` or a
  driver plus a bag interleave timelines.
- **RViz fixed frame:** `/cloud_registered`, `/Odometry` and `/path` are in
  `camera_init`; viewing with `body`/`livox_frame` rotates the world.

The README lists the five-terminal A/B (roscore → web → bridge → builtin SLAM →
bag), the `watch` command on `/Odometry`, the RViz frame, and the stop commands
(`pkill -INT` on rosbag/roslaunch/app plus `rosnode kill`).

**Verdict: code/README-confirmed, live `builtin` reproduction NOT RUN in this
session.** The canonical FAST-LIO2 run in §C is the positive control; no new
evidence contradicts the existing diagnosis. Do not claim a measured tornado
from this run.

## F. Tests and validation

| check | result |
| --- | --- |
| `python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm -v` | **44 OK** |
| `python2 tests/test_converter.py -v` (ROS + `~/pdal_dem/fastlio_ws` sourced) | **6 OK** |
| `python3 -m py_compile tools/eval_dsm.py webapp/*.py tests/*.py` | clean |
| `bash -n scripts/*.sh`; `node --check` on the changed JS | clean (unchanged today) |
| Gate A with DSM | PASS (§C) |
| DSM A/B | primary PASS (§D), ghost fraction not reduced |

## G. Remaining issues / not done

1. **Far-cell fraction is not reduced** by the corrected aggregator. If a
   metric target requires it, add an explicit far-distance rejection (or a
   second pass once the trajectory is complete) instead of the 3 m upward gate.
   This is a design decision, not a bug fix.
2. **Canopy dominates the near-path sample.** Only 223 of 1,062 near-path cells
   are ground-like on this tree-lined walk; report the sample size with the
   median.
3. **DSM publish latency** is 2.25 s p95 because batches publish every ~2 s;
   acceptable for a surface product, not a live obstacle map.
4. **Live `builtin` tornado A/B** was not re-run; the procedure is documented.
5. **Nano parity, live-sensor replay and native CustomMsg** were not tested
   today (no Nano, no sensor connected). No performance claim is made for the
   Nano.
6. **No commit and no push.** `git status` remains the authoritative change
   list.

---

# 16. 2026-12-10 (later) — laptop close-out: far_cells root cause, ground_like_p90, Flask CPU, pipeline audit

Laptop only; **the Nano was not touched and no Nano claim is made**. Nothing was
committed or pushed. The incoming dataset was not used — everything below is
measured on artefacts already on this machine (`gateA_dsm_run2/map.pcd` +
`traj.csv`: the `recording_204159` replay, 1,967,105 points, 4,604 poses) and on
the running stack with synthetic-but-protocol-exact input.

## A. Initial status (verified against the code, not the docs)

* HEAD `25c54a3` "9.3 completed"; tree clean except the FAST_LIO submodule
  (`CMakeLists.txt`, the Release fix). Branch `main`.
* The 2026-12-09/10 implementation is present as described: DSM-only NumPy
  pipeline, `min_cell_hits=1`, `max_jump=0`, median-of-3, `pit_max_hits=0`,
  `VoxelIndex` int64 tiles, pre-serialized CustomMsg, `tifffile==2020.9.3`.
* 44 python3 tests were green before this session; the previously reported Gate
  A numbers (9.999 Hz, 0 dropped, 0.144 m 3-D drift, 0.58° gravity change) are
  in `gateA_dsm_run2/api_status_final.json` and stand.

## B. A — the 1,413 `far_cells` discrepancy

| measurement | value |
| --- | --- |
| valid cells | 21,070 |
| cells > 30 m from the walked path | 1,413 (6.71 %) |
| their distance range | **30.01 – 36.90 m** |
| cells > 38 m | **0** |
| corridor keeps | 21,070 / 21,070 (100 %) |
| cells the corridor wrongly rejects (dist ≤ 30 m) | 0.00 % (0 of 60,000 sampled) |

**Root cause:** the metric and the filter defined "30 m" differently.
`TrajectoryCorridor` keeps whole 5 m lookup cells whose near edge is inside the
radius, so it admits real surface out to `radius + cell·√2` = 37.07 m; the
evaluator scored exact point-to-pose > 30 m. Every "far" cell was therefore real
surface on the outer ring, admitted by design.

**Not the cause:** coordinate frames (both local metres), voxel indexing, cell
aggregation, or visualisation. The corridor also does not *reject* valid cells —
a pose-exact variant lost 0.01 % of ≤30 m points and admitted fewer, so the
cell-centred rule stays.

**Correction (metric, not filter):** `--ghost-distance` defaults to `auto` = the
corridor admission bound; the JSON records `basis`, `corridor_bound_m` and
`max_distance_m`; a new `cells_beyond_corridor_bound` is the real assertion.
`--ghost-distance 30` reproduces the old number. The corridor threshold was
**not** widened to hide anything.

**Before → after (same map):** `ghost_cells_far` 1,413 → **0**,
`cells_beyond_corridor_bound` 0, coverage unchanged at 21,070 cells (89.4 % of
raw), plane violation 0.0 % both. No accuracy or coverage change.

## C. B — `ground_like_p90` defined and validated

Old: near-path cells, canopy cut at `delta > 2 m`, P90 of the raw delta (0.445 m
here). Weaknesses: +2 m is not a ground cut (admits walls/hedges/vegetation
above the sensor), ghosts below could be included, and the result depended on
whatever the cut admitted.

New (NumPy only, no classification, no PDAL):
1. candidates = valid cells within `--traj-radius` (1 m) of the path;
2. `delta = z_dsm − z_traj(nearest pose)`;
3. ground level = **peak of the delta histogram** (0.05 m bins) inside the
   plausible sensor-height window −3.0…−0.2 m (`_ground_level`): canopy is above
   the sensor and excluded by construction, deep ghosts fall outside, and the
   estimate is stable on few cells (`--ground-height` overrides);
4. ground-like = `|delta − ground| ≤ --ground-band` (default **0.5 m**),
   symmetric so below-ground ghosts are excluded too;
5. reported: `ground_like_p90` (signed offset), `ground_like_abs_p90`,
   `ground_like_offset_median`, `ground_height_m`, `canopy_cells` (still >2 m,
   comparable), `above_band_cells`, `below_ground_cells`,
   `ground_like_p90_legacy`.

Validation (Gate A map):

| | corrected | previous (legacy) |
| --- | ---: | ---: |
| ground height (estimated) | 1.11 m | 1.11 m |
| ground-like cells | 138 | 505 |
| ground_like_median | −1.109 m | −1.107 m |
| **`ground_like_p90`** | **+0.064 m** | +0.100 m |
| `ground_like_abs_p90` | **0.065 m** | 0.100 m |
| offset median | +0.010 m | — |
| canopy / above band / below band | 839 / 924 / 0 | 303 / 501 / 0 |
| old metric (`..._legacy`) | 0.445 m | 0.479 m |

The near-path ground is reproduced to **6.5 cm (P90)**. Sensitivity: band 1.0 m
gives 0.69 m (22 cells of grass/kerb sit 0.5–1.0 m above ground), band 0.5 m
gives 0.065 m — the distribution has a clear break at 0.5 m, hence the default.
Robustness is covered by tests: canopy-only input returns `None` rather than a
number, and isolated canopy/ghost populations do not move the estimate.

## D. C — Flask CPU (two defects, both measured)

Harness: the real backend + real DSM worker, fed through the real protocols
(LVP1 19,968-point scans at 10 Hz to 8765; LVM1 tiles/poses at 10 Hz to 8766 with
2,000 points/s), one browser consumer added at a time, 30 s each, CPU from
`/proc/<pid>/stat`, % of one core.

| consumer added | before | after |
| --- | ---: | ---: |
| ingest only | 4.0 | 3.4 |
| + `/api/status` @ 1 Hz | 8.9 | 4.7 |
| + `/ws/dem` | 9.7 | 4.6 |
| + `/ws/map` | 15.9 | 6.6 |
| + `/ws/points` | **101.2** | **7.2** |

1. `/ws/points` **busy-wait** — `FrameHub.wait_for_frame` skipped its condition
   wait whenever a frame was already held (always true after the first frame),
   so the thread spun ~90 ms out of every 100 ms. One core per connected
   browser; this is the real explanation of the old "flask 20.6 %".
2. `/api/status` **17.5 ms** — 15.5 ms of it was two `/proc` scans per request
   (582 `open()` calls for `rviz` + `cloudflared`). One cached scan (2 s TTL)
   now serves all; **2.1 ms**.
3. Event logs were **unbounded** (`event_log_size` accepted, never used): every
   tile/patch payload stayed alive for the session (~30,000 events on a 967 s
   replay). Now `deque(maxlen=…)` (map 512, DSM 64) with snapshot resync.
4. `/ws/map` snapshot **re-packed the whole map** per connect/resync:
   **0.1 ms instead of 27.2 ms**, no second 31.5 MB copy (2 M-point map).
5. GeoTIFF was written **under the grid lock**; the copy stays under the lock,
   encode+write moved outside (`dsm_export_arrays` / `write_dsm_geotiff(arrays=)`).

Deliberately unchanged: DSM tab renders at display rate while active (browser,
no polling, dirty-block rebuilds only); one `/ws/map` message per tile event (a
batching protocol change was not justified).

## E. D — pipeline audit (DSM-only)

Flow confirmed: Livox → driver (`xfer_format=0`) → pre-serialized CustomMsg
converter → FAST-LIO2 → `slam_web_bridge` (`VoxelIndex`, 20 m tiles) →
`map_ingest` → `map_hub` → `dem_service` (corridor → 0.3 m noise → rank-3/cell →
median-of-3 grid → LVD1) → `dem_hub` → GeoTIFF + `/ws/dem`.

* No PDAL/SMRF/ground-classification/halo/`ground_points.pcd` references left in
  code; `pdal` is not imported anywhere. Remaining matches are prose or the
  `~/pdal_dem/...` workspace path.
* No duplicate conversions or redundant disk I/O (one GeoTIFF + one meta per
  `--export-interval`; exports also over HTTP).
* Buffers bounded: last frame, map `max_points`/`max_tiles`/event log, DSM
  buffer (20k or 2 s), exporter 4 M voxel cap, 200-sample latency deques.
* Pre-existing, not fixed: `/api/map/export.pcd` takes `POINTS` from `stats()`
  and then streams, so exporting mid-run can give a header one or two tiles
  larger than the body. Export from a finished run.
* `MapIngestServer` clears the socket timeout after HELLO; a peer that dies
  without closing holds a blocked thread until the socket errors.

## F. The "spinning command"

`scripts/start_live.sh` parked in `while :; do sleep 3600; done` when a Livox
driver was already publishing: a second `start_live.sh` / `start_all.sh --live`
printed one line and never returned, while `start_all.sh`'s `kill -0` check made
it look healthy. It now exits 0 (`nothing to start (rc 0)`) and `start_all.sh`
distinguishes rc 0 ("reusing the driver") from a real failure.

Also: `start_all.sh` now **refuses to start** when port 5000/8766/8765 is in use
(previously the new backend died on bind while the readiness probe answered from
the *old* dashboard, so the script reported success); `start_slam.sh --check`
resolves and exits without launching a persistent `roslaunch`; `start_dem.sh`
honours `DSM_RESOLUTION`, `DSM_FLUSH_S`, `DSM_CORRIDOR_M`.

## G. Files modified

`webapp/frame_hub.py`, `webapp/map_hub.py`, `webapp/dem_hub.py`,
`webapp/protocol.py`, `webapp/dem_service.py`, `tools/eval_dsm.py`,
`tests/test_eval_dsm.py`, `scripts/start_live.sh`, `scripts/start_all.sh`,
`scripts/start_slam.sh`, `scripts/start_dem.sh`, `README.md`, `AGENTS.md`,
`claude_answers.md`. (Plus the pre-existing FAST_LIO submodule `CMakeLists.txt`
modification, untouched.)

## H. Tests and checks actually run

* `python3 -m unittest tests.test_dsm tests.test_slam_voxel tests.test_eval_dsm`
  → **50 OK** (25 + 9 + 16; was 44 before the six new metric/determinism tests).
* `python2 tests/test_loop_closure.py` → OK.
* `python2 tests/test_converter.py` (ROS + `~/pdal_dem/fastlio_ws`) → 6/6 OK.
* `py_compile` on all webapp/tools/tests modules; `bash -n` on the four scripts;
  `start_slam.sh --check` / `--help` exercised.
* Live functional checks (not compile-only): `/ws/map` snapshot reconstructs
  `map.points` exactly (194,000/194,000, 3/3 tiles); `/api/map/export.pcd`
  header == body == 158,000 points with no traceback; `/api/status`
  2.0–2.2 ms/call with a live grid; GeoTIFF written and read back (148×190
  Float32, tags intact, 13,073 valid cells), no `geotiff_error`.
* DSM A/B re-run on the Gate A map → `~/lidar_dem_diagnostics/gateA_dsm_run3/`.

## I. Pending / limitations

1. **A fresh Gate A replay with today's binary was NOT run** — the new dataset
   transfer was in flight. Throughput/drift figures remain the run2 replay; the
   CPU figures come from the protocol harness (real backend, real worker,
   synthetic input at live rates). Marked pending.
2. Far field beyond 37 m stays unmapped by design (corridor). A final
   trajectory-aware second pass would be needed to widen it.
3. Canopy-dominated walks give small ground-like samples (138/1,062 here) —
   always report the count with the P90.
4. `/api/map/export.pcd` header/body race (pre-existing).
5. Still open from 2026-12-09: live `builtin` tornado reproduction, native
   `livox_ros_driver2` CustomMsg migration.

## J. Deferred to the Nano

Parity measurement of the new CPU/status numbers on aarch64 (`~/mx_ws`,
`livox_ros_driver2`, `OPENBLAS_CORETYPE=ARMV8`, venv `~/venvs/mx`), any Nano
config/launch/deployment change, and re-validation there of the `/proc` scan
cost, the 2 s process-cache TTL, `deque(maxlen=512)` sizing and the DSM flush
rate on 4 ARM cores. No Nano deployment or testing was started.

---

# 17. 2026-12-14 — full-bag Nano run: FAST-LIO2 is 6 min behind and nothing reports it

Analysis only. No source, config, launch file or binary was changed on the
laptop or the Nano; nothing was committed or pushed. This section answers "why
did the Nano only process part of the bag, and was it dropping frames?" using
the artefacts of the user's own full-bag run.

## A. The run

`SLAM_BACKEND=fastlio2 ./scripts/start_all.sh <bag>` on the Nano
(`tegra-ubuntu`, 192.168.1.103), full stack (Flask + live bridge + SLAM + DSM),
loop closure off, Cloudflare tunnel up.

* bag: `recording_204159` — **967.5 s**, 9,675 `/livox/lidar` (9.99 Hz),
  193,505 `/livox/imu` (201.7 Hz), 4.8 GB, read from the SD card.
* FAST-LIO2 from `~/mx_ws` (`livox_ros_driver2`), run 06:49–07:05 UTC
  2026-12-14.

Evidence, all read-only (copies in `/tmp/opencode/nano_matpre/`):

| source | rows |
| --- | ---: |
| `~/mx_ws/src/FAST_LIO/Log/mat_pre.txt` | 5,874 (one per registered scan) |
| `/api/status` sampled every 10 s | 96 samples / 955 s |
| converter frame counter, 5 s | 192 samples |
| `~/.ros/log/81c690ca-…/` | master, rosout, exporter, converter logs |

## B. The result — PASS on quality, FAIL on throughput

| signal | value |
| --- | ---: |
| converter → FAST-LIO2 | **9,600 frames / 955 s = 10.05 Hz** (median 10.00, range 9.85–10.15, 0 empty intervals) |
| FAST-LIO2 registered | **5,874 scans** |
| bag time covered | **0.30 – 587.60 s of 967.5 s = 60.7 %** |
| effective rate | **6.15 Hz** (10 Hz input) |
| wall cost / registered scan | **163 ms** vs a 100 ms budget |
| exporter | `dropped = 0`, `queue = 0` throughout |
| map at teardown | 1,185,898 pts / 105 tiles / 2,221 trajectory vertices → 1,240 voxels/s (MAXN bench 2,030/s) |

**Verdict: FAST-LIO2 is 1.6× too slow for real time on this run, and the last
39 % of the recording was never mapped.**

## C. Root cause — a backlog, not skipped frames

| `mat_pre` interval | value |
| --- | ---: |
| median `dt` | **0.100 s** |
| max `dt` | **0.107 s** |
| `dt` > 0.15 s | **0** |
| `dt` > 0.5 s | **0** |

5,874 rows form a **contiguous prefix of bag time** ending at 587.6 s;
`No point, skip this scan!` appears **once**, at startup. A skipping estimator
would show 0.2/0.3 s `dt` gaps — there are none.

So the missing **3,726 frames were still in the subscriber queue** at teardown:

```
3,726 × (~19,968 pts × 19 B ≈ 379 KB) ≈ 1.38 GB  ≈ 373 s of bag lag
```

They were accepted silently because the queue is effectively unbounded:

```
slam_ws/src/FAST_LIO/src/laserMapping.cpp:845-848
  nh.subscribe(lid_topic, 200000, livox_pcl_cbk);
  nh.subscribe(imu_topic, 200000, imu_cbk);
```

**Why this is the dangerous part:** every dashboard signal stayed healthy —
`slam.status: mapping`, `pose_age_s` ≈ 0.1 s, `dropped: 0`, `queue: 0`, DSM
growing, live cloud at ~10 fps / ~20k points. The only symptom is that the
**global map is ~6 minutes behind the bag**, and if the run is stopped before
the estimator drains, that tail is lost. The live cloud is unaffected because
`ros_bridge` reads `/livox/lidar` directly, not through SLAM.

## D. The estimate on the processed 61 % was good

| check | value | verdict |
| --- | ---: | --- |
| \|g\| first / last | 9.8090 / 9.8090 m/s² | PASS |
| gravity drift, 587 s | **0.881°** | PASS |
| position z span | −0.661 … +0.660 m (1.32 m) | level walk, no climb |
| max inter-scan position jump | **0.079 m** | no divergence |
| end pose | (2.64, −23.10, 0.62) m | agrees with the laptop over the same prefix to 0.4–1.6 m |

Therefore: not a FAST-LIO2 quality defect and not a map-frame defect. It is a
**deadline/backlog** defect in how the node is fed and how the feed is bounded.

## E. Why 163 ms/scan when the bench measured 99 ms (MAXN) and 129 ms (5 W)

| run | ms/scan | note |
| --- | ---: | --- |
| this full-bag run | **163** | full stack, tunnel up, SD-card bag |
| MAXN bench (`§8`, SLAM half) | 99 | no Flask, no DSM, no browser |
| 5 W bench (`§8`, SLAM half) | 129 | 2 cores online |

Slower than **both** benches, so "it was in 5 W" is not a complete explanation.

* **Known contributors:** full stack running; Cloudflare tunnel
  (`/tmp/lidar_cf_tunnel.log`, 06:50); bag read at 5.28 MB/s from the same SD
  card the map/DSM writes to.
* **Not recoverable:** the power mode of that run — `journalctl` has no
  `nvpmodel` records for the window. The Nano reports MAXN now (4 cores,
  `online=0-3`), but that was set later.
* **Honest conclusion:** low-power mode and/or full-stack contention; a single
  cause cannot be attributed from these artefacts. Pinning `nvpmodel` and
  sampling `top` during the same bag is what would settle it — which is exactly
  what the proposed logger automates.

## F. Proposed changes (NOT implemented)

1. **Automatic metrics capture in `logs/`.** `start_all.sh` starts a 1 Hz
   sampler writing `logs/run_<timestamp>/` — `/api/status` JSON, per-process
   CPU/RSS/swap from `/proc`, `nvpmodel -q` + `nproc` + online CPUs + governor,
   FAST-LIO2 backlog (converter frames − `mat_pre` rows) and `mat_pre` Hz over
   sliding windows, plus an end-of-run summary such as
   `FAST-LIO2 processed 5874 of 9600 scans (61.2 %), mean 163 ms/scan, backlog 373 s`.
   The `mat_pre` path must come from `scripts/fastlio2_ws.sh` (laptop
   `~/pdal_dem/fastlio_ws`, Nano `~/mx_ws`), never a hardcoded path.
2. **Bound the FAST-LIO2 input queue** (currently 200,000) so a shortfall is
   logged as dropped frames instead of silently holding ~1.4 GB of stale scans
   on a 3.9 GB board. This does not make the Nano faster.
3. Re-measure at MAXN with the full stack once (1) and (2) exist; only then
   tune `point_filter_num` / `max_iteration`, or keep long sessions on the
   laptop.

## G. How to check any run yourself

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
rostopic hz /livox/lidar_custom -w 100
```

Early stop **without** `dt` gaps = backlog (queue). **With** gaps = frame
skipping. They need different fixes.

## H. Limits

* One run, one bag; no `top` capture from that run, so the CPU split is
  inferred rather than measured.
* Power mode of the run unknown.
* 1.38 GB backlog computed from CustomMsg size (19 B/point × ~19,968 points) and
  the delivered-frame counter, not from process RSS.
* Nothing was changed to make FAST-LIO2 faster; the recommendation is to make
  the shortfall observable first.
