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

