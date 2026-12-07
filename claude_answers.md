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
