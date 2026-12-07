# Livox Mid-360 → FAST-LIO2 → PDAL → DEM → Three.js — diagnosis

Run: `./scripts/start_all.sh --live`, FAST-LIO2 backend, 2026-12-07 20:05,
exported to `~/lidar_dem`. **No repository file was modified.** Everything below
is measured from that run plus the map snapshot saved at `/tmp/map.pcd`
(8 986 points, taken ~5 min in).

---

## A. System status

| Item | Result |
| --- | --- |
| OS / ROS | Ubuntu 18.04.6, x86_64, 4 cores; ROS Melodic |
| Live driver | `livox_ros_driver2_node`, xfer_format 0, 10 Hz, SN `ARMCP6B0035693` |
| `/livox/lidar` | ~10.0 Hz, 19 776–20 256 points/frame, frame `livox_frame` |
| `/livox/imu` | ~200.9 Hz |
| SLAM | FAST-LIO2 (`/home/rajesh/pdal_dem/fastlio_ws`), `/cloud_registered` + `/Odometry`, `status: mapping` |
| Global map | 8 986 points, 8 tiles, trajectory 3.21 m, `dropped_points: 0` |
| Web/WS | Flask up, 1 WebSocket client connected, 246 MiB sent over 1 231 frames @ 9.9 fps |
| PDAL | vendored 1.6.0, `pdal_failures: 0`, `dem.error: None` |
| RAM during run | ~546 MB available, 637 MB swap in use (tight but survived) |

The whole chain — sensor → driver → FAST-LIO2 → exporter → backend → WebSocket —
is functioning. The failure is confined to the DEM stage.

## B. DEM diagnostics (live)

`/api/status` `dem` block at the end of the run:

```json
{"batches": 4, "tiles_completed": 3, "ground_points": 0, "width": 0, "height": 0,
 "min_elevation": null, "max_elevation": null, "has_grid": false,
 "status": "processing", "error": null, "reset_count": 1,
 "pdal_version": "pdal 1.6.0 (git-version: Release)", "coordinate_mode": "LOCALIZED"}
```

`~/lidar_dem` contains **only** `dem_meta.json` (495 B) — no `current.tif`, no
`ground_points.pcd`, because a 0×0 grid has nothing to write.

So the DEM worker receives data and runs classification, but produces zero ground
points, therefore never reaches `ready` and never publishes a grid to the
frontend (the Three.js DEM layer stays empty).

## C. Confirmed bug 1 — halo points replace the queued batch

`process_tile()` (`webapp/dem_service.py`) starts with:

```python
halo = self._halo_points(key)
if halo is None: halo = points
mask = self.classifier.classify(halo)
```

`_halo_points()` scans `self.pending` for the 3×3 neighbourhood **including the
centre key**. But the centre tile's batch was already removed from `pending` by
`ingest()` / `flush_idle()` before being queued, so it is not there any more. As
soon as any neighbouring tile still has pending points, `halo is not None` and
the tile's own batch is silently discarded; the classification result is then
filtered back to the centre tile and comes back empty.

The live map spans x −8.1…+9.1, y −8.8…+10.0 m, i.e. four 20 m DEM tiles
`(-1,-1) (-1,0) (0,-1) (0,0)` — neighbours are always pending, so this fires on
essentially every tile. That is exactly the observed `batches: 4`,
`tiles_completed: 3`, `ground_points: 0`.

Reproduced offline on the real map (same 20 m tiling, same classifier):

| code path | classified ground | centre-tile ground |
| --- | --- | --- |
| current (`halo` only) | 2 144 | **0** |
| fixed (`batch + halo`) | 2 172 | **408** |

Fix: classify `np.vstack([points, halo])` instead of `halo` alone.

## D. Confirmed bug 2 — first observation is permanent (`DemGrid.update()`)

```python
np.fmin.at(self.values, (iy, ix), z)
```

The lowest value ever seen in a cell wins forever, with no observation count and
no correction path. One spurious low return (multipath, dust, an object passing
over the ground) permanently dents the surface, and repeated good observations
can never repair it. Fix: counted running mean per cell with outlier rejection,
keeping `update()` / `stats()` / `to_bytes()` signatures unchanged.

## E. The bigger problem — SMRF is classifying the ceiling, not the floor

This is independent of the two bugs above and matters more.

Running the repo's own `GroundClassifier` on the 8 986-point live map:
2 172 points classified ground in 0.20 s, 0 PDAL failures — but **2 144 of those
ground points lie at z ≈ +2.0 m**, not at the floor.

Plane fits on the snapshot:

| surface | points | height | tilt | residual σ | range |
| --- | --- | --- | --- | --- | --- |
| dominant plane | 5 380 | **z = +1.98 m** | 0.36° | 0.017 m | 0.6–10.6 m |
| secondary plane | 321 | z = +1.00 m | 0.06° | 0.058 m | 1.6–11.0 m |
| floor candidate | 401 | z = −0.06 m | 2.85° | 0.154 m | 0.3–5.2 m |

Map extent 17.1 × 18.9 × 6.9 m; vertical occupancy is overwhelmingly 1.5–2.5 m
(6 203 of 8 986 points) and almost nothing below −1.0 m.

Why SMRF picks the ceiling: it works from a minimum surface. Over 1 m cells,

- **45 %** of cells have their *lowest* return above 1.5 m,
- 59 % above 0.8 m,
- only **13 %** have any return below 0.3 m.

With `--smrf-window 18.0 --smrf-threshold 0.3 --smrf-cell 1.0`, the morphological
opening smooths the sparse low returns away and the reference surface settles at
≈2 m, so the dense plane there is labelled ground and the real floor is rejected
as too far below it.

The floor is barely sampled because of geometry: a thin, grazing-incidence band
(0.3–5.2 m range, 401 points). A Mid-360 has a −7°…+52° vertical FOV, so a floor
close to the sensor height falls outside the lower edge, while the surface above
it is sampled densely.

### What this means for the mounting question

The z axis itself is **not** rotated: the IMU reads a clean 1.00 g almost entirely
on +z (0.997, 1.012, 1.015, 1.005) and the dense plane's tilt is 0.36°, so the
world frame is level and gravity-aligned. There is no gross coordinate-frame or
gravity-sign error.

But the map implies the sensor origin sits ~6 cm above a surface, with a flat
plane 2.0 m above it. Two readings fit that:

1. **Sensor is low** — lying on the floor / a low platform of a ~2.06 m room. Then
   the 2.0 m plane is the ceiling, the floor is the grazing 401-point plane, and
   the DEM offset is a *scene sampling* problem: the DEM must not be built from a
   cloud where the floor is visible in only 13 % of cells.
2. **Sensor is ~2 m up** (pole/head height) and the plane at +2.0 m is the floor —
   which would mean the map z axis is inverted relative to gravity, contradicting
   the IMU reading, and would point at a FAST-LIO2 frame/sign problem.

Only physical mounting facts can separate these, so this is the one open item:
**height above the ground, tilt, and whether it is upright or tilted down**.

## F. Other checks (no action needed)

- **Exporter limits are not the problem.** `max_voxels` 2 000 000, actual 8 986
  voxels (0.45 %); `max_points` 6 000 000, `dropped_points: 0`. Not raised.
- **Performance is fine.** 10 Hz in, ~20 k points/frame, PDAL classify 0.20 s for
  ~9 k points, 4 batches in 5 min, WebSocket streaming at 9.9 fps. The DEM's low
  batch count is throughput of *input*, not CPU: the map only ever held 9 k
  points because the sensor was nearly stationary (trajectory 3.21 m).
- **DEM never reaches `ready` when ground is empty**, so `status` stays
  `"processing"` — no separate state for "processing but producing nothing".

## G. Changes made

**None.** The repository is untouched; only `/tmp/map.pcd` and
`/home/rajesh/lidar_dem/dem_meta.json` were produced by the run.

Authorised and ready to apply, in this order:

1. `process_tile()`: classify the tile's own batch together with the halo
   (section C). Verified offline to turn 0 ground points into 408 for one tile.
2. `DemGrid.update()`: counted running mean with outlier rejection (section D).
3. Unit test that fails on the current `process_tile()` — neighbour pending points
   must not displace the queued batch.
4. PDAL error surfacing (`_pdal_mask` already records `last_error` /
   `pdal_failures`; expose them in the exported metadata and the `/dem` block).
5. Extra status metrics: points received vs dropped, last batch size, ground
   ratio, batches with zero ground, per-tile lag.

Not authorised, so only reported: SMRF parameters / a height band, a DEM ROI, and
any change to the FAST-LIO2 frame.

## H. Remaining issues and next steps

1. **Answer the mounting question** (height, tilt) — it decides whether section E
   is a scene-coverage problem or a frame problem. Everything else is already
   actionable.
2. Apply fixes 1–3, re-run live, and check `dem_meta.json`: `ground_points > 0`,
   `width/height > 0`, and `min/max_elevation` near the floor height rather than
   ±2 m.
3. If the ceiling is still selected after the fixes, the fix belongs in the input
   (a height band or ROI relative to the map origin), not in PDAL.
4. Re-test with some movement: at 3.2 m of trajectory the map holds only 9 k
   points, which is too sparse for a 20 m tile and 1 m SMRF cells.
