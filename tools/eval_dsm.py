#!/usr/bin/env python3
"""Offline DSM evaluation with the corrected acceptance metrics.

Runs the real ``webapp/dem_service.py`` stages over a saved global map
(``.pcd``) and scores the resulting surface against the walked trajectory and
a fitted ground plane.  Nothing here writes to the dashboard.

Primary acceptance metrics (2026-12-09 review):

  1. ground-plane violation  - % of valid DSM cells more than 1 m **below** the
     fitted ground plane.  Target: < 0.5 %.  This replaces the old
     "5x5 neighbourhood median" pit ratio as the ghost detector: walls, kerbs
     and vehicles legitimately differ from their neighbours, while a ghost
     surface floats below the ground plane it should sit on.
  2. trajectory height       - DSM elevation minus the trajectory elevation for
     cells within 1 m of the path.  A hand-held sensor walks ~1.1-1.5 m above
     the ground, so the median difference is expected near -1.1 .. -1.5 m.
     The ground level is estimated from the data (the peak of the near-path
     delta histogram inside a plausible sensor-height window) instead of a
     hardcoded "2 m above the path" canopy cut, and the acceptance value is the
     P90 of the signed offset from that ground level plus the P90 of its
     absolute value.  Canopy cells are reported separately.
  3. ghost field             - cells farther than the *corridor's real
     admission bound* from the walked path.  The DSM corridor is a 5 m grid
     lookup, so it keeps a superset of the radius: a 30 m corridor admits real
     surface out to ~radius + cell*sqrt(2) (~37 m).  Comparing an exact 30 m
     distance against that filter made every admitted outer-ring cell look
     like a ghost (1,413 "far" cells on recording_204159 that all sat at
     30.0-36.9 m).  The primary count therefore uses the corridor bound, the
     exact-30 m count is still reported for comparison, and
     ``cells_beyond_corridor_bound`` is the real assertion (it must be 0).

Supplementary diagnostics (reported, not pass/fail): pit/spike ratios, coverage,
per-stage timing, memory.

Also reproduces the pre-fix configuration (``--legacy``: two-batch minimum,
3 m upward jump gate, "median of estimate/previous/new") so the old and new
settings can be compared on the same map.

Usage:
    python3 tools/eval_dsm.py MAP.pcd --trajectory traj.csv --out DIR
    python3 tools/eval_dsm.py MAP.pcd --trajectory traj.csv --legacy \
        --min-cell-hits 2 --max-jump 3.0 --out DIR --label config_a

The default plane is the one fitted for ``recording_204159``
(``~/lidar_dem_diagnostics/loop1``); pass ``--plane-normal``/``--plane-point``
for another dataset.
"""

import argparse
import json
import os
import struct
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "webapp"))
import dem_service  # noqa: E402

# Ground plane fitted on recording_204159 (see claude_answers.md section 12).
DEFAULT_PLANE_NORMAL = (0.0283, 0.0009, 0.9996)
DEFAULT_PLANE_POINT = (16.117, -7.706, -1.1215)

PCD_TYPES = {"F": "f", "I": "i", "U": "u"}


# ---------------------------------------------------------------------------
# I/O
# ---------------------------------------------------------------------------
def read_pcd(path):
    """Read a PCD (binary or ascii) with at least x,y,z.  Returns (N,3)."""
    with open(path, "rb") as handle:
        header = {}
        while True:
            line = handle.readline()
            if not line:
                raise RuntimeError("unexpected EOF in PCD header: %s" % path)
            text = line.decode("ascii", "replace").strip()
            if not text or text.startswith("#"):
                continue
            key, _, value = text.partition(" ")
            header[key.upper()] = value.strip()
            if key.upper() == "DATA":
                break
        fields = header["FIELDS"].split()
        sizes = [int(v) for v in header["SIZE"].split()]
        types = header["TYPE"].split()
        counts = [int(v) for v in header.get("COUNT", " ".join(
            ["1"] * len(fields))).split()]
        points = int(header["POINTS"])
        data = header["DATA"]
        names = []
        formats = []
        offsets = []
        offset = 0
        for name, size, kind, count in zip(fields, sizes, types, counts):
            names.append(name)
            formats.append("%s%d" % (PCD_TYPES[kind], size))
            offsets.append(offset)
            offset += size * count
        dtype = np.dtype({"names": names, "formats": formats,
                          "offsets": offsets, "itemsize": offset})
        missing = [n for n in ("x", "y", "z") if n not in dtype.names]
        if missing:
            raise RuntimeError("PCD %s has no %s field" % (path, missing))
        if data == "binary":
            raw = handle.read()
            cloud = np.frombuffer(raw, dtype=dtype, count=points)
        elif data == "ascii":
            rows = []
            for line in handle:
                values = line.split()
                if len(values) >= 3:
                    rows.append((float(values[0]), float(values[1]),
                                 float(values[2])))
            cloud = np.asarray(rows, dtype=np.float64)
        else:
            raise RuntimeError("unsupported PCD DATA mode: %s" % data)
    xyz = np.column_stack((cloud["x"], cloud["y"], cloud["z"]))
    return np.ascontiguousarray(xyz, dtype=np.float64)


def load_trajectory(path, fmt="auto"):
    """Read an x,y,z trajectory from CSV or a FAST-LIO2 ``mat_pre.txt``."""
    rows = []
    with open(path, "r") as handle:
        for line in handle:
            text = line.strip()
            if not text or text.startswith("#"):
                continue
            parts = text.replace(",", " ").split()
            try:
                rows.append([float(v) for v in parts])
            except ValueError:
                continue          # header line
    if not rows:
        raise RuntimeError("no numeric rows in trajectory file: %s" % path)
    width = min(len(row) for row in rows)
    data = np.asarray([row[:width] for row in rows], dtype=np.float64)
    if fmt == "auto":
        fmt = "matpre" if width >= 24 else "xyz"
    if fmt == "matpre":
        # time, euler(3), position(3), ...
        return data[:, 4:7]
    return data[:, 0:3]


# ---------------------------------------------------------------------------
# Pre-fix aggregation, reproduced for the A/B comparison only
# ---------------------------------------------------------------------------
class LegacyAggregator(object):
    """The pre-2026-12-09 DemGrid.aggregate, ported verbatim to a dict.

    Two independent batches before a cell is published, a 3 m jump gate that
    also blocked legitimate upward changes, and a "median" built from the
    current estimate, the last accepted value and the new one.
    """

    def __init__(self, resolution, min_hits=2, max_jump=3.0):
        self.resolution = float(resolution)
        self.min_hits = int(min_hits)
        self.max_jump = float(max_jump)
        self.cells = {}          # (ix, iy) -> [estimate, previous, hits, batch]
        self.outliers = 0

    def aggregate(self, xs, ys, elevation, batch_id):
        ix = np.floor(np.asarray(xs) / self.resolution).astype(np.int64)
        iy = np.floor(np.asarray(ys) / self.resolution).astype(np.int64)
        for cx, cy, z in zip(ix.tolist(), iy.tolist(),
                             np.asarray(elevation).tolist()):
            key = (cx, cy)
            state = self.cells.get(key)
            if state is None:
                self.cells[key] = [z, z, 1, batch_id]
                continue
            estimate, previous, hits, last_batch = state
            if last_batch == batch_id:
                continue
            median = float(np.median([estimate, previous, z]))
            if hits >= self.min_hits and abs(z - estimate) > self.max_jump:
                self.outliers += 1
                state[3] = batch_id
                continue
            state[0] = median
            state[1] = z
            state[2] = hits + 1
            state[3] = batch_id

    def raster(self):
        if not self.cells:
            return np.zeros((0, 0), np.float32), np.zeros((0, 0), bool), (0, 0)
        keys = np.asarray(list(self.cells.keys()), dtype=np.int64)
        values = np.asarray([v[0] for v in self.cells.values()],
                            dtype=np.float32)
        hits = np.asarray([v[2] for v in self.cells.values()], dtype=np.int32)
        ix = keys[:, 0] - keys[:, 0].min()
        iy = keys[:, 1] - keys[:, 1].min()
        height = int(iy.max()) + 1
        width = int(ix.max()) + 1
        raster = np.full((height, width), np.nan, dtype=np.float32)
        valid = np.zeros((height, width), dtype=bool)
        raster[iy, ix] = values
        valid[iy, ix] = hits >= self.min_hits
        origin = (float(keys[:, 0].min()) * self.resolution,
                  float(keys[:, 1].min()) * self.resolution)
        return raster, valid, origin


# ---------------------------------------------------------------------------
# Staged pipeline (same calls as DemService.flush, with per-stage timing)
# ---------------------------------------------------------------------------
class StageTimers(object):
    def __init__(self):
        self.samples = {}

    def wrap(self, name, function):
        def timed(*args, **kwargs):
            started = time.time()
            try:
                return function(*args, **kwargs)
            finally:
                self.samples.setdefault(name, []).append(
                    (time.time() - started) * 1000.0)
        return timed

    def summary(self):
        out = {}
        for name, values in self.samples.items():
            ordered = np.sort(np.asarray(values, dtype=np.float64))
            out[name] = {"median": float(np.median(ordered)),
                         "p95": float(ordered[int(0.95 * (ordered.size - 1))])}
        return out


def run_pipeline(points, args, trajectory, legacy=False):
    timers = StageTimers()
    corridor = dem_service.TrajectoryCorridor(args.corridor_radius,
                                             args.corridor_cell)
    corridor.add(trajectory)
    if legacy:
        grid = LegacyAggregator(args.resolution, args.min_cell_hits,
                                args.max_jump)
    else:
        grid = dem_service.DemGrid(args.resolution, 0.0, 0.0,
                                   min_hits=args.min_cell_hits,
                                   max_jump=args.max_jump)
    contains = timers.wrap("corridor", corridor.contains)
    noise = timers.wrap("noise", dem_service.voxel_neighbour_mask)
    elevation = timers.wrap("elev", dem_service.robust_cell_elevation)
    aggregate = timers.wrap("aggregate", grid.aggregate)
    pits = (None if legacy else timers.wrap("pits", grid.pit_spike_report))

    # The live service receives ~20k-point batches and runs corridor -> noise
    # -> elevation -> aggregation -> pits on each one, so the offline pass does
    # exactly the same thing per batch.  Doing the corridor/noise pass over the
    # whole cloud at once made those timings incomparable with the live worker
    # (one 1.4 s call instead of ~100 x 15 ms) and changed the set of cells a
    # batch could contain.
    batch_points = args.batch_points
    batch_times = []
    pit_masked = 0
    raw_cell_keys = []
    noise_cell_keys = []
    corridor_points = 0
    for batch_id, start in enumerate(range(0, points.shape[0], batch_points),
                                      start=1):
        batch = points[start:start + batch_points]
        began = time.time()
        keep = contains(batch[:, 0], batch[:, 1])
        batch = batch[keep]
        corridor_points += int(batch.shape[0])
        if batch.shape[0]:
            raw_cell_keys.append(_cell_keys(batch, args.resolution))
            batch = batch[noise(batch, args.voxel, args.min_neighbors)]
            if batch.shape[0]:
                noise_cell_keys.append(_cell_keys(batch, args.resolution))
                cx, cy, cz = elevation(batch, args.resolution, 0.0, 0.0,
                                       rank=args.cell_rank)
                bbox = aggregate(cx, cy, cz, batch_id)
                if pits is not None and bbox is not None:
                    report = pits(bbox)
                    if report:
                        pit_masked += report["masked"]
        batch_times.append((time.time() - began) * 1000.0)

    raw_cells = _count_cells(raw_cell_keys)
    noise_cells = _count_cells(noise_cell_keys)

    if legacy:
        values, valid, origin = grid.raster()
    else:
        values = grid.values
        valid = grid.valid_mask()
        origin = (grid.origin_x, grid.origin_y)
    stats = timers.summary()
    batch_times = np.sort(np.asarray(batch_times, dtype=np.float64))
    stats["batch"] = {"median": float(np.median(batch_times)),
                      "p95": float(batch_times[int(0.95 * (batch_times.size - 1))])}
    memory = _grid_memory(grid, legacy)
    return {
        "values": values,
        "valid": valid,
        "origin": origin,
        "resolution": args.resolution,
        "stages": stats,
        "raw_cells": int(raw_cells),
        "noise_cells": int(noise_cells),
        "published_cells": int(valid.sum()),
        "pit_masked": int(pit_masked),
        "memory_bytes": memory,
        "outliers": int(getattr(grid, "outliers", 0)),
        "batches": int(len(batch_times)),
        "corridor_points": int(corridor_points),
        "points": int(points.shape[0]),
    }


def _cell_keys(points, resolution):
    """Unique (ix, iy) cell indices; N x 2 so ``np.unique(axis=0)`` works."""
    if points.shape[0] == 0:
        return np.zeros((0, 2), dtype=np.int64)
    ix = np.floor(points[:, 0] / resolution).astype(np.int64)
    iy = np.floor(points[:, 1] / resolution).astype(np.int64)
    return np.column_stack((ix, iy))


def _count_cells(chunks):
    """Number of distinct (ix, iy) cells across per-batch key arrays."""
    if not chunks:
        return 0
    keys = np.concatenate(chunks, axis=0)
    return int(np.unique(keys, axis=0).shape[0])


def _grid_memory(grid, legacy):
    if legacy:
        return int(len(grid.cells) * (3 * 8 + 4 + 8))
    total = 0
    for name in ("values", "hits", "history", "last_batch"):
        array = getattr(grid, name, None)
        if array is not None:
            total += int(array.nbytes)
    return total


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------
def cell_centres(valid, origin, resolution):
    iy, ix = np.nonzero(valid)
    x = origin[0] + (ix + 0.5) * resolution
    y = origin[1] + (iy + 0.5) * resolution
    return ix, iy, x, y


def plane_violation(x, y, z, normal, point):
    n = np.asarray(normal, dtype=np.float64)
    n = n / np.linalg.norm(n)
    signed = (x - point[0]) * n[0] + (y - point[1]) * n[1] + \
        (z - point[2]) * n[2]
    below = signed < -1.0
    return signed, below


def nearest_trajectory_index(traj_xy, pts_xy, chunk=32):
    """Brute-force nearest trajectory point for each x/y (no scipy needed)."""
    count = pts_xy.shape[0]
    distance = np.empty(count, dtype=np.float64)
    index = np.empty(count, dtype=np.int64)
    for start in range(0, count, chunk):
        block = pts_xy[start:start + chunk]
        diff = block[:, None, :] - traj_xy[None, :, :]
        squared = np.einsum("ijk,ijk->ij", diff, diff)
        best = squared.argmin(axis=1)
        distance[start:start + block.shape[0]] = np.sqrt(
            squared[np.arange(block.shape[0]), best])
        index[start:start + block.shape[0]] = best
    return distance, index


def _ground_level(delta, height_min=0.2, height_max=3.0, bin_width=0.05):
    """Estimate the ground elevation relative to the walked path.

    The ground is the *lowest widespread* surface under a sensor that is held
    or worn at ``height_min .. height_max`` above it.  Instead of a low
    percentile (which breaks when canopy dominates the sample) or a fitted
    plane (which needs a flat site), take the peak of the near-path delta
    histogram inside that window: canopy sits above the sensor and is excluded
    by construction, deep ghosts fall outside the window, and the answer is
    stable on a handful of cells.

    Returns ``(ground_delta, cells_in_window)``; ``ground_delta`` is None when
    nothing falls inside the window (wrong rig height, or no ground-like
    surface at all near the path).
    """
    if delta.size == 0:
        return None, 0
    low, high = -float(height_max), -float(height_min)
    window = delta[(delta >= low) & (delta <= high)]
    if window.size == 0:
        return None, 0
    edges = np.arange(low, high + bin_width, bin_width)
    if edges.size < 2:
        return float(np.median(window)), int(window.size)
    counts, edges = np.histogram(window, bins=edges)
    peak = int(np.argmax(counts))
    centre = 0.5 * (edges[peak] + edges[peak + 1])
    local = window[np.abs(window - centre) <= 2.0 * bin_width]
    return float(np.median(local if local.size else window)), int(window.size)


def fit_trajectory_plane(trajectory, min_poses=20, max_rms=0.25,
                         allow_collinear=False):
    """Least-squares reference plane ``z = a*x + b*y + c`` through the path.

    The trajectory is the only independent vertical reference on this dataset
    (there is no survey or GNSS), so a plane is fitted to the walked path
    itself.  That is only defensible when the path really is close to planar:
    a stair walk or a multi-floor recording is not.  ``max_rms`` (metres of
    vertical scatter about the fit) is the gate.

    Returns ``(plane, reason)``; ``plane`` is None when the fit is not usable.
    """
    if trajectory.shape[0] < min_poses:
        return None, "too_few_poses (%d < %d)" % (trajectory.shape[0], min_poses)
    xy = trajectory[:, :2]
    z = trajectory[:, 2]
    design = np.column_stack((xy[:, 0], xy[:, 1], np.ones_like(z)))
    try:
        coef, _residuals, rank, _sv = np.linalg.lstsq(design, z, rcond=None)
    except np.linalg.LinAlgError:
        return None, "plane fit failed (singular)"
    if rank < 3 and not allow_collinear:
        # A collinear path (walking one straight line) does not define a plane:
        # rotation about that line is unconstrained, so the vertical reference
        # away from the line is arbitrary.  Report it instead of extrapolating.
        return None, ("plane fit failed (rank %d): the walked path does not "
                      "span two horizontal directions, so a plane through it "
                      "is not determined (allow_collinear=True accepts the "
                      "minimum-norm fit for a straight walk)" % rank)
    residual = z - design.dot(coef)
    rms = float(np.sqrt(np.mean(residual ** 2)))
    if rms > max_rms:
        return None, ("trajectory is not planar: vertical RMS %.2f m > %.2f m "
                      "about the least-squares plane" % (rms, max_rms))
    # Slope magnitude -> tilt in degrees from horizontal.
    slope = float(np.hypot(coef[0], coef[1]))
    return {
        "coefficients": [float(v) for v in coef],
        "rms_m": rms,
        "max_abs_residual_m": float(np.abs(residual).max()),
        "slope": slope,
        "tilt_deg": float(np.degrees(np.arctan(slope))),
        "poses": int(trajectory.shape[0]),
        "z_range_m": [float(z.min()), float(z.max())],
    }, None


def plane_elevation(plane, x, y):
    a, b, c = plane["coefficients"]
    return a * np.asarray(x, dtype=np.float64) + \
        b * np.asarray(y, dtype=np.float64) + c


def reference_plane_stats(x, y, z, trajectory, plane, distance=None,
                          index=None, radius=1.0, band=0.3,
                          nodata_within_radius=None):
    """Non-circular near-path consistency metric against a reference plane.

    Every valid DSM cell within ``radius`` of the walked path is used: nothing
    is dropped by elevation, so the sample cannot be narrowed onto the answer
    (the historical ``ground_like_p90`` selected cells within +/-0.5 m of the
    ground level *before* measuring their spread, which is circular).

    ``residual = DSM_elevation - reference_plane_elevation`` and the cells are
    split into Below (< -band), Within (|residual| <= band) and Above
    (> band).  Above is legitimate (vegetation, canopy, walls, vehicles) and is
    reported, never counted as error.

    There is no independent sensor-height calibration for this rig, so this is
    **trajectory-relative surface consistency**, not absolute terrain accuracy,
    and the returned dict says so.
    """
    if plane is None or x.size == 0 or trajectory.shape[0] == 0:
        return None
    if distance is None or index is None:
        distance, index = nearest_trajectory_index(
            trajectory[:, :2], np.column_stack((x, y)))
    near = distance <= radius
    if not near.any():
        return None
    residual = z[near] - plane_elevation(plane, x[near], y[near])
    band = float(band)
    below_mask = residual < -band
    above_mask = residual > band
    within_mask = ~(below_mask | above_mask)
    within = residual[within_mask]
    total = int(residual.size)

    def pct(mask):
        return 100.0 * float(mask.sum()) / total if total else None

    if within.size:
        median = float(np.median(within))
        abs_dev = np.abs(within - median)
        abs_dev_p90 = float(np.percentile(abs_dev, 90))
        p1 = float(np.percentile(within, 1))
        p99 = float(np.percentile(within, 99))
    else:
        median = abs_dev_p90 = p1 = p99 = None

    below_pct = pct(below_mask)
    excluded = {
        "nodata_cells_within_radius": (int(nodata_within_radius)
                                       if nodata_within_radius is not None
                                       else None),
        "reasons": {
            "nodata_within_radius": ("grid cell inside the radius has no "
                                     "published DSM value (no observation, "
                                     "noise-filtered or unconfirmed)"),
            "elevation_filter": "none - no cell is dropped by elevation",
        },
    }
    return {
        "reference": "trajectory_plane",
        "claim": "trajectory-relative surface consistency",
        "absolute_accuracy": False,
        "absolute_accuracy_note": (
            "no independent sensor-height calibration or survey reference "
            "exists for this dataset, so this is consistency of the DSM with "
            "a plane fitted to the walked path, not absolute terrain "
            "accuracy"),
        "plane": plane,
        "radius_m": float(radius),
        "band_m": band,
        "sample_cells": total,
        "excluded": excluded,
        "below": {"threshold_m": -band, "cells": int(below_mask.sum()),
                  "pct": below_pct},
        "within": {"cells": int(within.size), "pct": pct(within_mask),
                   "median_residual_m": median,
                   "abs_dev_p90_m": abs_dev_p90,
                   "p1_m": p1, "p99_m": p99,
                   "p1_p99_spread_m": (None if p1 is None else p99 - p1)},
        "above": {"threshold_m": band, "cells": int(above_mask.sum()),
                  "pct": pct(above_mask)},
        "targets": {
            "below_pct_max": 1.0,
            "within_abs_dev_p90_m_max": 0.15,
            "below_pass": (None if below_pct is None else below_pct < 1.0),
            "within_pass": (None if abs_dev_p90 is None
                            else abs_dev_p90 <= 0.15),
            "note": "engineering acceptance targets, not proof of absolute "
                    "terrain accuracy; report only with a defensible "
                    "reference plane and a sufficient sample count",
        },
        "note": ("Above is not an error: canopy, vegetation, walls and "
                 "vehicles legitimately sit above the path plane.  Below "
                 "is the potential missing/underestimated-surface signal."),
    }


def trajectory_stats(x, y, z, trajectory, radius=1.0, distance=None,
                     index=None, ground_band=0.5, ground_height=None):
    """DSM-minus-trajectory statistics for cells within ``radius`` of the path.

    ``delta_median`` includes canopy/roof cells and is therefore *not* the
    headline number on a tree-lined walk.  The acceptance metric is
    ``ground_like_p90``: the 90th percentile of the signed offset from the
    estimated ground level, over cells that are neither canopy nor ghosts.
    ``ground_like_abs_p90`` is the strict version (absolute offset).

    ``distance`` and ``index`` may be supplied when the caller already ran
    ``nearest_trajectory_index`` over every valid cell.
    """
    if trajectory.shape[0] == 0 or x.size == 0:
        return None
    if distance is None or index is None:
        distance, index = nearest_trajectory_index(
            trajectory[:, :2], np.column_stack((x, y)))
    near = distance <= radius
    if not near.any():
        return None
    delta = z[near] - trajectory[index[near], 2]
    if ground_height is None:
        ground_delta, in_window = _ground_level(delta)
    else:
        ground_delta, in_window = -abs(float(ground_height)), int(delta.size)
    height = None if ground_delta is None else -float(ground_delta)
    # Offset from the estimated ground: 0 = ground, + = above it.
    offset = None if ground_delta is None else delta - ground_delta
    # Canopy keeps its historical, physical definition (more than 2 m above the
    # walked path) so old reports stay comparable; ground-like is the surface
    # within the band around the estimated ground level, which excludes the
    # canopy, low vegetation/walls above it and ghosts below it.
    canopy_mask = delta > 2.0
    if offset is None:
        ground_like_mask = delta <= 2.0    # fallback, documented as degraded
        above_mask = np.zeros(delta.shape, dtype=bool)
        below_mask = above_mask
        g_median = g_p90 = g_abs_p90 = None
    else:
        ground_like_mask = np.abs(offset) <= ground_band
        above_mask = offset > ground_band
        below_mask = offset < -ground_band
        live = offset[ground_like_mask]
        g_median = (float(np.median(live)) if live.size else None)
        g_p90 = (float(np.percentile(live, 90)) if live.size else None)
        g_abs_p90 = (float(np.percentile(np.abs(live), 90))
                     if live.size else None)
    ground_like = delta[ground_like_mask]
    legacy_p90 = (float(np.percentile(delta[delta <= 2.0], 90))
                  if (delta <= 2.0).any() else None)
    return {
        "cells": int(near.sum()),
        "distance_max_m": float(distance[near].max()),
        # Kept for compatibility; canopy-dominated, not the acceptance metric.
        "delta_median": float(np.median(delta)),
        "delta_p90": float(np.percentile(delta, 90)),
        "delta_p10": float(np.percentile(delta, 10)),
        "delta_min": float(delta.min()),
        "delta_max": float(delta.max()),
        "canopy_cells": int(canopy_mask.sum()),
        "above_band_cells": int(above_mask.sum()),
        "below_ground_cells": int(below_mask.sum()),
        "ground_like_cells": int(ground_like.size),
        "ground_like_median": (float(np.median(ground_like))
                               if ground_like.size else None),
        # New, meaningful surface-quality numbers (see the docstring).
        "ground_height_m": height,
        "ground_window_cells": int(in_window),
        "ground_band_m": float(ground_band),
        "ground_like_p90": g_p90,
        "ground_like_abs_p90": g_abs_p90,
        "ground_like_offset_median": g_median,
        # The pre-2026-12-10 definition (canopy cut at +2 m, raw delta).
        "ground_like_p90_legacy": legacy_p90,
        "primary_delta_median": (float(np.median(ground_like))
                                 if ground_like.size else None),
        "primary_delta_p90": g_p90,
        "note": ("PRIMARY values are ground_like_p90 (signed offset from the "
                 "estimated ground level) and ground_like_abs_p90. ground "
                 "level = peak of the near-path delta histogram inside the "
                 "plausible sensor-height window; canopy and ghosts are "
                 "excluded by |offset| <= ground_band. delta_median and "
                 "ground_like_p90_legacy are the old canopy-inclusive / "
                 "+2 m-cut numbers, kept for comparison only."),
    }


def evaluate(result, trajectory, args):
    values = result["values"]
    valid = result["valid"]
    ix, iy, x, y = cell_centres(valid, result["origin"],
                                 result["resolution"])
    z = values[iy, ix]
    signed, below = plane_violation(
        x, y, z, args.plane_normal, args.plane_point)
    valid_count = int(z.size)
    plane_pct = float(below.sum()) * 100.0 / valid_count if valid_count else None
    ghosts = int((x > args.ghost_x).sum())
    if trajectory.shape[0] and x.size:
        distance, index = nearest_trajectory_index(
            trajectory[:, :2], np.column_stack((x, y)))
    else:
        distance = index = None
    # The DSM corridor keeps whole lookup cells, so its admission boundary is
    # radius + cell*sqrt(2), not the radius itself.  Use that bound for the
    # primary ghost count; scoring the exact radius against a coarse cell
    # filter labels every legitimate outer-ring cell a ghost.
    corridor_radius = float(getattr(args, "corridor_radius", 0.0) or 0.0)
    corridor_cell = float(getattr(args, "corridor_cell", 0.0) or 0.0)
    requested = getattr(args, "ghost_distance", "auto")
    if isinstance(requested, str) and requested == "auto":
        if corridor_radius > 0 and distance is not None:
            ghost_distance = corridor_radius + corridor_cell * np.sqrt(2.0)
            ghost_basis = "corridor_bound"
        else:
            ghost_distance = 30.0
            ghost_basis = "default_distance"
    else:
        ghost_distance = float(requested)
        ghost_basis = "explicit"
    if distance is not None:
        far = distance > ghost_distance
        beyond_bound = (distance > corridor_radius + corridor_cell * np.sqrt(2.0)
                        if corridor_radius > 0 else np.zeros(distance.shape, bool))
    else:
        far = np.zeros(x.shape[0], dtype=bool)
        beyond_bound = far
    traj_stats = trajectory_stats(
        x, y, z, trajectory, args.traj_radius, distance=distance, index=index,
        ground_band=float(getattr(args, "ground_band", 0.5)),
        ground_height=getattr(args, "ground_height", None))

    # Reference-plane consistency: plane fitted to the walked path, every valid
    # cell within the radius scored.  Nothing is filtered by elevation.
    if trajectory.shape[0]:
        plane, plane_reason = fit_trajectory_plane(
            trajectory, max_rms=float(getattr(args, "plane_max_rms", 0.25)))
    else:
        plane, plane_reason = None, "no trajectory"
    nodata_within = None
    if plane is not None and trajectory.shape[0]:
        _nix, _niy, nx, ny = cell_centres(~valid, result["origin"],
                                          result["resolution"])
        if nx.size:
            ndistance, _ = nearest_trajectory_index(
                trajectory[:, :2], np.column_stack((nx, ny)))
            nodata_within = int((ndistance <= args.traj_radius).sum())
    plane_stats = reference_plane_stats(
        x, y, z, trajectory, plane, distance=distance, index=index,
        radius=args.traj_radius,
        band=float(getattr(args, "residual_band", 0.3)),
        nodata_within_radius=nodata_within)
    if plane_stats is None:
        plane_stats = {"reference": "trajectory_plane", "available": False,
                       "reason": plane_reason or "no near-path cells"}
    far_cells = int(far.sum())
    metrics = {
        "valid_cells": valid_count,
        "raw_cells": result["raw_cells"],
        "noise_cells": result["noise_cells"],
        "published_pct_raw": (100.0 * valid_count / result["raw_cells"]
                              if result["raw_cells"] else None),
        "published_pct_noise": (100.0 * valid_count / result["noise_cells"]
                                if result["noise_cells"] else None),
        "plane": {
            "normal": list(args.plane_normal),
            "point": list(args.plane_point),
            "below_1m_cells": int(below.sum()),
            "below_1m_pct": plane_pct,
            "median_offset_m": float(np.median(signed)) if signed.size else None,
            "p01_offset_m": float(np.percentile(signed, 1)) if signed.size else None,
            "p99_offset_m": float(np.percentile(signed, 99)) if signed.size else None,
        },
        "trajectory": traj_stats,
        # Primary 2026-12-10 review metric: non-circular near-path surface
        # consistency against a plane fitted to the walked path.
        "reference_plane": plane_stats,
        # Kept for historical comparison with the 2026-12-09 report.
        "ghost_cells_x_gt": {
            "x": args.ghost_x,
            "cells": ghosts,
            "pct_of_valid": (100.0 * ghosts / valid_count
                             if valid_count else None),
        },
        # Cells farther than the corridor's real admission bound.  Independent
        # of map extent / coverage growth.
        "ghost_cells_far": {
            "distance_m": ghost_distance,
            "basis": ghost_basis,
            "corridor_bound_m": (corridor_radius + corridor_cell * np.sqrt(2.0)
                                 if corridor_radius > 0 else None),
            "cells": far_cells,
            "pct_of_valid": (100.0 * far_cells / valid_count
                             if valid_count else None),
            "max_distance_m": (float(distance.max())
                               if distance is not None and distance.size else None),
        },
        # The real assertion: no published cell may sit outside the bound the
        # corridor is supposed to guarantee (always 0 when the corridor ran).
        "cells_beyond_corridor_bound": int(beyond_bound.sum()),
        "ghost_cells": far_cells,
        "ghost_cells_pct": (100.0 * far_cells / valid_count
                            if valid_count else None),
        "elevation": {
            "min": float(np.nanmin(z)) if z.size else None,
            "max": float(np.nanmax(z)) if z.size else None,
        },
        "primary": {
            "plane_below_1m_pct": plane_pct,
            "reference_plane_below_pct": (
                plane_stats.get("below", {}).get("pct")
                if plane_stats.get("sample_cells") else None),
            "reference_plane_within_abs_dev_p90_m": (
                plane_stats.get("within", {}).get("abs_dev_p90_m")
                if plane_stats.get("sample_cells") else None),
            "reference_plane_sample_cells": plane_stats.get("sample_cells"),
            "trajectory_ground_like_median": (
                traj_stats["ground_like_median"] if traj_stats else None),
            "trajectory_ground_like_p90": (
                traj_stats["ground_like_p90"] if traj_stats else None),
            "trajectory_ground_like_abs_p90": (
                traj_stats["ground_like_abs_p90"] if traj_stats else None),
            "ground_height_m": (
                traj_stats["ground_height_m"] if traj_stats else None),
            "ghost_cells_far": far_cells,
            "ghost_pct_far": (100.0 * far_cells / valid_count
                              if valid_count else None),
            "cells_beyond_corridor_bound": int(beyond_bound.sum()),
        },
        "supplementary": {
            "pit_ratio_pct": result.get("pit_ratio_pct"),
            "spike_ratio_pct": result.get("spike_ratio_pct"),
            "pit_masked": result["pit_masked"],
            "outliers_rejected": result["outliers"],
            "corridor_points": result["corridor_points"],
            "points": result["points"],
            "batches": result["batches"],
        },
        "timing_ms": result["stages"],
        "memory_mb": result["memory_bytes"] / 1048576.0,
    }
    return metrics, (x, y, z, signed, below)


# ---------------------------------------------------------------------------
# Plots
# ---------------------------------------------------------------------------
def write_plots(metrics_arrays, trajectory, result, args, outdir, label):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:      # pragma: no cover - optional dependency
        sys.stderr.write("[eval_dsm] plots skipped: %s\n" % exc)
        return []
    x, y, z, signed, below = metrics_arrays[:5]
    written = []
    values = result["values"]
    valid = result["valid"]
    extent = (result["origin"][0],
              result["origin"][0] + valid.shape[1] * result["resolution"],
              result["origin"][1],
              result["origin"][1] + valid.shape[0] * result["resolution"])
    raster = np.where(valid, values, np.nan)

    figure, axis = plt.subplots(figsize=(9, 8))
    image = axis.imshow(raster, origin="lower", extent=extent,
                        cmap="viridis", interpolation="nearest")
    axis.plot(trajectory[:, 0], trajectory[:, 1], color="red", linewidth=0.8,
              label="trajectory")
    axis.set_title("DSM top view with trajectory (%s)" % label)
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.set_aspect("equal")
    axis.legend(loc="upper right", fontsize=8)
    figure.colorbar(image, ax=axis, label="elevation [m]")
    path = os.path.join(outdir, "dsm_top_view_%s.png" % label)
    figure.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(figure)
    written.append(path)

    figure = plt.figure(figsize=(10, 8))
    axis = figure.add_subplot(111, projection="3d")
    step = max(1, x.size // 60000)
    axis.scatter(x[::step], y[::step], z[::step], c=z[::step], s=0.6,
                 cmap="viridis")
    axis.plot(trajectory[:, 0], trajectory[:, 1], trajectory[:, 2],
              color="red", linewidth=1.0)
    axis.set_title("DSM 3D surface (%s)" % label)
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.set_zlabel("z [m]")
    path = os.path.join(outdir, "dsm_3d_%s.png" % label)
    figure.savefig(path, dpi=100, bbox_inches="tight")
    plt.close(figure)
    written.append(path)

    figure, axis = plt.subplots(figsize=(9, 8))
    scatter = axis.scatter(x, y, c=signed, s=4, cmap="coolwarm",
                           vmin=-1.0, vmax=1.0)
    axis.scatter(x[below], y[below], facecolors="none", edgecolors="black",
                 s=18, label="%d cells >1 m below plane" % int(below.sum()))
    axis.plot(trajectory[:, 0], trajectory[:, 1], color="green", linewidth=0.8)
    axis.set_title("Ground-plane offset (%s)" % label)
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.set_aspect("equal")
    axis.legend(loc="upper right", fontsize=8)
    figure.colorbar(scatter, ax=axis, label="signed distance to plane [m]")
    path = os.path.join(outdir, "plane_offset_%s.png" % label)
    figure.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(figure)
    written.append(path)

    trajectory_stats = metrics_arrays[5] if len(metrics_arrays) > 5 else None
    if trajectory_stats is not None and trajectory_stats.get("delta") is not None:
        figure, axis = plt.subplots(figsize=(8, 5))
        axis.hist(trajectory_stats["delta"], bins=80, color="#4477aa")
        axis.axvline(trajectory_stats["median"], color="red",
                     label="median %.2f m" % trajectory_stats["median"])
        axis.set_title("DSM minus trajectory elevation, cells within %g m"
                       % args.traj_radius)
        axis.set_xlabel("elevation difference [m]")
        axis.set_ylabel("cells")
        axis.legend()
        path = os.path.join(outdir, "trajectory_delta_%s.png" % label)
        figure.savefig(path, dpi=110, bbox_inches="tight")
        plt.close(figure)
        written.append(path)
    return written


# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("pcd")
    parser.add_argument("--trajectory", required=True,
                        help="CSV x,y,z or FAST-LIO2 mat_pre.txt")
    parser.add_argument("--trajectory-format", default="auto",
                        choices=("auto", "xyz", "matpre"))
    parser.add_argument("--out", default="dsm_eval")
    parser.add_argument("--label", default="config")
    parser.add_argument("--resolution", type=float, default=0.5)
    parser.add_argument("--corridor-radius", type=float, default=30.0)
    parser.add_argument("--corridor-cell", type=float, default=5.0)
    parser.add_argument("--voxel", type=float, default=0.3)
    parser.add_argument("--min-neighbors", type=int, default=3)
    parser.add_argument("--cell-rank", type=int, default=3)
    parser.add_argument("--batch-points", type=int, default=20000)
    parser.add_argument("--min-cell-hits", type=int, default=1)
    parser.add_argument("--max-jump", type=float, default=0.0)
    parser.add_argument("--legacy", action="store_true",
                        help="reproduce the pre-2026-12-09 aggregation")
    parser.add_argument("--ghost-x", type=float, default=45.0)
    parser.add_argument("--ghost-distance", default="auto",
                        help="ghost definition: cells farther than this "
                             "distance from the walked path.  \"auto\" (the "
                             "default) uses the corridor's admission bound "
                             "(radius + cell*sqrt(2)) because the corridor is "
                             "a cell-granular superset, not a hard radius")
    parser.add_argument("--ground-band", type=float, default=0.5,
                        help="a cell within +/- this many metres of the "
                             "estimated ground level counts as ground-like "
                             "(default 0.5: on the Gate A map 138 of 1062 "
                             "near-path cells fall inside 0.5 m and 22 more "
                             "sit between 0.5 and 1.0 m of grass/kerb/vegetation)")
    parser.add_argument("--ground-height", type=float, default=None,
                        help="sensor height above ground in metres; skip the "
                             "data-driven estimate (default: estimate it)")
    parser.add_argument("--traj-radius", type=float, default=1.0)
    parser.add_argument("--residual-band", type=float, default=0.3,
                        help="reference-plane classification band: Below < "
                             "-band, Within |residual| <= band, Above > band "
                             "(default 0.3 m)")
    parser.add_argument("--plane-max-rms", type=float, default=0.25,
                        help="maximum vertical RMS about the fitted "
                             "trajectory plane for that reference to be "
                             "considered defensible (default 0.25 m)")
    parser.add_argument("--plane-normal", type=float, nargs=3,
                        default=list(DEFAULT_PLANE_NORMAL))
    parser.add_argument("--plane-point", type=float, nargs=3,
                        default=list(DEFAULT_PLANE_POINT))
    parser.add_argument("--no-plots", action="store_true")
    args = parser.parse_args()

    if not os.path.isdir(args.out):
        os.makedirs(args.out)
    started = time.time()
    points = read_pcd(args.pcd)
    trajectory = load_trajectory(args.trajectory, args.trajectory_format)
    result = run_pipeline(points, args, trajectory, legacy=args.legacy)
    metrics, arrays = evaluate(result, trajectory, args)
    metrics["config"] = {
        "label": args.label,
        "legacy_aggregation": bool(args.legacy),
        "min_cell_hits": args.min_cell_hits,
        "max_jump": args.max_jump,
        "resolution": args.resolution,
    }
    metrics["input"] = {"pcd": os.path.abspath(args.pcd),
                        "trajectory": os.path.abspath(args.trajectory),
                        "points": int(points.shape[0]),
                        "poses": int(trajectory.shape[0])}
    metrics["elapsed_s"] = time.time() - started
    if not args.no_plots:
        delta_holder = {"delta": None, "median": None}
        # Recompute the near-path delta for the histogram.
        distance, index = nearest_trajectory_index(
            trajectory[:, :2], np.column_stack((arrays[0], arrays[1])))
        near = distance <= args.traj_radius
        delta_holder["delta"] = arrays[2][near] - trajectory[index[near], 2]
        delta_holder["median"] = float(np.median(delta_holder["delta"]))
        metrics["plots"] = write_plots(arrays + (delta_holder,), trajectory,
                                       result, args, args.out, args.label)
    with open(os.path.join(args.out, "dsm_eval_%s.json" % args.label),
              "w") as handle:
        json.dump(metrics, handle, indent=2)
    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    main()
