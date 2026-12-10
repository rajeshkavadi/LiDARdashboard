#!/usr/bin/env python3
"""Incremental DSM (Digital Surface Model) service for the LiDAR dashboard.

The service reads the globally transformed point cloud that the SLAM pipeline
already produced (the same stream the browser gets on /ws/map), together with
the trajectory/pose messages, and keeps a local *surface* grid up to date.

DTM (bare-earth) processing was removed: there is no ground classification, no
PDAL, no SMRF and no ground point extraction any more.  The DSM keeps the
highest robust surface per cell (roofs, vegetation, terrain -- whatever the
sensor saw).

Pipeline per batch:

    accumulate TILE_ADD points          (flush after N points or T seconds)
    -> Stage 1  trajectory corridor filter      (30 m, 5 m lookup grid)
    -> Stage 2  voxel neighbourhood noise filter (0.3 m, 3x3x3, >=3 occupied)
    -> Stage 3  robust elevation per 0.5 m cell  (3rd highest z in the batch)
    -> Stage 4  incremental robust aggregation  (rolling median of the last
                                                three independent observations;
                                                one batch publishes a cell)
    -> Stage 5  pit / spike diagnostics          (5x5 neighbourhood median;
                                                supplementary, not an
                                                acceptance metric)
    -> send a FULL grid on extent change, PATCH rectangles otherwise (LVD1)

Coordinates are LOCAL metres in the SLAM map frame.  No CRS, no GPS, no
latitude/longitude is created anywhere in this file.

Run:
    python3 webapp/dem_service.py --resolution 0.5
"""

import argparse
import collections
import json
import math
import os
import sys
import threading
import time
import urllib.error
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import protocol  # noqa: E402

NODATA = -9999.0
SURFACE = "dsm"
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# 21 bits per axis: packs a voxel/cell index triple into one int64.
_AXIS_BITS = 21
_AXIS_MASK = (1 << _AXIS_BITS) - 1


def _pack3(a, b, c):
    """Pack three non-negative index arrays into one int64 key."""
    return ((a.astype(np.int64) << (_AXIS_BITS * 2)) |
            (b.astype(np.int64) << _AXIS_BITS) |
            c.astype(np.int64))


# ---------------------------------------------------------------------------
# Stage 1 - trajectory corridor
# ---------------------------------------------------------------------------
class TrajectoryCorridor(object):
    """Keep points within ``radius`` metres of the SLAM trajectory.

    Membership is tested against a coarse ``cell`` grid (default 5 m) so a
    point costs one integer lookup instead of a comparison against every pose.
    The set of corridor cells is built incrementally: each newly seen pose cell
    contributes the (radius/cell) square around it, which for a union is exact.
    """

    def __init__(self, radius=30.0, cell=5.0):
        self.radius = float(radius)
        self.cell = float(cell)
        self._span = int(math.ceil(self.radius / self.cell))
        self._cells = set()
        self._seen = set()
        self._array = np.zeros(0, dtype=np.int64)
        self._dirty = False
        self.poses = 0

    @property
    def enabled(self):
        return self.poses > 0 and self.radius > 0

    def add(self, points):
        """Add trajectory positions ((N,3) or (N,2) array) to the corridor."""
        if points is None or len(points) == 0:
            return
        points = np.asarray(points, dtype=np.float64)
        ix = np.floor(points[:, 0] / self.cell).astype(np.int64)
        iy = np.floor(points[:, 1] / self.cell).astype(np.int64)
        self.poses += int(points.shape[0])
        radius2 = self.radius * self.radius
        span = self._span
        for cx, cy in set(zip(ix.tolist(), iy.tolist())):
            if (cx, cy) in self._seen:
                continue
            self._seen.add((cx, cy))
            for dx in range(-span, span + 1):
                for dy in range(-span, span + 1):
                    gx = cx + dx
                    gy = cy + dy
                    # Reject grid cells whose nearest corner is outside radius.
                    px = max(abs(dx) - 0.5, 0) * self.cell
                    py = max(abs(dy) - 0.5, 0) * self.cell
                    if px * px + py * py > radius2:
                        continue
                    key = (gx, gy)
                    if key not in self._cells:
                        self._cells.add(key)
                        self._dirty = True

    def _grid_array(self):
        if self._dirty:
            # Shift into the positive quadrant so the packed key stays unique.
            self._array = np.sort(np.fromiter(
                (((a + (1 << 20)) << _AXIS_BITS) | (b + (1 << 20))
                 for a, b in self._cells), dtype=np.int64, count=len(self._cells)))
            self._dirty = False
        return self._array

    def contains(self, x, y):
        """Boolean mask of points inside the corridor (all True if disabled)."""
        x = np.asarray(x, dtype=np.float64)
        if not self.enabled:
            return np.ones(x.shape[0], dtype=bool)
        cells = self._grid_array()
        if cells.size == 0:
            return np.zeros(x.shape[0], dtype=bool)
        key = (((np.floor(x / self.cell).astype(np.int64) + (1 << 20))
                << _AXIS_BITS) |
               (np.floor(np.asarray(y) / self.cell).astype(np.int64)
                + (1 << 20)))
        pos = np.searchsorted(cells, key)
        np.clip(pos, 0, cells.size - 1, out=pos)
        return cells[pos] == key

    def reset(self):
        self._cells = set()
        self._seen = set()
        self._array = np.zeros(0, dtype=np.int64)
        self._dirty = False
        self.poses = 0


# ---------------------------------------------------------------------------
# Stage 2 - voxel neighbourhood noise filter
# ---------------------------------------------------------------------------
def voxel_neighbour_mask(points, voxel=0.3, min_neighbours=3):
    """Keep points whose 3x3x3 voxel neighbourhood holds >= N occupied voxels.

    Fully vectorised: 27 offset membership tests against the sorted set of
    occupied voxel keys (``searchsorted``), never a per-point Python loop.
    """
    count = points.shape[0]
    if count == 0:
        return np.zeros(0, dtype=bool)
    if voxel <= 0 or min_neighbours <= 1:
        return np.ones(count, dtype=bool)
    idx = np.floor(points[:, :3] / voxel).astype(np.int64)
    # +1 keeps every -1 neighbour offset non-negative (readable in 21 bits).
    idx = idx - idx.min(axis=0) + 1
    if idx.max() >= _AXIS_MASK:
        idx = np.clip(idx, 0, _AXIS_MASK - 1)
    key = _pack3(idx[:, 0], idx[:, 1], idx[:, 2])
    occupied = np.unique(key)
    a = occupied >> (_AXIS_BITS * 2)
    b = (occupied >> _AXIS_BITS) & _AXIS_MASK
    c = occupied & _AXIS_MASK
    counts = np.zeros(occupied.shape[0], dtype=np.uint8)
    for da in (-1, 0, 1):
        pa = a + da
        for db in (-1, 0, 1):
            pb = b + db
            for dc in (-1, 0, 1):
                pc = c + dc
                query = _pack3(pa, pb, pc)
                pos = np.searchsorted(occupied, query)
                np.clip(pos, 0, occupied.size - 1, out=pos)
                counts += (occupied[pos] == query)
    keep = counts >= min_neighbours
    pos = np.searchsorted(occupied, key)
    return keep[pos]


# ---------------------------------------------------------------------------
# Stage 3 - robust elevation per DSM cell
# ---------------------------------------------------------------------------
def robust_cell_elevation(points, resolution, origin_x, origin_y, rank=3):
    """Return (x, y, z) of the ``rank``-th highest point per DSM cell.

    Cells with fewer than ``rank`` points in this batch are ignored: a single
    stray return can never define a surface on its own.  The picked point's
    own coordinates are returned so the caller can re-index it after the grid
    origin shifts.
    """
    empty = np.zeros(0, dtype=np.float64)
    if points.shape[0] < rank:
        return empty, empty, empty
    ix = np.floor((points[:, 0] - origin_x) / resolution).astype(np.int64)
    iy = np.floor((points[:, 1] - origin_y) / resolution).astype(np.int64)
    cell = _pack3(ix - ix.min() + 1, iy - iy.min() + 1,
                  np.zeros(points.shape[0], dtype=np.int64))
    z = points[:, 2].astype(np.float32)
    order = np.lexsort((z, cell))
    cell = cell[order]
    z = z[order]
    unique, first, counts = np.unique(cell, return_index=True,
                                      return_counts=True)
    enough = counts >= rank
    if not enough.any():
        return empty, empty, empty
    pick = (first[enough] + counts[enough] - rank).astype(np.int64)
    source = points[order][pick]
    return source[:, 0], source[:, 1], z[pick]


# ---------------------------------------------------------------------------
# DEM/DSM grid
# ---------------------------------------------------------------------------
class DemGrid(object):
    """Sparse-in-Y, dense-in-memory elevation grid in LOCAL coordinates.

    Aggregation strategy (implemented 2026-12-09): each cell keeps a rolling
    window of its last three *independent* observations and publishes their
    median.  A single batch therefore publishes a cell (``min_hits=1``) and a
    surface may move up or down without a jump limit: one high outlier among
    three observations is out-voted, while repeated higher observations move
    the cell to the new surface (a roof, a wall, a tree crown).

    ``max_jump`` is an *optional*, disabled-by-default guard that only rejects
    implausible **downward** steps (dropouts); upward steps are never blocked,
    because a roof really can appear after a low wall was seen first.

    The exporter sends each voxel only once, so a DSM batch never contains a
    repeated observation of the same voxel: temporal persistence is *not*
    available here and is not claimed.  ``batch_id`` only stops a replayed or
    duplicated batch from being counted twice.
    """

    def __init__(self, resolution=0.5, origin_x=0.0, origin_y=0.0,
                 min_hits=1, max_jump=0.0):
        self.extent_changed = False
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.width = 0
        self.height = 0
        self.min_hits = max(1, int(min_hits))
        self.max_jump = float(max_jump)
        self.values = np.zeros((0, 0), dtype=np.float32)
        self.hits = np.zeros((0, 0), dtype=np.int32)
        # Rolling window of the last three accepted observations per cell.
        self.history = np.zeros((0, 0, 3), dtype=np.float32)
        self.last_batch = np.zeros((0, 0), dtype=np.int64)
        self.outliers = 0

    # -- growth -----------------------------------------------------------
    def _ensure(self, ix_min, ix_max, iy_min, iy_max):
        """Grow the grid (origin shifts west/south) to contain the indices."""
        changed = False
        pad = 32
        if self.width == 0:
            self.width = max(1, ix_max - ix_min + 1 + pad)
            self.height = max(1, iy_max - iy_min + 1 + pad)
            self.origin_x = self.origin_x + ix_min * self.resolution - pad // 2 \
                * self.resolution
            self.origin_y = self.origin_y + iy_min * self.resolution - pad // 2 \
                * self.resolution
            self._allocate(self.height, self.width)
            return True
        shift_x = max(0, -ix_min + 4)
        shift_y = max(0, -iy_min + 4)
        grow_x = max(0, ix_max - (self.width - 1) + 4)
        grow_y = max(0, iy_max - (self.height - 1) + 4)
        if shift_x or shift_y or grow_x or grow_y:
            new_width = self.width + shift_x + grow_x
            new_height = self.height + shift_y + grow_y
            old = (self.values, self.hits, self.history, self.last_batch)
            self._allocate(new_height, new_width)
            for name, array in zip(
                    ("values", "hits", "history", "last_batch"), old):
                target = getattr(self, name)
                target[shift_y:shift_y + self.height,
                       shift_x:shift_x + self.width] = array
            self.width = new_width
            self.height = new_height
            self.origin_x -= shift_x * self.resolution
            self.origin_y -= shift_y * self.resolution
            changed = True
        return changed

    def _allocate(self, height, width):
        self.values = np.full((height, width), np.nan, dtype=np.float32)
        self.hits = np.zeros((height, width), dtype=np.int32)
        self.history = np.full((height, width, 3), np.nan, dtype=np.float32)
        self.last_batch = np.full((height, width), -1, dtype=np.int64)

    # -- aggregation ------------------------------------------------------
    def cell_indices(self, xs, ys):
        return (np.floor((np.asarray(xs, dtype=np.float64) - self.origin_x) /
                         self.resolution).astype(np.int64),
                np.floor((np.asarray(ys, dtype=np.float64) - self.origin_y) /
                         self.resolution).astype(np.int64))

    def aggregate(self, xs, ys, elevation, batch_id):
        """Merge one batch's per-cell elevation estimates.

        Each observation enters a per-cell rolling window of the last three
        values; the published elevation is their median.  ``batch_id`` makes
        reprocessing the same batch a no-op, so a replay or a duplicate
        delivery cannot inflate a cell's observation count.
        Returns the touched bbox or None.
        """
        if len(xs) == 0:
            return None
        ix, iy = self.cell_indices(xs, ys)
        changed = self._ensure(int(ix.min()), int(ix.max()),
                               int(iy.min()), int(iy.max()))
        ix, iy = self.cell_indices(xs, ys)  # origin may have shifted
        valid = ((ix >= 0) & (ix < self.width) & (iy >= 0) &
                 (iy < self.height))
        if not valid.any():
            return None
        ix = ix[valid]
        iy = iy[valid]
        z = np.asarray(elevation, dtype=np.float32)[valid]
        flat_index = (iy * self.width + ix).astype(np.int64)

        values = self.values.reshape(-1)
        hits = self.hits.reshape(-1)
        history = self.history.reshape(-1, 3)
        last_batch = self.last_batch.reshape(-1)

        fresh = last_batch[flat_index] != batch_id
        flat_index = flat_index[fresh]
        z = z[fresh]
        if flat_index.size == 0:
            self.extent_changed = changed
            return None

        seen = hits[flat_index]
        # Optional downward-only outlier gate (disabled by default).  Upward
        # steps are always allowed: a roof or tree crown is a real surface.
        if self.max_jump > 0:
            current = values[flat_index]
            drop = (np.isfinite(current) &
                    ((z - current) < -self.max_jump) &
                    (seen >= self.min_hits))
            if drop.any():
                self.outliers += int(drop.sum())
                keep = ~drop
                flat_index = flat_index[keep]
                z = z[keep]
                seen = seen[keep]
                if flat_index.size == 0:
                    self.extent_changed = changed
                    return None

        slot = seen % 3
        history[flat_index, slot] = z
        with np.errstate(all="ignore"):
            values[flat_index] = np.nanmedian(history[flat_index], axis=1)
        hits[flat_index] = seen + 1
        last_batch[flat_index] = batch_id
        self.extent_changed = changed
        return (int(ix.min()), int(iy.min()), int(ix.max()), int(iy.max()))

    # -- diagnostics ------------------------------------------------------
    def valid_mask(self):
        return self.hits >= self.min_hits

    def publish_slice(self, x0, y0, w, h):
        """Float32 raster slice with no-data for unconfirmed cells."""
        block = np.array(self.values[y0:y0 + h, x0:x0 + w], dtype=np.float32,
                         copy=True)
        unconfirmed = self.hits[y0:y0 + h, x0:x0 + w] < self.min_hits
        block[unconfirmed] = np.nan
        return block

    def pit_spike_report(self, bbox, pit_depth=1.0, spike_height=2.0,
                         window=2, pit_max_hits=0):
        """5x5 neighbourhood median analysis of the touching bbox.

        This is a **diagnostic**, not a gate.  A DSM legitimately contains
        cells far from their neighbours' median (kerbs, walls, vehicles, a hole
        in a roof, the edge between ground and a hedge), so neither ratio is a
        quality metric and by default (``pit_max_hits=0``) nothing is masked:
        masking low cells silently deleted most of the real ground surface
        when the portfolio of cells is single-observation (``min_hits=1``).

        ``pit_max_hits > 0`` re-enables masking of low cells that were seen at
        most that many times, for experiments only.
        """
        if self.width == 0 or bbox is None:
            return None
        x0 = max(0, bbox[0] - window)
        y0 = max(0, bbox[1] - window)
        x1 = min(self.width - 1, bbox[2] + window)
        y1 = min(self.height - 1, bbox[3] + window)
        if x1 <= x0 or y1 <= y0:
            return None
        values = self.values[y0:y1 + 1, x0:x1 + 1]
        hits = self.hits[y0:y1 + 1, x0:x1 + 1]
        valid = (hits >= self.min_hits) & np.isfinite(values)
        if valid.sum() < 9:
            return {"pit_cells": 0, "pit_ratio": 0.0, "spike_cells": 0,
                    "spike_ratio": 0.0, "masked": 0}
        height, width = values.shape
        padded = np.pad(np.where(valid, values, np.nan), window,
                        mode="constant", constant_values=np.nan)
        offsets = (2 * window + 1) ** 2 - 1
        stack = np.empty((offsets, height, width), dtype=np.float32)
        k = 0
        for dy in range(-window, window + 1):
            for dx in range(-window, window + 1):
                if dx == 0 and dy == 0:
                    continue
                stack[k] = padded[window + dy:window + dy + height,
                                  window + dx:window + dx + width]
                k += 1
        counts = valid.sum()
        with np.errstate(all="ignore"):
            neighbour_median = np.nanmedian(stack, axis=0)
        diff = values - neighbour_median
        pits = valid & np.isfinite(diff) & (diff < -pit_depth)
        spikes = valid & np.isfinite(diff) & (diff > spike_height)
        mask = (pits & (hits <= pit_max_hits)) if pit_max_hits > 0 \
            else np.zeros(pits.shape, dtype=bool)
        # A single low ghost must not erase a well-supported surface either.
        mask &= (~np.isnan(neighbour_median))
        masked = int(mask.sum())
        if masked:
            self.hits[y0:y1 + 1, x0:x1 + 1][mask] = 0
            self.values[y0:y1 + 1, x0:x1 + 1][mask] = np.nan
            self.history[y0:y1 + 1, x0:x1 + 1][mask] = np.nan
        return {"pit_cells": int(pits.sum()),
                "pit_ratio": float(pits.sum()) / float(counts),
                "spike_cells": int(spikes.sum()),
                "spike_ratio": float(spikes.sum()) / float(counts),
                "masked": masked,
                "note": "supplementary diagnostic: walls, kerbs and vehicles "
                        "also sit away from the 5x5 median"}

    # -- reporting --------------------------------------------------------
    def stats(self):
        valid = self.valid_mask()
        confirmed = int((self.hits >= 1).sum())
        if self.values.size == 0 or not valid.any():
            return {"min_elevation": None, "max_elevation": None,
                    "valid_cells": 0, "confirmed_cells": confirmed}
        values = self.values[valid]
        return {"min_elevation": float(np.min(values)),
                "max_elevation": float(np.max(values)),
                "valid_cells": int(valid.sum()),
                "confirmed_cells": confirmed}

    def to_bytes(self):
        return np.ascontiguousarray(self.publish_slice(
            0, 0, self.width, self.height), dtype="<f4").tobytes()


# ---------------------------------------------------------------------------
# GeoTIFF export
# ---------------------------------------------------------------------------
def _geokey_directory():
    # GTModelTypeGeoKey=1 (projected), GTRasterTypeGeoKey=1 (PixelIsArea).
    keys = [1, 1, 0, 2, 1024, 0, 1, 1, 1025, 0, 1, 1]
    return keys


def dsm_export_arrays(grid, nodata=NODATA):
    """Snapshot the raster + georeferencing, ready for a lock-free write.

    Must be called while the caller holds the grid lock (``publish_slice``
    reads ``values``/``hits``).  The copy is the only part that needs the lock:
    the TIFF encoding and the disk write happen afterwards in
    ``write_dsm_geotiff``, so a big export cannot stall the DSM worker.
    """
    height, width = grid.values.shape
    if height == 0 or width == 0:
        return None
    resolution = grid.resolution
    # TIFF row 0 is the northern edge; the SLAM grid row 0 is the southern one.
    raster = grid.publish_slice(0, 0, width, height)[::-1, :]
    raster = np.where(np.isfinite(raster), raster, np.float32(nodata))
    raster = np.ascontiguousarray(raster, dtype="<f4")
    return {
        "raster": raster,
        "resolution": resolution,
        "origin_x": grid.origin_x,
        "origin_y": grid.origin_y,
        "height": height,
    }


def write_dsm_geotiff(path, grid=None, nodata=NODATA, arrays=None):
    """Write the DSM raster as a georeferenced Float32 GeoTIFF.

    Uses ``tifffile`` (pinned in ``requirements.txt``; 2020.9.3 is the last
    release that still supports the dashboard's Python 3.6) with explicit
    GeoTIFF tags instead of a hand-rolled TIFF writer.

    Pass either a ``grid`` (the export is snapshotted here) or a pre-built
    ``arrays`` dict from ``dsm_export_arrays`` when the caller already copied
    the raster under the grid lock.

    Raises instead of returning a silent ``False`` when the writer is missing
    or fails, so the caller can surface the error in the DSM status.
    """
    try:
        import tifffile
    except ImportError as exc:  # pragma: no cover - dependency problem
        raise RuntimeError(
            "tifffile is required for GeoTIFF export (pip install "
            "tifffile==2020.9.3): %s" % exc)
    if arrays is None:
        if grid is None:
            raise ValueError("write_dsm_geotiff needs a grid or arrays")
        arrays = dsm_export_arrays(grid, nodata)
    if arrays is None:
        return False
    raster = arrays["raster"]
    resolution = arrays["resolution"]
    x0 = arrays["origin_x"]
    y0 = arrays["origin_y"]
    height = arrays["height"]
    # PixelIsArea: the tiepoint sits on the outer corner of the first pixel,
    # and TIFF row 0 is the northern edge of the grid.
    tie_lat = y0 + height * resolution
    citation = "LOCAL SLAM map frame; X/Y are metres from the map origin".encode(
        "ascii")
    nodata_tag = ("%g" % nodata).encode("ascii") + b"\x00"
    extratags = [
        (33550, "d", 3, (float(resolution), float(resolution), 0.0), False),
        (33922, "d", 6, (0.0, 0.0, 0.0, float(x0), float(tie_lat), 0.0),
         False),
        (34735, "H", len(_geokey_directory()),
         tuple(_geokey_directory()), False),
        # 42113 = GDAL_NODATA (ASCII), 42112 = GDAL_METADATA (citation).
        (42113, "s", len(nodata_tag), nodata_tag, False),
        (42112, "s", len(citation), citation, False),
    ]
    tifffile.imsave(path, raster, photometric="minisblack",
                    extratags=extratags)
    return True


def read_dsm_geotiff(path):
    """Read a DSM GeoTIFF back: (array, pixel_scale, tiepoint, nodata)."""
    import tifffile

    with tifffile.TiffFile(path) as tif:
        page = tif.pages[0]
        array = page.asarray()
        scale = page.tags.get(33550)
        tie = page.tags.get(33922)
        nodata_tag = page.tags.get(42113)
        scale = tuple(scale.value) if scale else None
        tie = tuple(tie.value) if tie else None
        nodata = nodata_tag.value if nodata_tag else None
        if isinstance(nodata, bytes):
            nodata = nodata.decode("ascii").strip("\x00").strip()
        return array, scale, tie, nodata


# ---------------------------------------------------------------------------
# Service
# ---------------------------------------------------------------------------
class DemService(object):
    def __init__(self, args):
        self.args = args
        self.grid = DemGrid(args.resolution, args.origin_x, args.origin_y,
                            min_hits=args.min_cell_hits,
                            max_jump=args.max_jump)
        self.corridor = TrajectoryCorridor(args.corridor_radius,
                                          args.corridor_cell)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.work = threading.Event()
        self.buffer = []
        self.buffer_points = 0
        self.buffer_since = None
        self.batch_seq = 0
        self.dirty = None
        self.need_full = True
        self.status = "starting"
        self.error = None
        self.started = time.time()
        self.last_export = 0.0
        self.last_broadcast = 0.0
        self.broadcast_lock = threading.Lock()
        self.geotiff_error = None
        self.geotiff_written_at = None
        # diagnostics
        self.points_received = 0
        self.points_corridor = 0
        self.points_noise_rejected = 0
        self.points_aggregated = 0
        self.batches = 0
        self.pit_cells = 0
        self.spike_cells = 0
        self.pit_ratio = 0.0
        self.spike_ratio = 0.0
        self.masked_cells = 0
        self.flush_ms = collections.deque(maxlen=200)
        self.latency_s = collections.deque(maxlen=200)

    # -- backend I/O ------------------------------------------------------
    def _post(self, path, body, content_type):
        request = urllib.request.Request(
            self.args.backend + path, data=body,
            headers={"Content-Type": content_type})
        try:
            urllib.request.urlopen(request, timeout=10).read()
            return 200
        except urllib.error.HTTPError as exc:
            return exc.code
        except Exception as exc:  # noqa: BLE001 - backend may be restarting
            self.error = "backend unreachable: %s" % exc
            return None

    @staticmethod
    def _percentile(series, fraction):
        if not series:
            return None
        ordered = sorted(series)
        index = min(len(ordered) - 1, int(round(fraction * (len(ordered) - 1))))
        return ordered[index]

    def push_status(self):
        stats = self.grid.stats()
        payload = {
            "surface": SURFACE,
            "status": self.status,
            "coordinate_mode": "LOCALIZED",
            "resolution": self.grid.resolution,
            "width": self.grid.width,
            "height": self.grid.height,
            "origin": [self.grid.origin_x, self.grid.origin_y],
            "min_elevation": stats["min_elevation"],
            "max_elevation": stats["max_elevation"],
            "dsm_cells": stats["valid_cells"],
            "seen_cells": stats["confirmed_cells"],
            "batches": self.batches,
            "error": self.error,
            "updated_at": time.time(),
            # diagnostics (additive)
            "points_received": self.points_received,
            "points_corridor": self.points_corridor,
            "points_noise_rejected": self.points_noise_rejected,
            "points_aggregated": self.points_aggregated,
            "corridor_radius_m": self.corridor.radius,
            "corridor_cells": (
                len(self.corridor._cells) if self.corridor.enabled else 0),
            "trajectory_poses": self.corridor.poses,
            "corridor_active": self.corridor.enabled,
            "flush_interval_s": self.args.flush_interval,
            "batch_points": self.args.batch_points,
            "voxel_size_m": self.args.voxel,
            "min_neighbours": self.args.min_neighbors,
            "min_cell_hits": self.grid.min_hits,
            "aggregation": "median3",
            "max_jump_m": self.grid.max_jump or None,
            "outliers_rejected": self.grid.outliers,
            "geotiff_error": self.geotiff_error,
            "geotiff_written_at": self.geotiff_written_at,
            "pit_cells": self.pit_cells,
            "pit_ratio": self.pit_ratio,
            "spike_cells": self.spike_cells,
            "spike_ratio": self.spike_ratio,
            "pit_masked": self.masked_cells,
            "buffer_points": self.buffer_points,
            "flush_ms_last": self.flush_ms[-1] if self.flush_ms else None,
            "flush_ms_p95": self._percentile(self.flush_ms, 0.95),
            "publish_latency_p95_s": self._percentile(self.latency_s, 0.95),
        }
        self._post("/internal/dem/status", json.dumps(payload).encode("utf-8"),
                   "application/json")

    def broadcast(self, force=False):
        with self.broadcast_lock:
            now = time.time()
            if not force and now - self.last_broadcast < 0.5:
                return
            self.last_broadcast = now
            with self.lock:
                if self.grid.width == 0:
                    return
                dirty = self.dirty
                self.dirty = None
                full = self.need_full
                self.need_full = False
                origin_x, origin_y = self.grid.origin_x, self.grid.origin_y
                resolution = self.grid.resolution
                width, height = self.grid.width, self.grid.height
                if full:
                    block = self.grid.publish_slice(0, 0, width, height)
                elif dirty is None:
                    return
                else:
                    x0, y0, x1, y1 = dirty
                    x0 = max(0, min(x0, width - 1))
                    y0 = max(0, min(y0, height - 1))
                    x1 = max(x0, min(x1, width - 1))
                    y1 = max(y0, min(y1, height - 1))
                    block = self.grid.publish_slice(x0, y0, x1 - x0 + 1,
                                                    y1 - y0 + 1)
            if full:
                body = protocol.dem_patch(
                    origin_x, origin_y, resolution, width, height,
                    0, 0, width, height, NODATA,
                    np.ascontiguousarray(block, dtype="<f4").tobytes(),
                    full=True)
                code = self._post("/internal/dem/patch", body,
                                  "application/octet-stream")
                if code != 200:
                    self.need_full = True
                return
            body = protocol.dem_patch(
                origin_x, origin_y, resolution, width, height,
                x0, y0, x1 - x0 + 1, y1 - y0 + 1, NODATA,
                np.ascontiguousarray(block, dtype="<f4").tobytes())
            code = self._post("/internal/dem/patch", body,
                              "application/octet-stream")
            if code != 200:
                # Backend restarted or grid shape mismatch: resend everything.
                self.need_full = True

    # -- map stream -------------------------------------------------------
    def stream_loop(self):
        decoder = protocol.MapStreamDecoder()
        while not self.stop.is_set():
            try:
                response = urllib.request.urlopen(
                    self.args.backend + "/internal/map/stream", timeout=15)
            except Exception as exc:  # noqa: BLE001
                self.error = "map stream unavailable: %s" % exc
                self.stop.wait(2.0)
                continue
            self.error = None
            try:
                while not self.stop.is_set():
                    chunk = response.read(65536)
                    if not chunk:
                        break
                    for message in decoder.feed(chunk):
                        self._handle_message(message)
            except Exception as exc:  # noqa: BLE001
                self.error = "map stream error: %s" % exc
            finally:
                try:
                    response.close()
                except Exception:  # noqa: BLE001
                    pass
            self.stop.wait(1.0)

    def _handle_message(self, message):
        msg_type, payload = protocol.parse_map_message(message)
        if msg_type == protocol.MAP_RESET:
            self.reset()
            return
        if msg_type == protocol.MAP_POSE:
            pose = protocol.parse_pose(payload)
            if pose:
                self.corridor.add(np.asarray([[pose[1], pose[2], pose[3]]]))
            return
        if msg_type == protocol.MAP_TRAJECTORY:
            parsed = protocol.parse_trajectory(payload)
            if parsed is None:
                return
            _start, count, body = parsed
            xyz = np.frombuffer(body, dtype="<f8").reshape(count, 3)
            self.corridor.add(xyz)
            return
        if msg_type != protocol.MAP_TILE_ADD:
            return
        parsed = protocol.parse_tile(payload)
        if parsed is None:
            return
        tx, ty, tz, count, body = parsed
        points = np.frombuffer(body, dtype="<f4").reshape(count, 4)[:, :3]
        points = points[np.isfinite(points).all(axis=1)]
        if points.shape[0] == 0:
            return
        self.ingest(points, receive_time=time.time())

    def ingest(self, points, receive_time=None):
        """Append a tile to the batch buffer; flush at the point threshold."""
        if receive_time is None:
            receive_time = time.time()
        with self.lock:
            self.points_received += int(points.shape[0])
            self.buffer.append(points)
            self.buffer_points += int(points.shape[0])
            if self.buffer_since is None:
                self.buffer_since = receive_time
            full = self.buffer_points >= self.args.batch_points
        if full:
            self.work.set()

    def take_batch(self, force=False):
        """Move the buffer into a batch, honouring the point/time thresholds."""
        with self.lock:
            if self.buffer_points == 0:
                return None
            if not force and self.buffer_points < self.args.batch_points:
                return None
            points = (self.buffer[0] if len(self.buffer) == 1
                      else np.vstack(self.buffer))
            self.buffer = []
            self.buffer_points = 0
            since = self.buffer_since
            self.buffer_since = None
            self.batch_seq += 1
            self.batches += 1
            batch_id = self.batch_seq
        return points, since, batch_id

    # -- processing -------------------------------------------------------
    def worker_loop(self):
        while not self.stop.is_set():
            fired = self.work.wait(0.2)
            if fired:
                self.work.clear()
            with self.lock:
                due = (self.buffer_points > 0 and
                       self.buffer_since is not None and
                       time.time() - self.buffer_since >=
                       self.args.flush_interval)
            if not fired and not due:
                continue
            try:
                self.flush(force=not fired)
            except Exception as exc:  # noqa: BLE001 - keep the service up
                self.error = "flush failed: %s" % exc
                self.status = "error"
                import traceback
                traceback.print_exc()

    def flush(self, force=False):
        """Run one batch through the DSM stages and publish the result."""
        batch = self.take_batch(force=force)
        if batch is None:
            return
        points, since, batch_id = batch
        started = time.time()
        self.status = "processing"
        total = int(points.shape[0])

        # Stage 1: corridor
        if self.corridor.enabled:
            inside = self.corridor.contains(points[:, 0], points[:, 1])
            points = points[inside]
            self.points_corridor += int(points.shape[0])
        else:
            self.points_corridor += total
        if points.shape[0] == 0:
            self._finish_batch(started, since)
            return

        # Stage 2: voxel neighbourhood noise filter
        keep = voxel_neighbour_mask(points, self.args.voxel,
                                    self.args.min_neighbors)
        self.points_noise_rejected += int((~keep).sum())
        points = points[keep]
        if points.shape[0] == 0:
            self._finish_batch(started, since)
            return

        # Stage 3: robust elevation per cell (3rd highest in this batch)
        cx, cy, cz = robust_cell_elevation(
            points, self.grid.resolution, self.grid.origin_x,
            self.grid.origin_y, rank=self.args.cell_rank)
        if cx.shape[0] == 0:
            self._finish_batch(started, since)
            return
        self.points_aggregated += int(points.shape[0])

        # Stage 4: incremental aggregation
        with self.lock:
            bbox = self.grid.aggregate(cx, cy, cz, batch_id)
            if bbox is None or self.grid.extent_changed:
                self.need_full = True
                self.dirty = None
            elif self.dirty is None:
                self.dirty = bbox
            else:
                self.dirty = (min(self.dirty[0], bbox[0]),
                              min(self.dirty[1], bbox[1]),
                              max(self.dirty[2], bbox[2]),
                              max(self.dirty[3], bbox[3]))
            # Stage 5: pit / spike diagnostics on the touched window
            report = self.grid.pit_spike_report(
                bbox, pit_depth=self.args.pit_depth,
                spike_height=self.args.spike_height,
                pit_max_hits=self.args.pit_max_hits)
        if report:
            self.pit_cells = report["pit_cells"]
            self.pit_ratio = report["pit_ratio"]
            self.spike_cells = report["spike_cells"]
            self.spike_ratio = report["spike_ratio"]
            self.masked_cells += report["masked"]
            if report["masked"]:
                # broadcast() (status loop) may have consumed self.dirty since
                # the guard above, so re-check inside the lock. Reading it
                # outside produced "'NoneType' object is not subscriptable"
                # and lost the batch's publish on a 16-minute replay.
                with self.lock:
                    if self.dirty is not None:
                        pad = 3
                        self.dirty = (max(0, self.dirty[0] - pad),
                                      max(0, self.dirty[1] - pad),
                                      self.dirty[2] + pad,
                                      self.dirty[3] + pad)
        if self.status != "error":
            self.status = "ready"
        self._finish_batch(started, since)

    def _finish_batch(self, started, since):
        now = time.time()
        self.flush_ms.append((now - started) * 1000.0)
        if since is not None:
            self.latency_s.append(now - since)
        self.broadcast()
        self._maybe_export()

    # -- exports ----------------------------------------------------------
    def _maybe_export(self):
        if self.args.export_interval <= 0:
            return
        now = time.time()
        if now - self.last_export < self.args.export_interval:
            return
        self.last_export = now
        self.write_exports()

    def write_exports(self):
        """Write the DSM GeoTIFF and metadata (best effort, never raises)."""
        outdir = self.args.out_dir
        try:
            if not os.path.isdir(outdir):
                os.makedirs(outdir)
        except OSError:
            return
        stats = self.grid.stats()
        with self.lock:
            meta = {
                "surface": SURFACE,
                "coordinate_mode": "LOCALIZED",
                "crs": None,
                "origin_local": [self.grid.origin_x, self.grid.origin_y],
                "resolution_m": self.grid.resolution,
                "width": self.grid.width,
                "height": self.grid.height,
                "nodata": NODATA,
                "min_elevation_m": stats["min_elevation"],
                "max_elevation_m": stats["max_elevation"],
                "dsm_cells": stats["valid_cells"],
                "min_cell_hits": self.grid.min_hits,
                "aggregation": "median3",
                "max_jump_m": self.grid.max_jump or None,
                "batches": self.batches,
                "points_received": self.points_received,
                "points_corridor": self.points_corridor,
                "points_noise_rejected": self.points_noise_rejected,
                "points_aggregated": self.points_aggregated,
                "corridor_radius_m": self.corridor.radius,
                "trajectory_poses": self.corridor.poses,
                "pit_ratio": self.pit_ratio,
                "spike_ratio": self.spike_ratio,
                "status": self.status,
                "has_grid": bool(self.grid.width and stats["valid_cells"]),
                "updated_at": time.time(),
                "note": ("Local SLAM map frame; X/Y are relative metres from "
                         "the first map origin. No geographic CRS is assigned."),
            }
            empty = self.grid.width == 0
            raster_path = os.path.join(outdir, "current.tif")
            grid = self.grid
        try:
            with open(os.path.join(outdir, "dem_meta.json"), "w") as handle:
                json.dump(meta, handle, indent=2)
        except OSError:
            pass
        if empty:
            return
        try:
            # Copy under the lock, encode/write outside it: a large export must
            # not block the DSM worker's aggregate() or the broadcast loop.
            with self.lock:
                arrays = dsm_export_arrays(grid)
            write_dsm_geotiff(raster_path, arrays=arrays)
            meta["geotiff"] = raster_path
            meta["geotiff_error"] = None
            self.geotiff_error = None
            self.geotiff_written_at = meta["updated_at"]
        except Exception as exc:  # noqa: BLE001 - report, never crash the worker
            message = "geotiff export failed: %s" % exc
            self.geotiff_error = message
            self.error = message
            meta["geotiff_error"] = message
            sys.stderr.write("[dsm] %s\n" % message)
            try:
                with open(os.path.join(outdir, "dem_meta.json"), "w") as handle:
                    json.dump(meta, handle, indent=2)
            except OSError:
                pass

    # -- lifecycle --------------------------------------------------------
    def reset(self):
        with self.lock:
            self.grid = DemGrid(self.args.resolution, self.args.origin_x,
                                self.args.origin_y,
                                min_hits=self.args.min_cell_hits,
                                max_jump=self.args.max_jump)
            self.corridor.reset()
            self.buffer = []
            self.buffer_points = 0
            self.buffer_since = None
            self.batches = 0
            self.points_received = 0
            self.points_corridor = 0
            self.points_noise_rejected = 0
            self.points_aggregated = 0
            self.pit_cells = 0
            self.spike_cells = 0
            self.pit_ratio = 0.0
            self.spike_ratio = 0.0
            self.masked_cells = 0
            self.geotiff_error = None
            self.geotiff_written_at = None
            self.flush_ms.clear()
            self.latency_s.clear()
            self.dirty = None
            self.need_full = True
            self.status = "idle"
        self.broadcast(force=True)
        self.push_status()

    def run(self):
        threads = [
            threading.Thread(target=self.stream_loop, name="dsm-stream"),
            threading.Thread(target=self.worker_loop, name="dsm-worker"),
            threading.Thread(target=self.status_loop, name="dsm-status"),
        ]
        for thread in threads:
            thread.daemon = True
            thread.start()
        print("[dsm] backend      : %s" % self.args.backend)
        print("[dsm] surface      : DSM only (no DTM / no ground classification)")
        print("[dsm] resolution   : %.2f m" % self.args.resolution)
        print("[dsm] flush        : %d points or %.1f s"
              % (self.args.batch_points, self.args.flush_interval))
        print("[dsm] corridor     : %.1f m (%.1f m grid)"
              % (self.args.corridor_radius, self.args.corridor_cell))
        print("[dsm] noise filter : %.2f m voxel, %d occupied neighbours"
              % (self.args.voxel, self.args.min_neighbors))
        print("[dsm] output dir   : %s" % self.args.out_dir)
        try:
            while not self.stop.is_set():
                self.stop.wait(1.0)
        except KeyboardInterrupt:
            pass

    def status_loop(self):
        while not self.stop.is_set():
            try:
                self.push_status()
                self.broadcast()
            except Exception as exc:  # noqa: BLE001 - keep reporting
                self.error = "status loop: %s" % exc
            self.stop.wait(2.0)


def main():
    parser = argparse.ArgumentParser(description="Incremental DSM service")
    parser.add_argument("--backend", default=os.environ.get(
        "LIDAR_DEM_BACKEND", "http://127.0.0.1:5000"))
    parser.add_argument("--resolution", type=float, default=0.5,
                        help="DSM cell size in metres (default 0.5)")
    parser.add_argument("--origin-x", type=float, default=0.0)
    parser.add_argument("--origin-y", type=float, default=0.0)
    parser.add_argument("--flush-interval", type=float, default=2.0,
                        help="seconds before buffered points are processed")
    parser.add_argument("--batch-points", type=int, default=20000,
                        help="points before buffered points are processed")
    parser.add_argument("--corridor-radius", type=float, default=30.0,
                        help="trajectory corridor radius in metres (0 = off)")
    parser.add_argument("--corridor-cell", type=float, default=5.0,
                        help="corridor lookup grid (metres)")
    parser.add_argument("--voxel", type=float, default=0.3,
                        help="noise-filter voxel size (metres)")
    parser.add_argument("--min-neighbors", type=int, default=3,
                        help="occupied 3x3x3 voxels required to keep a point")
    parser.add_argument("--cell-rank", type=int, default=3,
                        help="per-batch per-cell elevation rank (3rd highest)")
    parser.add_argument("--min-cell-hits", type=int, default=1,
                        help="observations required before a cell is "
                             "published (default 1: the exporter sends each "
                             "voxel only once, so a 2-batch rule would hide "
                             "roughly half of the legitimate surface)")
    parser.add_argument("--max-jump", type=float, default=0.0,
                        help="optional downward-only outlier gate in metres "
                             "(0 = off; the rolling 3-sample median already "
                             "rejects a single isolated outlier and never "
                             "blocks a surface rising, e.g. a roofline)")
    parser.add_argument("--pit-depth", type=float, default=1.0)
    parser.add_argument("--spike-height", type=float, default=2.0)
    parser.add_argument("--pit-max-hits", type=int, default=0,
                        help="mask low cells seen at most this many times "
                             "(0 = off, the default: pit/spike ratios are "
                             "reported as diagnostics only, never used to "
                             "delete surface)")
    parser.add_argument("--export-interval", type=float, default=20.0,
                        help="seconds between GeoTIFF exports (0 = off)")
    parser.add_argument("--out-dir", default=os.environ.get(
        "LIDAR_DEM_DIR", "/tmp/lidar_dem"))
    args = parser.parse_args()
    service = DemService(args)
    service.run()


if __name__ == "__main__":
    main()
