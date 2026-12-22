#!/usr/bin/env python3
"""Incremental georeferenced DSM for a live standalone recording session.

The batch tool (tools/post_record_dsm.py) reads every completed
chunk_*.pcd after the recording stops.  This tool produces the *same*
georeferenced DSM but spreads the point-level work across the recording:

  during recording (low priority worker):
    - scans index.csv for status=complete chunks;
    - never reads an active .tmp chunk;
    - summarises each chunk into per-(corridor coarse cell, DSM cell,
      0.3 m voxel) top-rank z values + point counts;
    - merges that summary into the accumulated state and atomically
      replaces <session>/.dsm_incremental/state.npz after each chunk.

  after Ctrl+C (finalize flag written by scripts/start_record.sh):
    - drains every remaining complete chunk;
    - applies the final trajectory corridor, global voxel neighbourhood
      filter and per-cell rank-3 merge;
    - runs the existing georeferencing, UTM rasterisation, GeoTIFF, JSON
      and PNG preview steps from post_record_dsm.py.

The chunk summaries retain all points (not only the corridor known while
recording) because a later walk can enlarge the final trajectory corridor.
This is what makes the final result cell-for-cell identical to the batch
tool while still letting the heavy per-chunk grouping run during the
recording.  State writes are atomic snapshots with the list of processed
chunks embedded, so a killed worker/recording resumes without duplicating
or losing a chunk.  The recording files are only read, never modified.

Usage:
    python3 tools/incremental_dsm.py <session_dir> [options]      # worker
    python3 tools/incremental_dsm.py <session_dir> --finalize     # drain+finish
    python3 tools/incremental_dsm.py <session_dir> --once         # test/resume
"""

from __future__ import print_function

import argparse
import csv
import datetime
import glob
import json
import math
import os
import resource
import signal
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "webapp"))
import post_record_dsm as post  # noqa: E402
import dem_service  # noqa: E402
import protocol  # noqa: E402  (webapp/protocol.py, shared LVD1 layout)

STATE_SCHEMA = "incremental_dsm_state/1"
STATE_DIRNAME = ".dsm_incremental"
STATE_FILENAME = "state.npz"
STATUS_FILENAME = "worker_status.json"
FINALIZE_FILENAME = "FINALIZE"

# Live preview snapshot consumed by the web UI (webapp/app.py /api/dsm/live).
LIVE_FILENAME = "dsm_live.bin"
LIVE_META_FILENAME = "dsm_live.json"
LIVE_SCHEMA = "incremental_dsm_live/1"
# Preview raster budget.  Beyond this the preview gets coarser (never the
# final GeoTIFF, which is always written at --resolution).
LIVE_MAX_CELLS = 4000000
LIVE_NODATA = -9999.0

KEY_DTYPE = np.dtype([("coarse", "<i8"), ("cell", "<i8"), ("vox", "<i8")])

# TrajectoryCorridor packs its 5 m cell keys with a +1<<20 bias.
_COARSE_BIAS = 1 << 20
_COARSE_MASK = (1 << 21) - 1

_STOP = False


def wlog(msg):
    stamp = datetime.datetime.utcnow().strftime("%Y-%m-%dT%H:%M:%SZ")
    line = "[incr_dsm %s] %s" % (stamp, msg)
    print(line)
    sys.stdout.flush()


def _iso_utc():
    return datetime.datetime.utcnow().strftime("%Y-%m-%dT%H:%M:%SZ")


def _atomic_write_json(path, data):
    tmp = path + ".tmp.%d" % os.getpid()
    with open(tmp, "w") as handle:
        json.dump(data, handle, indent=2, sort_keys=True)
        handle.write("\n")
        handle.flush()
        try:
            os.fsync(handle.fileno())
        except Exception:
            pass
    os.replace(tmp, path)


def _fsync_dir(path):
    try:
        fd = os.open(path, os.O_RDONLY)
    except Exception:
        return
    try:
        os.fsync(fd)
    except Exception:
        pass
    finally:
        os.close(fd)


def _decode_meta(arr):
    val = arr[0] if getattr(arr, "ndim", 0) > 0 else arr
    if isinstance(val, bytes):
        val = val.decode("utf-8")
    else:
        try:
            val = val.decode("utf-8")
        except Exception:
            val = str(val)
    return json.loads(val)


def save_state(state_dir, keys, tops, counts, meta):
    """Atomically replace state.npz (fsync file, replace, fsync dir)."""
    os.makedirs(state_dir, exist_ok=True)
    path = os.path.join(state_dir, STATE_FILENAME)
    tmp = os.path.join(state_dir,
                       "%s.tmp.%d" % (STATE_FILENAME, os.getpid()))
    t0 = time.time()
    try:
        with open(tmp, "wb") as handle:
            np.savez(handle, keys=keys, tops=tops, counts=counts,
                     meta=np.array([json.dumps(meta, sort_keys=True)]))
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
        _fsync_dir(state_dir)
    finally:
        if os.path.exists(tmp):
            try:
                os.unlink(tmp)
            except Exception:
                pass
    return time.time() - t0


def load_state(state_dir):
    path = os.path.join(state_dir, STATE_FILENAME)
    if not os.path.isfile(path):
        return (np.zeros(0, dtype=KEY_DTYPE),
                np.zeros((0, 0), dtype=np.float32),
                np.zeros(0, dtype=np.int64), None)
    with np.load(path, allow_pickle=False) as data:
        keys = data["keys"]
        tops = data["tops"]
        counts = data["counts"]
        meta = _decode_meta(data["meta"])
    return keys, tops, counts, meta


def empty_meta(args, session):
    return {
        "schema": STATE_SCHEMA,
        "session_dir": session,
        "created_utc": _iso_utc(),
        "updated_utc": _iso_utc(),
        "parameters": {
            "resolution_m": float(args.resolution),
            "corridor_cell_m": float(args.corridor_cell),
            "voxel_m": float(args.voxel),
            "cell_rank": int(args.cell_rank),
        },
        "processed": {},
        "total_points": 0,
        "all_points_retained": True,
        "state_notes": (
            "Per (corridor coarse cell, DSM cell, voxel) top-rank z values "
            "and point counts for complete chunks; the final corridor, "
            "voxel neighbourhood filter and cell merge are applied at "
            "finalization exactly as in post_record_dsm.py."),
    }


def _check_state_params(meta, args):
    p = meta.get("parameters") or {}
    expected = {
        "resolution_m": float(args.resolution),
        "corridor_cell_m": float(args.corridor_cell),
        "voxel_m": float(args.voxel),
        "cell_rank": int(args.cell_rank),
    }
    for key, val in expected.items():
        if key in p and abs(float(p[key]) - float(val)) > 1e-12:
            raise RuntimeError(
                "existing incremental state was built with %s=%s, but this "
                "run uses %s; remove %s or use the same parameters"
                % (key, p[key], val, STATE_FILENAME))


def _pack_corridor_cells(x, y, cell):
    ix = np.floor(np.asarray(x, dtype=np.float64) / float(cell)
                  ).astype(np.int64)
    iy = np.floor(np.asarray(y, dtype=np.float64) / float(cell)
                  ).astype(np.int64)
    if ix.size:
        lo = min(int(ix.min()), int(iy.min()))
        hi = max(int(ix.max()), int(iy.max()))
        if lo < -_COARSE_BIAS or hi > (_COARSE_BIAS - 2):
            raise RuntimeError(
                "coordinate range too large for 21-bit corridor grid at "
                "%.3f m (index %d..%d)" % (cell, lo, hi))
    return ((ix + _COARSE_BIAS) << 21) | (iy + _COARSE_BIAS)


def summarize_chunk(path, resolution, corridor_cell, voxel, rank):
    """Reduce one PCD to sorted unique triple keys + top-rank z + counts."""
    xyz = post.read_pcd_xyz(path)
    n = len(xyz)
    if n == 0:
        return (np.zeros(0, dtype=KEY_DTYPE),
                np.zeros((0, rank), dtype=np.float32),
                np.zeros(0, dtype=np.int64), 0)
    # Cell key exactly as post_record_dsm._chunk_top_values.
    ix = np.floor(xyz[:, 0] / float(resolution)).astype(np.int64)
    iy = np.floor(xyz[:, 1] / float(resolution)).astype(np.int64)
    if ix.min() < -post._BIAS or ix.max() > (post._BIAS - 2) or \
            iy.min() < -post._BIAS or iy.max() > (post._BIAS - 2):
        raise RuntimeError("point range too large for 21-bit DSM cell grid")
    cell_key = post._pack3(ix + post._BIAS, iy + post._BIAS, 0)
    coarse_key = _pack_corridor_cells(xyz[:, 0], xyz[:, 1], corridor_cell)
    if voxel > 0.0:
        vx = np.floor(xyz[:, 0] / float(voxel)).astype(np.int64)
        vy = np.floor(xyz[:, 1] / float(voxel)).astype(np.int64)
        vz = np.floor(xyz[:, 2] / float(voxel)).astype(np.int64)
        if vx.min() < -post._BIAS or vx.max() > (post._BIAS - 2) or \
                vy.min() < -post._BIAS or vy.max() > (post._BIAS - 2) or \
                vz.min() < -post._BIAS or vz.max() > (post._BIAS - 2):
            raise RuntimeError("point range too large for 21-bit voxel grid")
        vox_key = post._pack3(vx + post._BIAS, vy + post._BIAS,
                              vz + post._BIAS)
    else:
        # Noise filter disabled: grouping per voxel is unnecessary; all
        # points of a (coarse, cell) share vox key 0 and still merge into
        # the same per-cell top rank at finalization.
        vox_key = np.zeros(n, dtype=np.int64)
    z = xyz[:, 2].astype(np.float32)
    # Sort triple primary (coarse, cell, vox) and z descending inside each.
    order = np.lexsort((-z, vox_key, cell_key, coarse_key))
    cks = coarse_key[order]
    cls = cell_key[order]
    vks = vox_key[order]
    zs = z[order]
    flags = np.empty(n, dtype=bool)
    flags[0] = True
    flags[1:] = ((cks[1:] != cks[:-1]) |
                 (cls[1:] != cls[:-1]) |
                 (vks[1:] != vks[:-1]))
    starts = np.flatnonzero(flags)
    ends = np.concatenate((starts[1:], np.array([n], dtype=np.int64)))
    counts = (ends - starts).astype(np.int64)
    g = len(starts)
    keys = np.empty(g, dtype=KEY_DTYPE)
    keys["coarse"] = cks[starts]
    keys["cell"] = cls[starts]
    keys["vox"] = vks[starts]
    tops = np.full((g, rank), -np.inf, dtype=np.float32)
    for j in range(rank):
        has = counts > j
        if not has.any():
            break
        tops[has, j] = zs[starts[has] + j]
    return keys, tops, counts, n


def _merge_two_tops(a, b, rank):
    """Merge descending top-rank rows a and b (shape (D, rank))."""
    d = a.shape[0]
    out = np.empty((d, rank), dtype=np.float32)
    if d == 0:
        return out
    cols = np.arange(d)
    ia = np.zeros(d, dtype=np.int64)
    ib = np.zeros(d, dtype=np.int64)
    for j in range(rank):
        va = np.where(ia < rank, a[cols, np.minimum(ia, rank - 1)], -np.inf)
        vb = np.where(ib < rank, b[cols, np.minimum(ib, rank - 1)], -np.inf)
        take_a = va >= vb
        out[:, j] = np.where(take_a, va, vb)
        ia += take_a.astype(np.int64)
        ib += (~take_a).astype(np.int64)
    return out


def merge_state(old_keys, old_tops, old_counts, new_keys, new_tops,
                new_counts, rank):
    """Union two sorted unique triple tables, merging top-rank z + counts."""
    if len(new_keys) == 0:
        return old_keys, old_tops, old_counts
    if len(old_keys) == 0:
        return new_keys, new_tops.astype(np.float32), new_counts
    pos = np.searchsorted(old_keys, new_keys)
    valid = pos < len(old_keys)
    safe = np.where(valid, pos, 0)
    match = valid & (old_keys["coarse"][safe] == new_keys["coarse"]) & \
        (old_keys["cell"][safe] == new_keys["cell"]) & \
        (old_keys["vox"][safe] == new_keys["vox"])
    upd_tops = old_tops.copy()
    upd_counts = old_counts.copy()
    if match.any():
        old_idx = safe[match]
        upd_tops[old_idx] = _merge_two_tops(
            old_tops[old_idx], new_tops[match], rank)
        upd_counts[old_idx] += new_counts[match]
    un = ~match
    if not un.any():
        return old_keys, upd_tops, upd_counts
    cat_keys = np.concatenate((old_keys, new_keys[un]))
    cat_tops = np.concatenate((upd_tops, new_tops[un]), axis=0)
    cat_counts = np.concatenate((upd_counts, new_counts[un]))
    order = np.argsort(cat_keys, kind="mergesort")
    return cat_keys[order], cat_tops[order], cat_counts[order]


# ---------------------------------------------------------------------------
# Live preview snapshot (cheap, approximate, best-effort)
# ---------------------------------------------------------------------------
#
# The web UI polls <state_dir>/dsm_live.bin while a recording is running.  It
# is an LVD1 DEM_FULL message (the same bytes webapp/dem_service.py sends), so
# the browser reuses the existing DemViewer with no new protocol.
#
# The preview is derived from the already-merged incremental state:
#   - per DSM cell, the last available of the per-voxel-group top ranks
#     (the same rank-3 idea as the final merge, without re-reading points);
#   - a growing trajectory corridor (from the chunks' odometry files) so far
#     returns that the final product rejects are not shown;
#   - a regular 0.5 m raster, coarsened automatically if the extent would
#     exceed LIVE_MAX_CELLS.
# It is deliberately an approximation: the exact corridor + global voxel
# neighbourhood filter + rank merge only run at finalization.


def _preview_cell_xyz(keys, tops, rank, row_mask=None):
    """Approximate per-cell (ix, iy, z) from incremental triples.

    ``tops`` are descending per-voxel-group top ranks.  For each cell, the
    maximum of each rank column across its groups approximates the cell's
    rank-3 value; the best available column is used when a cell is sparse.
    ``row_mask`` (optional, per triple) drops triples outside the corridor; a
    cell is kept when any of its groups is inside.
    """
    n = len(keys)
    if n == 0:
        return (np.zeros(0, dtype=np.int64),
                np.zeros(0, dtype=np.int64),
                np.zeros(0, dtype=np.float32))
    cell = keys["cell"]
    order = np.argsort(cell, kind="mergesort")
    cs = cell[order]
    starts = np.flatnonzero(np.r_[True, cs[1:] != cs[:-1]])
    merged = np.empty((len(starts), rank), dtype=np.float32)
    for j in range(rank):
        col = tops[order, j]
        col = np.where(np.isfinite(col), col, -np.inf)
        merged[:, j] = np.maximum.reduceat(col, starts)
    ranks = np.arange(rank, dtype=np.int64)
    last = np.where(np.isfinite(merged), ranks[None, :], -1).max(axis=1)
    z = np.full(len(starts), np.nan, dtype=np.float32)
    has = last >= 0
    z[has] = merged[np.arange(len(starts))[has], last[has]]
    keep = np.isfinite(z)
    if row_mask is not None:
        inside = np.logical_or.reduceat(
            np.asarray(row_mask, dtype=bool)[order], starts)
        keep &= inside
    cell_u = cs[starts]
    ix = (cell_u >> (post._AXIS_BITS * 2)) - post._BIAS
    iy = ((cell_u >> post._AXIS_BITS) & post._AXIS_MASK) - post._BIAS
    keep &= np.isfinite(ix) & np.isfinite(iy)
    return ix[keep], iy[keep], z[keep]


def _corridor_row_mask(keys, corridor):
    """Per-triple mask for the current trajectory corridor (or None = keep)."""
    if corridor is None or len(keys) == 0 or not corridor.enabled:
        return None
    uniq = np.unique(keys["coarse"])
    gx = ((uniq >> 21) - _COARSE_BIAS).tolist()
    gy = ((uniq & _COARSE_MASK) - _COARSE_BIAS).tolist()
    cells = corridor._cells
    inside = np.fromiter(((a, b) in cells for a, b in zip(gx, gy)),
                         dtype=bool, count=len(uniq))
    return inside[np.searchsorted(uniq, keys["coarse"])]


def _live_corridor(session, args):
    """Build the corridor from the already-written odometry CSVs."""
    if args.corridor_radius <= 0.0:
        return None
    try:
        _t, traj_xyz, _files = post.load_trajectory(session)
    except Exception:
        return None
    if not len(traj_xyz):
        return None
    corridor = dem_service.TrajectoryCorridor(
        radius=args.corridor_radius, cell=args.corridor_cell)
    corridor.add(traj_xyz[:, :2])
    return corridor


def _rasterize_preview(ix, iy, z, resolution, max_cells=LIVE_MAX_CELLS):
    """Rasterise preview cells into a regular grid, coarsening if needed."""
    if len(ix) == 0:
        return None
    ix = np.asarray(ix, dtype=np.int64)
    iy = np.asarray(iy, dtype=np.int64)
    res = float(resolution)
    ix0 = int(ix.min())
    iy0 = int(iy.min())
    w = int(ix.max()) - ix0 + 1
    h = int(iy.max()) - iy0 + 1
    if w * h > max_cells:
        factor = int(math.ceil(math.sqrt((w * h) / float(max_cells))))
        factor = max(factor, 2)
        ix = np.floor_divide(ix, factor)
        iy = np.floor_divide(iy, factor)
        res *= factor
        ix0 = int(ix.min())
        iy0 = int(iy.min())
        w = int(ix.max()) - ix0 + 1
        h = int(iy.max()) - iy0 + 1
    heights = np.full((h, w), -np.inf, dtype=np.float32)
    np.maximum.at(heights, (iy - iy0, ix - ix0), z.astype(np.float32))
    heights[~np.isfinite(heights)] = np.nan
    return {
        "origin_x": float(ix0) * res,
        "origin_y": float(iy0) * res,
        "resolution": float(res),
        "width": int(w),
        "height": int(h),
        "heights": heights,
    }


def _live_paths(args, state_dir):
    out = getattr(args, "live_out", None)
    if out:
        path = os.path.abspath(os.path.expanduser(out))
    else:
        path = os.path.join(state_dir, LIVE_FILENAME)
    meta_path = os.path.splitext(path)[0] + ".json"
    return path, meta_path


def _atomic_write_bytes(path, data):
    tmp = "%s.tmp.%d" % (path, os.getpid())
    try:
        with open(tmp, "wb") as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
        _fsync_dir(os.path.dirname(path) or ".")
    finally:
        if os.path.exists(tmp):
            try:
                os.unlink(tmp)
            except Exception:
                pass


def write_live_snapshot(session, args, state, meta, state_dir, live=None,
                        cells=None, reason="chunk"):
    """Publish the current DSM preview for the dashboard (best effort).

    Never raises: a preview failure must not disturb the recording or the
    final DSM.  ``cells`` lets finalization publish the exact final surface.
    """
    live = live if live is not None else {}
    now = time.time()
    interval = float(live.get("interval", 0.0))
    if reason == "chunk" and interval > 0.0 and \
            now - float(live.get("last", 0.0)) < interval:
        return False
    live["last"] = now
    try:
        if cells is not None:
            ix, iy, z = cells
        else:
            keys, tops, _counts = state
            corridor = _live_corridor(session, args)
            row_mask = _corridor_row_mask(keys, corridor)
            ix, iy, z = _preview_cell_xyz(keys, tops, args.cell_rank,
                                          row_mask=row_mask)
        grid = _rasterize_preview(ix, iy, z, args.resolution)
        if grid is None or grid["width"] * grid["height"] <= 0:
            return False
        height_bytes = grid["heights"].astype(np.float32).tobytes()
        payload = protocol.dem_patch(
            grid["origin_x"], grid["origin_y"], grid["resolution"],
            grid["width"], grid["height"], 0, 0,
            grid["width"], grid["height"], LIVE_NODATA, height_bytes,
            full=True)
        path, meta_path = _live_paths(args, state_dir)
        _atomic_write_bytes(path, payload)
        finite = grid["heights"][np.isfinite(grid["heights"])]
        info = {
            "schema": LIVE_SCHEMA,
            "session_dir": session,
            "updated_utc": _iso_utc(),
            "reason": reason,
            "rev": int(live.get("rev", 0)) + 1,
            "chunks_processed": len(meta.get("processed", {})),
            "total_points": int(meta.get("total_points", 0)),
            "cells": int(len(z)),
            "raster_pixels": int(grid["width"] * grid["height"]),
            "bytes": int(len(payload)),
            "grid": {
                "origin_x": grid["origin_x"],
                "origin_y": grid["origin_y"],
                "resolution": grid["resolution"],
                "width": grid["width"],
                "height": grid["height"],
            },
            "elevation": {
                "min": float(finite.min()) if finite.size else None,
                "max": float(finite.max()) if finite.size else None,
                "median": float(np.median(finite)) if finite.size else None,
            },
            "approximate": True,
            "note": ("Live preview from the incremental state; the final "
                     "GeoTIFF applies the exact corridor, voxel filter and "
                     "rank merge."),
        }
        live["rev"] = info["rev"]
        _atomic_write_json(meta_path, info)
        if live.get("log_next", True):
            wlog("live preview: %d cells in %dx%d @ %.2f m -> %d bytes (%s)"
                 % (info["cells"], grid["width"], grid["height"],
                    grid["resolution"], info["bytes"], path))
            live["log_next"] = False
        return True
    except Exception as exc:
        if not live.get("failed"):
            live["failed"] = True
            wlog("WARNING: live DSM preview unavailable: %s" % exc)
        return False


def list_complete_chunks(session):
    """Return [(chunk_id, info)] for index.csv rows with status=complete."""
    index_path = os.path.join(session, "index.csv")
    if not os.path.isfile(index_path):
        return []
    result = []
    with open(index_path, "r") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            status = (row.get("status") or "").strip().lower()
            if status != "complete":
                continue
            try:
                num = int(float(row.get("chunk", "")))
                chunk_id = "%04d" % num
            except Exception:
                continue
            pcd_name = "chunk_%s.pcd" % chunk_id
            pcd_path = os.path.join(session, pcd_name)
            odom_path = os.path.join(session, "chunk_%s_odom.csv" % chunk_id)
            # Closed chunk only: the PCD is renamed from .tmp before the
            # index row is written; also require the odometry file.
            if pcd_path.endswith(".tmp") or \
                    not os.path.isfile(pcd_path) or \
                    os.path.exists(pcd_path + ".tmp") or \
                    not os.path.isfile(odom_path):
                continue
            result.append((chunk_id, {
                "pcd": pcd_name,
                "index_points": row.get("points", ""),
                "status": status,
            }))
    result.sort(key=lambda item: item[0])
    return result


def _write_status(state_dir, status):
    try:
        _atomic_write_json(os.path.join(state_dir, STATUS_FILENAME), status)
    except Exception as exc:
        wlog("WARNING: could not write worker status: %s" % exc)


def _process_pending(session, args, state_dir, state, meta, status,
                     finalizing=False, live=None):
    """Process every currently complete chunk not yet recorded in state.

    Only chunks with a flushed index.csv row whose status is ``complete`` and
    whose PCD/odometry files are closed are considered.  An active .tmp chunk
    is never opened.  During recording a read/parse error is logged and that
    chunk is retried on the next poll; finalization raises so the caller can
    report the failure and fall back to the batch tool.
    """
    keys, tops, counts = state
    complete = list_complete_chunks(session)
    for chunk_id, info in complete:
        if chunk_id in meta["processed"]:
            continue
        pcd_path = os.path.join(session, info["pcd"])
        status["phase"] = "processing"
        status["last_chunk"] = chunk_id
        status["updated_utc"] = _iso_utc()
        _write_status(state_dir, status)
        t0 = time.time()
        try:
            new_keys, new_tops, new_counts, npoints = summarize_chunk(
                pcd_path, args.resolution, args.corridor_cell,
                args.voxel, args.cell_rank)
        except Exception as exc:
            msg = "chunk %s failed to process: %s" % (chunk_id, exc)
            if finalizing:
                raise RuntimeError(msg)
            wlog("ERROR: %s (will retry)" % msg)
            time.sleep(max(args.poll_seconds, 1.0))
            continue
        t_read = time.time() - t0
        t1 = time.time()
        keys, tops, counts = merge_state(
            keys, tops, counts, new_keys, new_tops, new_counts,
            args.cell_rank)
        t_merge = time.time() - t1
        meta["processed"][chunk_id] = {
            "pcd": info["pcd"],
            "points": int(npoints),
            "bytes": int(os.path.getsize(pcd_path)),
            "processed_utc": _iso_utc(),
        }
        meta["total_points"] = int(meta.get("total_points", 0)) + int(npoints)
        meta["updated_utc"] = _iso_utc()
        t_save = save_state(state_dir, keys, tops, counts, meta)
        status["chunks_processed"] = len(meta["processed"])
        status["state_triples"] = int(len(keys))
        try:
            status["state_bytes"] = int(os.path.getsize(
                os.path.join(state_dir, STATE_FILENAME)))
        except Exception:
            status["state_bytes"] = 0
        status["total_points"] = int(meta["total_points"])
        timing = status.setdefault("timing", {})
        timing["chunk_read_s"] = timing.get("chunk_read_s", 0.0) + t_read
        timing["chunk_merge_s"] = timing.get("chunk_merge_s", 0.0) + t_merge
        timing["chunk_save_s"] = timing.get("chunk_save_s", 0.0) + t_save
        timing["chunk_processing_s"] = (
            timing.get("chunk_processing_s", 0.0) + (time.time() - t0))
        timing["active_s"] = (
            timing.get("chunk_processing_s", 0.0) +
            timing.get("finalize_s", 0.0))
        status["updated_utc"] = _iso_utc()
        _write_status(state_dir, status)
        wlog("chunk %s: %d points -> %d chunk triples; state %d "
             "triples / %d pts / %.2f MB; read %.2fs merge %.2fs "
             "save %.2fs"
             % (chunk_id, npoints, len(new_keys), len(keys),
                int(meta["total_points"]),
                status.get("state_bytes", 0) / 1048576.0,
                t_read, t_merge, t_save))
        if getattr(args, "live_snapshot", True):
            write_live_snapshot(session, args, (keys, tops, counts), meta,
                                state_dir, live=live, reason="chunk")
    return (keys, tops, counts)

def _finalize_outputs(session, args, state, meta, state_dir, status,
                      live=None):
    """Final global corridor/voxel/cell merge + georeference + outputs."""
    keys, tops, counts = state
    t_start = time.time()
    processed = sorted(meta["processed"].keys())
    chunk_files = [os.path.join(session, meta["processed"][cid]["pcd"])
                   for cid in processed]
    if not chunk_files:
        raise RuntimeError("no processed chunks in incremental state")
    traj_t, traj_xyz, odom_files = post.load_trajectory(session)
    corridor = dem_service.TrajectoryCorridor(radius=args.corridor_radius,
                                              cell=args.corridor_cell)
    if len(traj_xyz):
        corridor.add(traj_xyz[:, :2])
    else:
        corridor.add(np.zeros((1, 3), dtype=np.float64))
    post.log("trajectory: %d odom rows in %d files; corridor %s"
             % (len(traj_xyz), odom_files,
                "enabled (%.1f m)" % args.corridor_radius
                if corridor.enabled else "disabled"))
    post.log("incremental state: %d processed chunks, %d triples, "
             "%d total points"
             % (len(chunk_files), len(keys), int(meta["total_points"])))

    # Final trajectory corridor membership applied per stored coarse cell.
    if len(keys) == 0:
        raise RuntimeError("no surface cells survived the corridor/voxel "
                           "filters")
    uniq_coarse = np.unique(keys["coarse"])
    if corridor.enabled:
        gx = ((uniq_coarse >> 21) - _COARSE_BIAS).tolist()
        gy = ((uniq_coarse & _COARSE_MASK) - _COARSE_BIAS).tolist()
        cells = corridor._cells
        inside_unique = np.fromiter(
            ((a, b) in cells for a, b in zip(gx, gy)),
            dtype=bool, count=len(uniq_coarse))
    else:
        inside_unique = np.ones(len(uniq_coarse), dtype=bool)
    row_pos = np.searchsorted(uniq_coarse, keys["coarse"])
    row_inside = inside_unique[row_pos]
    sel_keys = keys[row_inside]
    sel_tops = tops[row_inside]
    sel_counts = counts[row_inside]
    corridor_points = int(sel_counts.sum()) if len(sel_counts) else 0
    total_points = int(meta["total_points"])

    use_voxel_filter = (args.voxel > 0.0 and args.min_neighbors > 1)
    if use_voxel_filter and len(sel_keys):
        occupied = np.unique(sel_keys["vox"])
        neighbor_counts = post._neighbour_counts(occupied)
        pos = np.searchsorted(occupied, sel_keys["vox"])
        pos = np.clip(pos, 0, len(occupied) - 1)
        vox_counts = neighbor_counts[pos]
        keep_mask = vox_counts >= args.min_neighbors
    elif use_voxel_filter:
        occupied = np.zeros(0, dtype=np.int64)
        keep_mask = np.zeros(len(sel_keys), dtype=bool)
    else:
        occupied = np.zeros(0, dtype=np.int64)
        keep_mask = np.ones(len(sel_keys), dtype=bool)
    occupied_voxels = int(len(occupied)) if use_voxel_filter else 0
    noise_kept = int(sel_counts[keep_mask].sum()) if len(sel_keys) else 0
    noise_rejected = int(corridor_points - noise_kept)
    post.log("voxels: %d occupied at %.2f m%s"
             % (occupied_voxels, args.voxel,
                "" if use_voxel_filter else " (noise filter disabled)"))

    kept_keys = sel_keys["cell"][keep_mask]
    kept_tops = sel_tops[keep_mask]
    if len(kept_keys) == 0:
        raise RuntimeError("no surface cells survived the corridor/voxel "
                           "filters")
    cell_keys, cell_top = post.merge_cell_tops(
        [kept_keys], [kept_tops], args.cell_rank)
    valid = np.isfinite(cell_top[:, args.cell_rank - 1])
    if not valid.any():
        raise RuntimeError("no surface cells survived the corridor/voxel "
                           "filters")
    cell_keys = cell_keys[valid]
    cell_z = cell_top[valid, args.cell_rank - 1].astype(np.float64)
    ix = (cell_keys >> (post._AXIS_BITS * 2)) - post._BIAS
    iy = ((cell_keys >> post._AXIS_BITS) & post._AXIS_MASK) - post._BIAS
    post.log("DSM cells: %d valid (rank %d of %d per-cell points kept)"
             % (len(cell_z), args.cell_rank, args.cell_rank))
    surface = {
        "traj_t": traj_t,
        "traj_xyz": traj_xyz,
        "odom_files": odom_files,
        "chunk_files": chunk_files,
        "total_points": total_points,
        "corridor_points": corridor_points,
        "noise_kept": noise_kept,
        "noise_rejected": noise_rejected,
        "occupied_voxels": occupied_voxels,
        "cell_ix": ix,
        "cell_iy": iy,
        "cell_z": cell_z,
    }
    if getattr(args, "live_snapshot", True):
        # Publish the exact final surface (same cells as the GeoTIFF) so the
        # dashboard stops on the finished product instead of the preview.
        write_live_snapshot(session, args, state, meta, state_dir, live=live,
                            cells=(ix, iy, cell_z), reason="final")
    return _write_outputs(session, args, surface, meta, state_dir, status,
                          t_start)


def _write_outputs(session, args, surface, meta, state_dir, status,
                   t_start):
    """Same outputs/JSON schema as tools/post_record_dsm.py main()."""
    log_path = os.path.join(session, args.out_prefix + ".log")
    try:
        post._LOG_HANDLE = open(log_path, "w")
    except Exception as exc:
        post._LOG_HANDLE = None
        post.log("WARNING: could not open log %s: %s" % (log_path, exc))
    started = time.time()
    post.log("session: %s" % session)
    post.log("incremental: %d chunks from state"
             % len(meta.get("processed", {})))
    try:
        geo = post.georeference(session, surface, args)
        raster, e0, n_top, width, height = post.rasterize_utm(
            surface, geo, args.resolution)
        valid_pix = raster != np.float32(post.NODATA)
        valid_vals = raster[valid_pix].astype(np.float64)
        if len(valid_vals) == 0:
            raise RuntimeError("georeferenced raster has no valid cells")
        citation = (
            "WGS 84 / UTM zone %d%s (EPSG:%d); DSM surface heights in metres "
            "above mean sea level (NMEA GGA altitude); pixel %.2f m; "
            "post-record processed from %d SLAM chunks / %d GPS fixes"
            % (geo["zone"], "N" if geo["epsg"] < 32700 else "S",
               geo["epsg"], args.resolution,
               len(surface["chunk_files"]), geo["gps_fixes"]))
        out_tif = os.path.join(session, args.out_prefix + ".tif")
        out_json = os.path.join(session, args.out_prefix + ".json")
        post.log("raster: %dx%d px at %.2f m (origin E %.3f, N %.3f), "
                 "%d valid cells, elevation %.3f..%.3f m"
                 % (width, height, args.resolution, e0, n_top,
                    len(valid_vals), float(valid_vals.min()),
                    float(valid_vals.max())))
        post.write_georeferenced_geotiff(
            out_tif, raster, e0, n_top, args.resolution, geo["epsg"],
            citation)
        shape, tags = post.read_geotiff_info(out_tif)
        if tuple(shape[:2]) != (height, width):
            raise RuntimeError(
                "GeoTIFF read-back shape mismatch: %s vs %s"
                % (shape, (height, width)))
        previews = {"top": None, "isometric": None,
                    "metadata_embedded": False}
        try:
            previews = post.write_dsm_previews(
                session, args.out_prefix, raster, e0, n_top,
                args.resolution, geo, citation, out_tif, out_json)
            post.log("wrote %s (%d bytes, %dx%d)"
                     % (previews["top"]["file"],
                        previews["top"]["bytes"],
                        previews["top"]["width_px"],
                        previews["top"]["height_px"]))
            post.log("wrote %s (%d bytes, %dx%d)"
                     % (previews["isometric"]["file"],
                        previews["isometric"]["bytes"],
                        previews["isometric"]["width_px"],
                        previews["isometric"]["height_px"]))
        except Exception as exc:
            post.log("WARNING: preview PNG generation failed: %s" % exc)
            geo["warnings"].append(
                "preview PNG generation failed: %s" % exc)
        elapsed = time.time() - started
        fit = geo["fit"]
        json_data = {
            "schema": post.SCHEMA,
            "created_utc": datetime.datetime.utcnow().strftime(
                "%Y-%m-%dT%H:%M:%SZ"),
            "session_dir": session,
            "elapsed_s": round(elapsed, 2),
            "inputs": {
                "chunk_pcd_files": len(surface["chunk_files"]),
                "odom_files": surface["odom_files"],
                "odom_rows": int(len(surface["traj_t"])),
                "points_total": int(surface["total_points"]),
                "gps_csv_rows": int(geo["gps_rows_raw"]),
                "gps_unique_fixes": int(geo["gps_fixes"]),
                "gps_matched_fixes": int(geo["gps_matched"]),
            },
            "parameters": {
                "resolution_m": args.resolution,
                "corridor_radius_m": args.corridor_radius,
                "corridor_cell_m": args.corridor_cell,
                "voxel_m": args.voxel,
                "min_neighbors": args.min_neighbors,
                "cell_rank": args.cell_rank,
                "gps_min_quality": args.gps_min_quality,
                "min_slam_motion_m": args.min_slam_motion,
                "max_fit_rms_m": args.max_fit_rms,
                "deg_heading": args.deg,
                "calibrated_default_heading_deg":
                    post.CALIBRATED_DEFAULT_HEADING_DEG,
                "surface": "dsm",
                "ground_classification": "none",
            },
            "counts": {
                "corridor_points": int(surface["corridor_points"]),
                "noise_rejected_points": int(surface["noise_rejected"]),
                "noise_kept_points": int(surface["noise_kept"]),
                "occupied_voxels": int(surface["occupied_voxels"]),
                "dsm_cells": int(len(surface["cell_z"])),
                "raster_pixels": int(width * height),
                "raster_valid_pixels": int(valid_pix.sum()),
                "raster_nodata_pixels": int((~valid_pix).sum()),
            },
            "crs": {
                "model": "WGS 84 / UTM",
                "datum": "WGS 84",
                "epsg": int(geo["epsg"]),
                "utm_zone": int(geo["zone"]),
                "hemisphere": "N" if geo["epsg"] < 32700 else "S",
                "units": "metre",
                "geotiff_raster_type": "PixelIsArea",
                "vertical_datum": fit["vertical_datum"],
            },
            "elevation": {
                "units": "m",
                "datum": "MSL (NMEA GGA altitude)",
                "min_m": float(valid_vals.min()),
                "median_m": float(np.median(valid_vals)),
                "p99_m": float(np.percentile(valid_vals, 99)),
                "max_m": float(valid_vals.max()),
                "nodata": float(post.NODATA),
            },
            "bounds_utm": {
                "origin_easting_m": float(e0),
                "origin_northing_top_m": float(n_top),
                "west_m": float(e0),
                "east_m": float(e0 + width * args.resolution),
                "north_m": float(n_top),
                "south_m": float(n_top - height * args.resolution),
                "pixel_width_m": float(args.resolution),
                "rows": int(height),
                "cols": int(width),
            },
            "georeferencing": fit,
            "georeferencing_notes": geo["notes"],
            "warnings": geo["warnings"],
            "outputs": {
                "geotiff": os.path.basename(out_tif),
                "metadata": os.path.basename(out_json),
                "log": os.path.basename(log_path),
                "log_written": post._LOG_HANDLE is not None,
                "geotiff_bytes": int(os.path.getsize(out_tif)),
                "geotiff_tags_present": sorted(tags.keys()),
            },
        }
        if previews.get("top"):
            json_data["outputs"].update({
                "preview_top": previews["top"]["file"],
                "preview_top_bytes": previews["top"]["bytes"],
                "preview_top_px": [previews["top"]["width_px"],
                                   previews["top"]["height_px"]],
                "preview_isometric": previews["isometric"]["file"],
                "preview_isometric_bytes": previews["isometric"]["bytes"],
                "preview_isometric_px": [
                    previews["isometric"]["width_px"],
                    previews["isometric"]["height_px"]],
                "preview_vertical_exaggeration":
                    previews["isometric"]["vertical_exaggeration"],
                "preview_isometric_triangles":
                    previews["isometric"]["mesh_triangles"],
                "preview_metadata_embedded":
                    bool(previews.get("metadata_embedded")),
            })
        with open(out_json, "w") as handle:
            json.dump(json_data, handle, indent=2, sort_keys=True)
            handle.write("\n")
        post.log("wrote %s (%d bytes)"
                 % (out_tif, json_data["outputs"]["geotiff_bytes"]))
        post.log("wrote %s" % out_json)
        post.log("done in %.1f s: %d cells, EPSG:%d, georef=%s (%s), "
                 "warnings=%d"
                 % (elapsed, len(surface["cell_z"]), geo["epsg"],
                    fit["mode"], fit["quality"], len(geo["warnings"])))
        status["outputs"] = {
            "geotiff": os.path.basename(out_tif),
            "metadata": os.path.basename(out_json),
            "preview_top": os.path.basename(
                os.path.join(session, args.out_prefix + "_top.png")),
            "preview_isometric": os.path.basename(
                os.path.join(session, args.out_prefix + "_iso.png")),
            "geotiff_bytes": int(os.path.getsize(out_tif)),
        }
        return True
    except Exception as exc:
        post.log("ERROR: %s" % exc)
        import traceback
        tb = traceback.format_exc()
        print(tb)
        if post._LOG_HANDLE is not None:
            try:
                post._LOG_HANDLE.write(tb)
                post._LOG_HANDLE.flush()
            except Exception:
                pass
        status["error"] = str(exc)
        return False
    finally:
        if post._LOG_HANDLE is not None:
            try:
                post._LOG_HANDLE.close()
            except Exception:
                pass
            post._LOG_HANDLE = None


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Incremental georeferenced DSM worker/finalizer for a "
                    "standalone recording session (same output as "
                    "post_record_dsm.py).")
    parser.add_argument("session_dir",
                        help="recording session folder with chunk_*.pcd, "
                             "chunk_*_odom.csv, index.csv and gps.csv")
    parser.add_argument("--state-dir", default=None,
                        help="state folder (default <session>/.dsm_incremental)")
    parser.add_argument("--poll-seconds", type=float, default=1.0,
                        help="worker index.csv poll interval (default 1.0 s)")
    parser.add_argument("--once", action="store_true",
                        help="process currently complete chunks then exit "
                             "(no finalization)")
    parser.add_argument("--finalize", action="store_true",
                        help="drain complete chunks and finalize immediately "
                             "(do not wait for the FINALIZE flag)")
    # DSM parameters (identical defaults/semantics to post_record_dsm.py).
    parser.add_argument("--resolution", type=float, default=0.5,
                        help="DSM pixel size in metres (default 0.5)")
    parser.add_argument("--corridor-radius", type=float, default=30.0,
                        help="trajectory corridor radius (default 30 m; "
                             "0 disables)")
    parser.add_argument("--corridor-cell", type=float, default=5.0,
                        help="corridor lookup cell size (default 5 m)")
    parser.add_argument("--voxel", type=float, default=0.3,
                        help="noise-filter voxel size (default 0.3 m)")
    parser.add_argument("--min-neighbors", type=int, default=3,
                        help="minimum occupied 3x3x3 neighbours (default 3)")
    parser.add_argument("--cell-rank", type=int, default=3,
                        help="N-th highest point per cell (default 3)")
    parser.add_argument("--gps-min-quality", type=int, default=1,
                        help="minimum NMEA fix_quality (default 1)")
    parser.add_argument("--min-slam-motion", type=float, default=3.0,
                        help="minimum SLAM motion for GPS trajectory fit "
                             "(default 3 m)")
    parser.add_argument("--max-fit-rms", type=float, default=5.0,
                        help="maximum GPS/SLAM fit RMS in metres (default 5)")
    parser.add_argument("--deg", type=post.parse_deg_value, default=None,
                        metavar="DEG",
                        help="compass heading of LiDAR forward clockwise "
                             "from true north (same as post_record_dsm.py). "
                             "Omit or pass 0 for the calibrated default "
                             "(%.0f deg) when GPS/SLAM motion cannot recover "
                             "the heading."
                             % post.CALIBRATED_DEFAULT_HEADING_DEG)
    parser.add_argument("--out-prefix", default="dsm_geo",
                        help="output basename in the session folder "
                             "(default dsm_geo)")
    parser.add_argument("--live-out", default=None,
                        help="write the live preview snapshot here "
                             "(default <state-dir>/%s; the JSON sidecar "
                             "uses the same basename)" % LIVE_FILENAME)
    parser.add_argument("--no-live-snapshot", dest="live_snapshot",
                        action="store_false",
                        help="do not write the dashboard live preview "
                             "snapshot")
    parser.add_argument("--live-snapshot-seconds", type=float, default=2.0,
                        help="minimum seconds between preview writes during "
                             "recording (default 2.0; final always writes)")
    parser.set_defaults(live_snapshot=True)
    parser.add_argument("--quiet", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.resolution <= 0:
        parser.error("--resolution must be > 0")
    if args.corridor_radius < 0:
        parser.error("--corridor-radius must be >= 0")
    if args.corridor_cell <= 0:
        parser.error("--corridor-cell must be > 0")
    if args.voxel < 0:
        parser.error("--voxel must be >= 0")
    if args.min_neighbors < 1:
        parser.error("--min-neighbors must be >= 1")
    if args.cell_rank < 1 or args.cell_rank > 20:
        parser.error("--cell-rank must be between 1 and 20")
    if args.min_slam_motion < 0 or args.max_fit_rms <= 0:
        parser.error("invalid motion/fit threshold")
    if args.poll_seconds <= 0:
        parser.error("--poll-seconds must be > 0")
    if not args.out_prefix or "/" in args.out_prefix:
        parser.error("--out-prefix must be a plain file basename")
    if args.live_out is not None and not args.live_out.strip():
        parser.error("--live-out must not be empty")
    if args.live_snapshot_seconds < 0:
        parser.error("--live-snapshot-seconds must be >= 0")
    return args


def _signal_handler(signum, _frame):
    global _STOP
    if signum == signal.SIGINT:
        # Never let a terminal Ctrl+C abort the worker before shutdown_all
        # signals FINALIZE.
        return
    if hasattr(signal, "SIGHUP") and signum == signal.SIGHUP:
        # Terminal/session closed: stop the watcher without finalizing; saved
        # state is preserved for a later --finalize resume.
        wlog("SIGHUP received; stopping after current step (state preserved)")
        _STOP = True
        return
    _STOP = True
    wlog("signal %d received; stopping after current step" % signum)


def run(args):
    session = os.path.abspath(os.path.expanduser(args.session_dir))
    if not os.path.isdir(session):
        print("incremental_dsm: session folder not found: %s" % session,
              file=sys.stderr)
        return 2
    state_dir = args.state_dir or os.path.join(session, STATE_DIRNAME)
    state_dir = os.path.abspath(os.path.expanduser(state_dir))
    os.makedirs(state_dir, exist_ok=True)
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, _signal_handler)

    try:
        keys, tops, counts, meta = load_state(state_dir)
    except Exception as exc:
        wlog("ERROR: could not load state %s: %s" % (
            os.path.join(state_dir, STATE_FILENAME), exc))
        return 1
    if meta is None:
        meta = empty_meta(args, session)
    else:
        if meta.get("schema") != STATE_SCHEMA:
            wlog("ERROR: unexpected state schema %s" % meta.get("schema"))
            return 1
        try:
            _check_state_params(meta, args)
        except Exception as exc:
            wlog("ERROR: %s" % exc)
            return 1
        if not meta.get("processed"):
            meta = empty_meta(args, session)
        if len(tops.shape) != 2 or tops.shape[1] < args.cell_rank:
            wlog("ERROR: state top-rank shape %s is incompatible with "
                 "--cell-rank %d" % (tops.shape, args.cell_rank))
            return 1
        if tops.shape[1] != args.cell_rank:
            # Keep earlier ranks; pad/truncate is not expected because the
            # parameter check above rejects a different cell_rank.
            wlog("ERROR: state cell_rank mismatch")
            return 1

    started_epoch = time.time()
    status = {
        "schema": "incremental_dsm_status/1",
        "session_dir": session,
        "state_dir": state_dir,
        "worker_pid": os.getpid(),
        "mode": ("once" if args.once else
                 ("finalize" if args.finalize else "watch")),
        "started_utc": _iso_utc(),
        "updated_utc": _iso_utc(),
        "phase": "starting",
        "chunks_processed": len(meta.get("processed", {})),
        "state_triples": int(len(keys)),
        "total_points": int(meta.get("total_points", 0)),
        "state_bytes": 0,
        "success": False,
        "error": None,
        "timing": {"active_s": 0.0},
    }
    try:
        status["state_bytes"] = int(os.path.getsize(
            os.path.join(state_dir, STATE_FILENAME)))
    except Exception:
        pass
    _write_status(state_dir, status)

    flag_path = os.path.join(state_dir, FINALIZE_FILENAME)
    wlog("worker started pid=%d session=%s state=%s chunks=%d triples=%d "
         "mode=%s" % (os.getpid(), session, state_dir,
                      len(meta.get("processed", {})), len(keys),
                      status["mode"]))
    state = (keys, tops, counts)
    live = {
        "last": 0.0,
        "rev": 0,
        "interval": float(getattr(args, "live_snapshot_seconds", 0.0) or 0.0),
        "log_next": True,
        "failed": False,
    }
    if getattr(args, "live_snapshot", True) and len(meta.get("processed", {})):
        # A restarted worker (or --finalize from saved state) publishes the
        # surface it already has before touching any new chunk.
        write_live_snapshot(session, args, state, meta, state_dir, live=live,
                            reason="resume")

    # Main watch/processing loop.
    last_wait_log = 0.0
    try:
        while True:
            if args.finalize or os.path.isfile(flag_path):
                # Drain every complete chunk (including any that closed while
                # the flag was being written) with errors fatal, then finalize.
                while True:
                    before = len(meta["processed"])
                    state = _process_pending(session, args, state_dir, state,
                                             meta, status, finalizing=True,
                                             live=live)
                    if len(meta["processed"]) == before:
                        break
                break
            state = _process_pending(session, args, state_dir, state, meta,
                                     status, finalizing=False, live=live)
            keys, tops, counts = state
            if args.once:
                status["phase"] = "once_done"
                status["success"] = True
                status["finished_utc"] = _iso_utc()
                status["timing"]["wall_s"] = time.time() - started_epoch
                _record_rusage(status)
                _write_status(state_dir, status)
                wlog("--once done: %d chunks processed, state %d triples "
                     "%.2f MB" % (len(meta["processed"]), len(keys),
                                  status.get("state_bytes", 0) / 1048576.0))
                return 0
            if os.path.isfile(flag_path):
                # Finalize on the next loop iteration (no sleep here).
                continue
            if _STOP:
                wlog("stopping without finalizing (state preserved)")
                status["phase"] = "stopped"
                status["success"] = False
                status["finished_utc"] = _iso_utc()
                _write_status(state_dir, status)
                return 1
            now = time.time()
            if now - last_wait_log > 60.0 and not meta["processed"]:
                last_wait_log = now
                wlog("waiting for complete chunks (index.csv rows with "
                     "status=complete)")
            time.sleep(args.poll_seconds)

        # Finalize path: state already holds every complete chunk.
        status["phase"] = "finalizing"
        status["updated_utc"] = _iso_utc()
        _write_status(state_dir, status)
        keys, tops, counts = state
        meta["updated_utc"] = _iso_utc()
        # Persist the final processed list (no-op if already saved); include
        # this save in the finalize timing.
        t_fin = time.time()
        save_state(state_dir, keys, tops, counts, meta)
        ok = _finalize_outputs(session, args, state, meta, state_dir,
                               status, live=live)
        t_fin = time.time() - t_fin
        timing = status.setdefault("timing", {})
        timing["finalize_s"] = t_fin
        timing["active_s"] = (
            timing.get("chunk_processing_s", 0.0) + t_fin)
        timing["total_dsm_s"] = timing["active_s"]
        status["chunks_processed"] = len(meta["processed"])
        status["state_triples"] = int(len(keys))
        try:
            status["state_bytes"] = int(os.path.getsize(
                os.path.join(state_dir, STATE_FILENAME)))
        except Exception:
            pass
        status["finished_utc"] = _iso_utc()
        status["timing"]["wall_s"] = time.time() - started_epoch
        _record_rusage(status)
        if not ok:
            status["phase"] = "failed"
            status["success"] = False
            if not status.get("error"):
                status["error"] = "finalization failed"
            _write_status(state_dir, status)
            wlog("finalization FAILED: %s" % status.get("error"))
            return 1
        status["phase"] = "done"
        status["success"] = True
        _write_status(state_dir, status)
        wlog("finalization complete: %d chunks, total DSM time %.2f s "
             "(chunks %.2f s + finalize %.2f s); state %d triples %.2f MB"
             % (len(meta["processed"]),
                timing.get("total_dsm_s", 0.0),
                timing.get("chunk_processing_s", 0.0), t_fin,
                len(keys), status.get("state_bytes", 0) / 1048576.0))
        return 0
    except Exception as exc:
        import traceback
        tb = traceback.format_exc()
        wlog("ERROR: %s" % exc)
        print(tb)
        status["phase"] = "failed"
        status["success"] = False
        status["error"] = str(exc)
        status["finished_utc"] = _iso_utc()
        status["timing"]["wall_s"] = time.time() - started_epoch
        _record_rusage(status)
        _write_status(state_dir, status)
        return 1


def _record_rusage(status):
    try:
        ru = resource.getrusage(resource.RUSAGE_SELF)
        status["cpu_user_s"] = round(ru.ru_utime, 3)
        status["cpu_sys_s"] = round(ru.ru_stime, 3)
        status["max_rss_kb"] = int(ru.ru_maxrss)
    except Exception:
        pass


def main(argv=None):
    args = parse_args(argv)
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
