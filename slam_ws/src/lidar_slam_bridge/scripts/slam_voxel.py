#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Voxel de-duplication for the SLAM global-map exporter.

The exporter must send only points that were never sent before.  The original
implementation walked every point in Python (``xrange(count)`` with float() and
math.floor() per point), which dominated the per-scan cost on a 20k-point cloud.
Everything that can be expressed as array maths now runs in numpy; only the
"is this voxel already known" test remains a Python loop, over the unique voxels
of each tile instead of over every point.

Kept separate from ``slam_web_bridge.py`` (which imports rospy) so the packing
can be unit-tested and benchmarked without a ROS master.

Keys follow ``webapp/protocol.py``: a tile is (tx,ty,tz) in tile units and a
voxel key is 21 bits per axis.
"""

import numpy as np

AXIS_BITS = 21
AXIS_MASK = (1 << AXIS_BITS) - 1
TILE_OFFSET = 1 << 20  # tiles further than ~20 km from origin are dropped


def _pack(a, b, c):
    return ((a.astype(np.int64) << (AXIS_BITS * 2)) |
            (b.astype(np.int64) << AXIS_BITS) |
            c.astype(np.int64))


class PackResult(object):
    __slots__ = ("tiles", "new_voxels", "dropped")

    def __init__(self, tiles, new_voxels, dropped):
        self.tiles = tiles
        self.new_voxels = new_voxels
        self.dropped = dropped


def pack_new_voxels(xs, ys, zs, intensity, voxel, tile_size, limit, max_tiles,
                    max_voxels, tiles):
    """Return newly seen points grouped per tile.

    ``tiles`` is the exporter's persistent ``{(tx,ty,tz): set(voxel_key)}``
    state; it is updated in place.  The result carries a list of
    ``((tx,ty,tz), packed_float32_xyzi_bytes)`` in deterministic (sorted tile)
    order, plus the number of newly added voxels and the number of dropped
    points.
    """
    count = len(xs)
    if count == 0:
        return PackResult([], 0, 0)

    x = np.asarray(xs, dtype=np.float64)
    y = np.asarray(ys, dtype=np.float64)
    z = np.asarray(zs, dtype=np.float64)
    finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    if not finite.all():
        x = x[finite]
        y = y[finite]
        z = z[finite]
        intensity = np.asarray(intensity)[finite]
        if x.shape[0] == 0:
            return PackResult([], 0, 0)

    ix = np.floor(x / voxel).astype(np.int64)
    iy = np.floor(y / voxel).astype(np.int64)
    iz = np.floor(z / voxel).astype(np.int64)
    inside = ((np.abs(ix) <= limit) & (np.abs(iy) <= limit) &
              (np.abs(iz) <= limit))
    dropped = 0
    if not inside.all():
        dropped += int(x.shape[0] - inside.sum())
        x, y, z = x[inside], y[inside], z[inside]
        ix, iy, iz = ix[inside], iy[inside], iz[inside]
        intensity = np.asarray(intensity)[inside]
        if x.shape[0] == 0:
            return PackResult([], 0, dropped)

    tx = np.floor(x / tile_size).astype(np.int64) + TILE_OFFSET
    ty = np.floor(y / tile_size).astype(np.int64) + TILE_OFFSET
    tz = np.floor(z / tile_size).astype(np.int64) + TILE_OFFSET
    voxel_key = _pack(ix & AXIS_MASK, iy & AXIS_MASK, iz & AXIS_MASK)
    tile_key = _pack(tx, ty, tz)

    # Unique (tile, voxel) pairs, keeping one representative point index.
    order = np.lexsort((voxel_key, tile_key))
    tile_key = tile_key[order]
    voxel_key = voxel_key[order]
    source = order
    first = np.ones(tile_key.shape[0], dtype=bool)
    first[1:] = ((tile_key[1:] != tile_key[:-1]) |
                 (voxel_key[1:] != voxel_key[:-1]))
    keep = np.nonzero(first)[0]
    tile_key = tile_key[keep]
    voxel_key = voxel_key[keep]
    source = source[keep]

    # Group boundaries: index range [start, end) belongs to one tile.
    boundaries = np.nonzero(tile_key[1:] != tile_key[:-1])[0] + 1
    starts = np.concatenate(([0], boundaries))
    ends = np.concatenate((boundaries, [tile_key.shape[0]]))

    values = np.empty((x.shape[0], 4), dtype=np.float32)
    values[:, 0] = x
    values[:, 1] = y
    values[:, 2] = z
    values[:, 3] = np.clip(np.asarray(intensity, dtype=np.float32), 0.0, 255.0)

    pending = []
    new_voxels = 0
    budget = None
    if max_voxels:
        budget = int(max_voxels) - sum(len(b) for b in tiles.values())
    for start, end in zip(starts.tolist(), ends.tolist()):
        key = int(tile_key[start])
        key3 = (int((key >> (AXIS_BITS * 2)) & AXIS_MASK) - TILE_OFFSET,
                int((key >> AXIS_BITS) & AXIS_MASK) - TILE_OFFSET,
                int(key & AXIS_MASK) - TILE_OFFSET)
        bucket = tiles.get(key3)
        if bucket is None:
            if len(tiles) >= max_tiles:
                dropped += end - start
                continue
            bucket = set()
            tiles[key3] = bucket
        keys = voxel_key[start:end]
        known = bucket
        novel = np.fromiter((k not in known for k in keys.tolist()),
                            dtype=bool, count=keys.shape[0])
        # Enforce the global voxel cap in insertion order.
        if budget is not None and int(novel.sum()) > budget:
            allowed = np.nonzero(novel)[0][:max(0, budget)]
            trimmed = np.zeros(novel.shape[0], dtype=bool)
            trimmed[allowed] = True
            dropped += int(novel.sum() - trimmed.sum())
            novel = trimmed
        if novel.any():
            picked = source[start:end][novel]
            bucket.update(keys[novel].tolist())
            new_voxels += int(novel.sum())
            if budget is not None:
                budget -= int(novel.sum())
            pending.append((key3, np.ascontiguousarray(
                values[picked], dtype="<f4").tobytes()))
    return PackResult(pending, new_voxels, dropped)
