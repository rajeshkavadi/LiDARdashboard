#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Voxel de-duplication for the SLAM global-map exporter.

The exporter must send only points that were never sent before.  The original
implementation walked every point in Python (``xrange(count)`` with float() and
math.floor() per point), which dominated the per-scan cost on a 20k-point cloud.
Everything that can be expressed as array maths now runs in numpy.

Storage (2026-12-09): each tile keeps a **sorted int64 array** of packed voxel
keys instead of a Python ``set`` of ints.  The old set cost roughly 60-80 bytes
per voxel (2,000,000 voxels ~= 130-160 MB); the array costs 8 bytes per voxel
(16 MB for the same map) and is searched with ``searchsorted``.  Insertion is a
single ``np.insert`` merge of the (already sorted) novelties into the (already
sorted) tile, so no full re-sort happens per voxel and no per-point Python loop
remains.

The capacity (``~max_voxels``, default 4,000,000) is enforced explicitly: when
it is reached, new voxels are still *counted as dropped* and the index raises a
one-shot ``capacity_hit`` flag so the caller can log a warning instead of
silently losing part of the map.

Kept separate from ``slam_web_bridge.py`` (which imports rospy) so the packing
can be unit-tested and benchmarked without a ROS master.

Keys follow ``webapp/protocol.py``: a tile is (tx,ty,tz) in tile units and a
voxel key is 21 bits per axis.
"""

import numpy as np

AXIS_BITS = 21
AXIS_MASK = (1 << AXIS_BITS) - 1
TILE_OFFSET = 1 << 20  # tiles further than ~20 km from origin are dropped

DEFAULT_MAX_VOXELS = 4000000
DEFAULT_MAX_TILES = 20000


def _pack(a, b, c):
    return ((a.astype(np.int64) << (AXIS_BITS * 2)) |
            (b.astype(np.int64) << AXIS_BITS) |
            c.astype(np.int64))


def _contains(sorted_keys, query):
    """Vectorised membership test of ``query`` in a sorted int64 array."""
    if sorted_keys.size == 0:
        return np.zeros(query.shape[0], dtype=bool)
    pos = np.searchsorted(sorted_keys, query)
    np.clip(pos, 0, sorted_keys.size - 1, out=pos)
    return sorted_keys[pos] == query


class VoxelIndex(object):
    """Per-tile sorted voxel-key store with an explicit global capacity.

    ``tiles`` maps ``(tx, ty, tz)`` to a sorted ``int64`` array of packed
    voxel keys.  Insertions are merged with ``np.insert`` (O(n) copy, no sort),
    membership is a ``searchsorted`` lookup.
    """

    def __init__(self, max_voxels=DEFAULT_MAX_VOXELS, max_tiles=DEFAULT_MAX_TILES):
        self.tiles = {}
        self.count = 0
        self.max_voxels = int(max_voxels) if max_voxels else 0
        self.max_tiles = int(max_tiles)
        self.capacity_hit = False

    # -- queries ----------------------------------------------------------
    def __len__(self):
        return len(self.tiles)

    def remaining(self):
        if not self.max_voxels:
            return None
        return max(0, self.max_voxels - self.count)

    def memory_bytes(self):
        """Bytes held by the key arrays themselves (the dominant term)."""
        return sum(int(bucket.nbytes) for bucket in self.tiles.values())

    # -- mutation ---------------------------------------------------------
    def summary(self):
        return {"voxels": self.count, "tiles": len(self.tiles),
                "key_bytes": self.memory_bytes(),
                "max_voxels": self.max_voxels or None,
                "capacity_hit": self.capacity_hit}

    def reset(self):
        self.tiles = {}
        self.count = 0
        self.capacity_hit = False


class PackResult(object):
    __slots__ = ("tiles", "new_voxels", "dropped", "capacity_hit")

    def __init__(self, tiles, new_voxels, dropped, capacity_hit=False):
        self.tiles = tiles
        self.new_voxels = new_voxels
        self.dropped = dropped
        self.capacity_hit = capacity_hit


def pack_new_voxels(xs, ys, zs, intensity, voxel, tile_size, limit, max_tiles,
                    max_voxels, index):
    """Return newly seen points grouped per tile.

    ``index`` is the exporter's persistent :class:`VoxelIndex`; it is updated
    in place and it owns the capacity configuration.  ``max_tiles`` and
    ``max_voxels`` remain in the signature for callers that pass them, but the
    index's own values are authoritative.  The result carries a list of
    ``((tx,ty,tz), packed_float32_xyzi_bytes)`` in deterministic (sorted tile)
    order, the number of newly added voxels and the number of dropped points.
    """
    if not isinstance(index, VoxelIndex):
        raise TypeError("index must be a VoxelIndex instance")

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
    budget = index.remaining()
    capacity_hit = False
    for start, end in zip(starts.tolist(), ends.tolist()):
        key = int(tile_key[start])
        key3 = (int((key >> (AXIS_BITS * 2)) & AXIS_MASK) - TILE_OFFSET,
                int((key >> AXIS_BITS) & AXIS_MASK) - TILE_OFFSET,
                int(key & AXIS_MASK) - TILE_OFFSET)
        bucket = index.tiles.get(key3)
        if bucket is None:
            if len(index.tiles) >= index.max_tiles:
                dropped += end - start
                continue
            bucket = np.zeros(0, dtype=np.int64)
        keys = voxel_key[start:end]
        novel = ~_contains(bucket, keys)
        if not novel.any():
            if bucket.size == 0:
                index.tiles[key3] = bucket
            continue
        if budget is not None and int(novel.sum()) > budget:
            # Capacity reached: keep what fits, count the rest as dropped and
            # let the caller warn once instead of losing them silently.
            allowed = np.nonzero(novel)[0][:max(0, budget)]
            trimmed = np.zeros(novel.shape[0], dtype=bool)
            trimmed[allowed] = True
            dropped += int(novel.sum() - trimmed.sum())
            novel = trimmed
            capacity_hit = True
        if not novel.any():
            continue
        picked = source[start:end][novel]
        new_keys = keys[novel]
        # Both arrays are sorted and the new keys are absent, so a single
        # np.insert merge keeps the tile sorted without a re-sort.
        positions = np.searchsorted(bucket, new_keys)
        index.tiles[key3] = np.insert(bucket, positions, new_keys)
        index.count += int(new_keys.shape[0])
        new_voxels += int(new_keys.shape[0])
        if budget is not None:
            budget -= int(new_keys.shape[0])
        pending.append((key3, np.ascontiguousarray(
            values[picked], dtype="<f4").tobytes()))
    if capacity_hit:
        index.capacity_hit = True
    return PackResult(pending, new_voxels, dropped, capacity_hit)
