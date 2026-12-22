#!/usr/bin/env python3
"""Benchmark the exporter voxel store: previous Python-set vs sorted int64.

    python3 tools/bench_voxel.py [--existing 500000] [--scans 20]

The "previous" implementation is the vectorised set-based version that shipped
in commit 828ae1a (one ``set`` of Python ints per tile, a membership test per
unique voxel).  The "current" implementation is
``slam_ws/src/lidar_slam_bridge/scripts/slam_voxel.py`` (sorted int64 arrays,
``searchsorted`` lookups, ``np.insert`` merge).

Reported: per-scan insert time, lookup time, resident memory of the key store.
Run with ``python2`` as well to match the ROS node's interpreter.
"""

import argparse
import os
import resource
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "slam_ws", "src", "lidar_slam_bridge",
                                "scripts"))
import slam_voxel  # noqa: E402

AXIS_BITS = 21
AXIS_MASK = (1 << AXIS_BITS) - 1
TILE_OFFSET = 1 << 20
LIMIT = 1048575


def pack(a, b, c):
    return ((a.astype(np.int64) << (AXIS_BITS * 2)) |
            (b.astype(np.int64) << AXIS_BITS) | c.astype(np.int64))


def previous_insert(xs, ys, zs, voxel, tile_size, tiles):
    """Commit-828ae1a set-based insertion; returns number of new voxels."""
    ix = np.floor(xs / voxel).astype(np.int64)
    iy = np.floor(ys / voxel).astype(np.int64)
    iz = np.floor(zs / voxel).astype(np.int64)
    tx = np.floor(xs / tile_size).astype(np.int64) + TILE_OFFSET
    ty = np.floor(ys / tile_size).astype(np.int64) + TILE_OFFSET
    tz = np.floor(zs / tile_size).astype(np.int64) + TILE_OFFSET
    voxel_key = pack(ix & AXIS_MASK, iy & AXIS_MASK, iz & AXIS_MASK)
    tile_key = pack(tx, ty, tz)
    order = np.lexsort((voxel_key, tile_key))
    tile_key = tile_key[order]
    voxel_key = voxel_key[order]
    first = np.ones(tile_key.shape[0], dtype=bool)
    first[1:] = ((tile_key[1:] != tile_key[:-1]) |
                 (voxel_key[1:] != voxel_key[:-1]))
    tile_key = tile_key[first]
    voxel_key = voxel_key[first]
    novel_total = 0
    for key, group in _group_by_key(tile_key, voxel_key):
        bucket = tiles.get(key)
        if bucket is None:
            bucket = set()
            tiles[key] = bucket
        novel = [k for k in group.tolist() if k not in bucket]
        bucket.update(novel)
        novel_total += len(novel)
    return novel_total


def _group_by_key(tile_key, voxel_key):
    boundaries = np.nonzero(tile_key[1:] != tile_key[:-1])[0] + 1
    starts = np.concatenate(([0], boundaries))
    ends = np.concatenate((boundaries, [tile_key.shape[0]]))
    for start, end in zip(starts.tolist(), ends.tolist()):
        yield int(tile_key[start]), voxel_key[start:end]


def resident_mb():
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0


def fill(implementation, existing, voxel, tile_size, seed=5):
    """Pre-populate an index with ``existing`` distinct voxels."""
    rng = np.random.RandomState(seed)
    remaining = existing
    state = None
    made = 0
    while remaining > 0:
        take = min(20000, remaining)
        # One point per voxel: random positions on a coarse lattice.
        idx = np.arange(made, made + take)
        xs = (idx % 400) * voxel * 1.37
        ys = ((idx // 400) % 400) * voxel * 1.37
        zs = ((idx // 160000) % 400) * voxel * 1.37
        if implementation == "previous":
            previous_insert(xs, ys, zs, voxel, tile_size, state)
        made += take
        remaining -= take
    return made


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--existing", type=int, default=500000)
    parser.add_argument("--scans", type=int, default=20)
    parser.add_argument("--points", type=int, default=19968)
    parser.add_argument("--voxel", type=float, default=0.15)
    parser.add_argument("--tile", type=float, default=20.0)
    parser.add_argument("--impl", default="both",
                        choices=("both", "previous", "current"),
                        help="run one implementation per process for an "
                             "honest RSS comparison")
    args = parser.parse_args()

    # One scan in a 30 x 30 x 6 m box: realistic live density.
    print("points per scan      : %d" % args.points)
    print("pre-existing voxels  : %d" % args.existing)

    # -- previous ---------------------------------------------------------
    if args.impl in ("both", "previous"):
        run_previous(args)
    if args.impl in ("both", "current"):
        run_current(args)


def run_previous(args):
    rng = np.random.RandomState(23)
    xs = rng.uniform(-15.0, 15.0, args.points)
    ys = rng.uniform(-15.0, 15.0, args.points)
    zs = rng.uniform(-1.0, 5.0, args.points)
    rss_before = resident_mb()
    tiles = {}
    started = time.time()
    made = 0
    while made < args.existing:
        take = min(20000, args.existing - made)
        idx = np.arange(made, made + take)
        px = (idx % 400) * args.voxel * 1.37
        py = ((idx // 400) % 400) * args.voxel * 1.37
        pz = ((idx // 160000) % 400) * args.voxel * 1.37
        previous_insert(px, py, pz, args.voxel, args.tile, tiles)
        made += take
    previous_fill = time.time() - started
    previous_mb = resident_mb()
    previous_delta = previous_mb - rss_before
    started = time.time()
    for _ in range(args.scans):
        previous_insert(xs, ys, zs, args.voxel, args.tile, tiles)
    previous_ms = (time.time() - started) * 1000.0 / args.scans
    previous_keys = sum(len(bucket) for bucket in tiles.values())
    previous_bytes = previous_keys * 8 + sum(
        32 + 8 * len(bucket) for bucket in tiles.values())  # rough set cost
    print("[previous set ] fill %.2f s, insert %.2f ms/scan, keys %d, "
          "approx %.0f MB of set slots (RSS +%.0f MB, %.0f MB total)" %
          (previous_fill, previous_ms, previous_keys,
           previous_bytes / 1048576.0, previous_delta, previous_mb))


def run_current(args):
    rng = np.random.RandomState(23)
    xs = rng.uniform(-15.0, 15.0, args.points)
    ys = rng.uniform(-15.0, 15.0, args.points)
    zs = rng.uniform(-1.0, 5.0, args.points)
    intensity = np.zeros(args.points, dtype=np.float32)
    rss_before = resident_mb()
    index = slam_voxel.VoxelIndex(max_voxels=0, max_tiles=20000)
    started = time.time()
    made = 0
    while made < args.existing:
        take = min(20000, args.existing - made)
        idx = np.arange(made, made + take)
        px = (idx % 400) * args.voxel * 1.37
        py = ((idx // 400) % 400) * args.voxel * 1.37
        pz = ((idx // 160000) % 400) * args.voxel * 1.37
        slam_voxel.pack_new_voxels(px, py, pz, np.zeros(take, np.float32),
                                   args.voxel, args.tile, LIMIT, 20000, 0,
                                   index)
        made += take
    current_fill = time.time() - started
    current_mb = resident_mb()
    current_delta = current_mb - rss_before
    started = time.time()
    for _ in range(args.scans):
        slam_voxel.pack_new_voxels(xs, ys, zs, intensity, args.voxel,
                                   args.tile, LIMIT, 20000, 0, index)
    current_ms = (time.time() - started) * 1000.0 / args.scans
    print("[current array] fill %.2f s, insert %.2f ms/scan, keys %d, "
          "key store %.2f MB (RSS +%.0f MB, %.0f MB total)" %
          (current_fill, current_ms, index.count,
           index.memory_bytes() / 1048576.0, current_delta, current_mb))


if __name__ == "__main__":
    main()
