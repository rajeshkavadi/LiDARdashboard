#!/usr/bin/env python3
"""Tests for the exporter voxel index (sorted int64 keys + capacity).

Run:  python3 -m unittest tests.test_slam_voxel -v
"""

import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(os.path.dirname(HERE), "slam_ws", "src",
                       "lidar_slam_bridge", "scripts")
sys.path.insert(0, SCRIPTS)

import slam_voxel  # noqa: E402

LIMIT = 1048575


def pack(index, points, voxel=0.15, tile=20.0, max_tiles=20000):
    points = np.asarray(points, dtype=np.float64)
    if points.shape[0] == 0:
        points = np.zeros((0, 3))
    intensity = np.zeros(points.shape[0], dtype=np.float32)
    return slam_voxel.pack_new_voxels(
        points[:, 0], points[:, 1], points[:, 2], intensity, voxel, tile,
        LIMIT, max_tiles, index.max_voxels, index)


class VoxelIndexTest(unittest.TestCase):

    def test_shape_and_dtype(self):
        index = slam_voxel.VoxelIndex(max_voxels=100)
        result = pack(index, [[0.0, 0.0, 0.0], [0.01, 0.01, 0.01]])
        self.assertEqual(index.count, 1)
        buckets = list(index.tiles.values())
        self.assertEqual(buckets[0].dtype, np.int64)
        self.assertEqual(len(result.tiles[0][1]), 4 * 4)

    def test_duplicate_voxel_is_not_inserted_twice(self):
        index = slam_voxel.VoxelIndex(max_voxels=100)
        cloud = [[1.0, 1.0, 1.0], [1.02, 1.02, 1.02]]
        first = pack(index, cloud)
        self.assertEqual(first.new_voxels, 1)
        self.assertEqual(index.count, 1)
        second = pack(index, cloud)
        self.assertEqual(second.new_voxels, 0)
        self.assertEqual(index.count, 1)
        self.assertEqual(second.tiles, [])
        # bucket stays a single element, no duplicate key
        bucket = list(index.tiles.values())[0]
        self.assertEqual(bucket.shape[0], 1)
        self.assertEqual(np.unique(bucket).shape[0], 1)

    def test_matches_a_set_based_reference(self):
        rng = np.random.RandomState(7)
        points = rng.uniform(-30.0, 30.0, size=(5000, 3))
        voxel = 0.3
        index = slam_voxel.VoxelIndex(max_voxels=0)     # unlimited
        result = pack(index, points, voxel=voxel)
        ix = np.floor(points[:, 0] / voxel).astype(np.int64)
        iy = np.floor(points[:, 1] / voxel).astype(np.int64)
        iz = np.floor(points[:, 2] / voxel).astype(np.int64)
        expected = len(set(zip(ix.tolist(), iy.tolist(), iz.tolist())))
        self.assertEqual(result.new_voxels, expected)
        self.assertEqual(index.count, expected)
        self.assertEqual(sum(b.shape[0] for b in index.tiles.values()),
                         expected)
        # every tile bucket is unique and sorted
        for bucket in index.tiles.values():
            self.assertTrue(np.all(np.diff(bucket) > 0))
        # every returned point exists in the index and the byte count matches
        total = sum(len(blob) for _key, blob in result.tiles)
        self.assertEqual(total, expected * 4 * np.dtype("f4").itemsize)

    def test_capacity_is_enforced_and_reported(self):
        index = slam_voxel.VoxelIndex(max_voxels=5)
        points = [[float(i), 0.0, 0.0] for i in range(10)]
        result = pack(index, points, voxel=1.0)
        self.assertEqual(index.count, 5)
        self.assertEqual(result.new_voxels, 5)
        self.assertEqual(result.dropped, 5)
        self.assertTrue(result.capacity_hit)
        self.assertTrue(index.capacity_hit)
        self.assertEqual(index.memory_bytes(), 5 * 8)

    def test_accepts_new_voxels_until_the_configured_capacity(self):
        index = slam_voxel.VoxelIndex(max_voxels=100)
        for start in range(0, 90, 10):
            pack(index, [[float(i), 0.0, 0.0] for i in range(start, start + 10)],
                 voxel=1.0)
        self.assertEqual(index.count, 90)
        self.assertFalse(index.capacity_hit)
        result = pack(index, [[float(i), 0.0, 0.0] for i in range(90, 95)],
                      voxel=1.0)
        self.assertEqual(index.count, 95)
        self.assertFalse(result.capacity_hit)
        result = pack(index, [[float(i), 0.0, 0.0] for i in range(95, 120)],
                      voxel=1.0)
        self.assertEqual(index.count, 100)
        self.assertEqual(result.new_voxels, 5)          # 95..99
        self.assertEqual(result.dropped, 20)            # 100..119
        self.assertTrue(result.capacity_hit)

    def test_tiles_are_independent(self):
        index = slam_voxel.VoxelIndex(max_voxels=100)
        result = pack(index, [[1.0, 1.0, 1.0], [25.0, 1.0, 1.0]], tile=20.0)
        self.assertEqual(result.new_voxels, 2)
        self.assertEqual(len(index.tiles), 2)

    def test_non_finite_points_are_dropped(self):
        index = slam_voxel.VoxelIndex(max_voxels=100)
        result = pack(index, [[0.0, 0.0, 0.0], [np.nan, 0.0, 0.0],
                              [0.0, np.inf, 0.0]])
        self.assertEqual(result.new_voxels, 1)
        self.assertEqual(index.count, 1)

    def test_max_tiles_is_respected(self):
        index = slam_voxel.VoxelIndex(max_voxels=100, max_tiles=1)
        result = pack(index, [[1.0, 1.0, 1.0], [25.0, 1.0, 1.0]], tile=20.0)
        self.assertEqual(len(index.tiles), 1)
        self.assertEqual(result.dropped, 1)

    def test_reset_clears_everything(self):
        index = slam_voxel.VoxelIndex(max_voxels=10)
        pack(index, [[0.0, 0.0, 0.0]])
        index.reset()
        self.assertEqual(index.count, 0)
        self.assertEqual(len(index.tiles), 0)
        self.assertFalse(index.capacity_hit)


if __name__ == "__main__":
    unittest.main()
