#!/usr/bin/env python3
"""Regression test for the DEM tile halo bug.

The tile's own queued batch must always reach ground classification.  Before
the fix, ``process_tile`` classified the 3x3 halo of *pending* neighbouring
points and silently dropped the queued batch whenever a neighbour still had
points, so a tile whose neighbours were pending produced zero ground points.

Run:  python3 -m unittest discover -s tests -v
"""

import argparse
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WEBAPP = os.path.join(os.path.dirname(HERE), "webapp")
sys.path.insert(0, WEBAPP)

import dem_service  # noqa: E402


class RecordingClassifier(object):
    """Records what reaches classification; ground = everything below z=0.3."""

    def __init__(self):
        self.calls = []
        self.version = "recording-test"
        self.last_error = None
        self.pdal = None
        self.pdal_failures = 0

    def classify(self, points):
        self.calls.append(np.array(points, copy=True))
        return points[:, 2] < 0.3


def make_service(**overrides):
    args = argparse.Namespace(
        backend="http://127.0.0.1:9",   # discard: never touch the real backend
        resolution=0.5, origin_x=0.0, origin_y=0.0, tile_size=20.0,
        batch_points=12000, max_pending_points=3000000,
        max_halo_points=200000, max_ground_points=1500000,
        export_interval=0.0, out_dir="/tmp/lidar_dem_test",
        pdal="", smrf_cell=1.0, smrf_slope=0.15, smrf_threshold=0.3,
        smrf_window=18.0)
    for name, value in overrides.items():
        setattr(args, name, value)
    service = dem_service.DemService(args)
    service.classifier = RecordingClassifier()
    return service


def points(x0, y0, n, z=-0.5):
    # A tiny deterministic block with a distinctive x offset.
    grid = np.arange(n * 2, dtype=np.float64).reshape(n, 2) * 0.01
    return np.column_stack([x0 + grid[:, 0], y0 + grid[:, 1],
                            np.full(n, z)])


class HaloRetentionTest(unittest.TestCase):

    def test_queued_batch_reaches_classifier_with_pending_neighbour(self):
        """The bug: neighbour halo displaced the queued batch."""
        service = make_service()
        batch = points(2.0, 2.0, 40, z=-0.5)          # tile (0, 0)
        neighbour = points(22.0, 2.0, 30, z=-0.5)    # tile (1, 0), still pending

        # Reproduce the real state: the batch was popped out of `pending` when
        # it was queued, while the neighbour is still accumulating.
        service.processing.append(((0, 0), batch))
        service.pending = {(1, 0): [neighbour]}
        service.pending_touched = {(1, 0): 0.0}

        service.process_tile((0, 0), batch)

        self.assertEqual(len(service.classifier.calls), 1,
                         "classification must run exactly once per tile")
        classified = service.classifier.calls[0]

        # Both datasets must be present.
        self.assertEqual(classified.shape[0], batch.shape[0] + neighbour.shape[0],
                         "batch and halo must be combined, not substituted")
        batch_set = set(map(tuple, np.round(batch[:, :3], 6)))
        classified_set = set(map(tuple, np.round(classified[:, :3], 6)))
        self.assertTrue(
            batch_set.issubset(classified_set),
            "the queued batch was dropped from classification (halo bug)")

        # And the centre tile must actually produce ground.
        self.assertGreater(service.ground_points, 0)
        self.assertGreater(service.grid.width, 0)
        self.assertEqual(service.status, "ready")

    def test_batch_classified_when_no_neighbour_is_pending(self):
        service = make_service()
        batch = points(2.0, 2.0, 40)
        service.pending = {}
        service.process_tile((0, 0), batch)
        self.assertEqual(service.classifier.calls[0].shape[0], batch.shape[0])
        self.assertGreater(service.ground_points, 0)

    def test_neighbour_ground_is_not_committed_to_this_tile(self):
        """Halo is context only: neighbour returns stay out of the grid."""
        service = make_service()
        batch = points(2.0, 2.0, 40)
        neighbour = points(22.0, 2.0, 30)
        service.pending = {(1, 0): [neighbour]}
        service.process_tile((0, 0), batch)
        # All committed ground points belong to tile (0, 0).
        committed = np.vstack(service.ground_buffer)
        tiles = np.floor(committed[:, :2] / 20.0).astype(int)
        self.assertTrue((tiles == np.array([0, 0])).all(),
                        "halo points leaked into the centre tile's grid")

    def test_no_ground_status_is_distinct_from_processing(self):
        service = make_service()
        # Everything far above the ground threshold: nothing is classified.
        batch = points(2.0, 2.0, 40, z=2.0)
        service.pending = {}
        service.process_tile((0, 0), batch)
        self.assertEqual(service.batches, 1)
        self.assertEqual(service.no_ground_batches, 1)
        self.assertEqual(service.ground_points, 0)
        self.assertEqual(service._settled_status(), "no_ground")


if __name__ == "__main__":
    unittest.main()
