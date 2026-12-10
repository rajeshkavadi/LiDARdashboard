#!/usr/bin/env python3
"""Tests for tools/eval_dsm.py: plane violation, trajectory statistics, PCD I/O.

Run:  python3 -m unittest tests.test_eval_dsm -v
"""

import json
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "webapp"))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import eval_dsm  # noqa: E402


class PlaneViolationTest(unittest.TestCase):

    def test_counts_only_cells_more_than_one_metre_below(self):
        x = np.asarray([0.0, 1.0, 2.0, 3.0])
        y = np.zeros(4)
        z = np.asarray([-2.0, -1.5, -0.5, 0.0])
        signed, below = eval_dsm.plane_violation(x, y, z, (0.0, 0.0, 1.0),
                                                 (0.0, 0.0, 0.0))
        self.assertEqual(int(below.sum()), 2)
        np.testing.assert_allclose(signed, z)

    def test_plane_normal_is_normalised(self):
        x = np.asarray([1.0, 1.0])
        y = np.asarray([0.0, 0.0])
        z = np.asarray([-2.0, 0.0])
        _signed, below = eval_dsm.plane_violation(x, y, z, (0.0, 0.0, 5.0),
                                                  (0.0, 0.0, 0.0))
        self.assertEqual(int(below.sum()), 1)

    def test_plane_offset_point_is_honoured(self):
        x = np.asarray([0.0])
        y = np.asarray([0.0])
        z = np.asarray([-1.5])
        # Plane at z = -1.0: the cell is only 0.5 m below -> not a violation.
        _signed, below = eval_dsm.plane_violation(x, y, z, (0.0, 0.0, 1.0),
                                                  (0.0, 0.0, -1.0))
        self.assertEqual(int(below.sum()), 0)


class TrajectoryStatsTest(unittest.TestCase):

    def _trajectory(self):
        # Straight 20 m walk at z = 0, one point every 0.5 m.
        xs = np.arange(0.0, 20.0, 0.5)
        return np.column_stack((xs, np.zeros(xs.shape[0]),
                                np.zeros(xs.shape[0])))

    def test_delta_median_is_sensor_height_below_the_path(self):
        trajectory = self._trajectory()
        x = np.asarray([1.0, 5.0, 10.0, 15.0])
        y = np.zeros(4)
        z = np.asarray([-1.2, -1.1, -1.4, -1.3])
        stats = eval_dsm.trajectory_stats(x, y, z, trajectory, radius=1.0)
        self.assertEqual(stats["cells"], 4)
        self.assertAlmostEqual(stats["delta_median"], -1.25, places=3)
        self.assertEqual(stats["canopy_cells"], 0)
        self.assertAlmostEqual(stats["ground_like_median"], -1.25, places=3)

    def test_far_cells_are_excluded(self):
        trajectory = self._trajectory()
        x = np.asarray([1.0, 1.0])
        y = np.asarray([0.0, 12.0])
        z = np.asarray([-1.2, -20.0])
        stats = eval_dsm.trajectory_stats(x, y, z, trajectory, radius=1.0)
        self.assertEqual(stats["cells"], 1)
        self.assertAlmostEqual(stats["delta_median"], -1.2, places=3)

    def test_canopy_cells_are_separated(self):
        trajectory = self._trajectory()
        x = np.asarray([1.0, 1.0])
        y = np.asarray([0.0, 0.0])
        z = np.asarray([-1.2, 4.0])
        stats = eval_dsm.trajectory_stats(x, y, z, trajectory, radius=1.0)
        self.assertEqual(stats["canopy_cells"], 1)
        self.assertEqual(stats["ground_like_cells"], 1)
        self.assertAlmostEqual(stats["ground_like_median"], -1.2, places=3)

    def test_empty_inputs(self):
        self.assertIsNone(eval_dsm.trajectory_stats(
            np.zeros(0), np.zeros(0), np.zeros(0), np.zeros((0, 3))))


class PcdRoundTripTest(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="dsm_eval_")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _write_binary_pcd(self, points):
        path = os.path.join(self.tmp, "map.pcd")
        header = (
            "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\n"
            "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
            "WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
            "POINTS %d\nDATA binary\n" % (len(points), len(points)))
        data = np.column_stack((points, np.zeros(len(points)))).astype("<f4")
        with open(path, "wb") as handle:
            handle.write(header.encode("ascii"))
            handle.write(data.tobytes())
        return path

    def test_binary_pcd_is_read_back(self):
        points = np.asarray([[0.5, 0.5, 1.0], [3.0, -2.0, 0.25]])
        path = self._write_binary_pcd(points)
        read = eval_dsm.read_pcd(path)
        np.testing.assert_allclose(read, points, atol=1e-6)

    def test_integration_pipeline_and_metrics(self):
        # Flat synthetic surface 1.0 m below a straight trajectory.  Four
        # returns per 0.5 m cell so the rank-3 rule can pick an elevation.
        grid = np.arange(0.0, 12.0, 0.5)
        gx, gy = np.meshgrid(grid, grid)
        x4 = np.repeat(gx.ravel(), 4)
        y4 = np.repeat(gy.ravel(), 4)
        points = np.column_stack((x4, y4, np.full(x4.size, -1.0)))
        path = self._write_binary_pcd(points)
        trajectory = np.column_stack((np.arange(0.0, 12.0, 0.5),
                                      np.full(24, 6.0),
                                      np.zeros(24)))
        trajectory_path = os.path.join(self.tmp, "traj.csv")
        np.savetxt(trajectory_path, trajectory, delimiter=",",
                   header="x,y,z", comments="")

        args = eval_dsm.argparse.Namespace(
            resolution=0.5, corridor_radius=30.0, corridor_cell=5.0,
            voxel=0.3, min_neighbors=3, cell_rank=3, batch_points=20000,
            min_cell_hits=1, max_jump=0.0, ghost_x=45.0,
            ghost_distance=30.0, traj_radius=1.0,
            plane_normal=(0.0, 0.0, 1.0), plane_point=(0.0, 0.0, -1.0))
        loaded = eval_dsm.read_pcd(path)
        traj = eval_dsm.load_trajectory(trajectory_path)
        result = eval_dsm.run_pipeline(loaded, args, traj)
        metrics, _arrays = eval_dsm.evaluate(result, traj, args)

        self.assertGreater(metrics["valid_cells"], 0)
        # The voxel noise filter removes the outer ring of the patch, so only
        # the filtered coverage is expected to be complete.
        self.assertAlmostEqual(metrics["published_pct_noise"], 100.0,
                               places=1)
        self.assertAlmostEqual(metrics["plane"]["below_1m_pct"], 0.0,
                               places=6)
        self.assertEqual(metrics["ghost_cells_x_gt"]["cells"], 0)
        self.assertEqual(metrics["ghost_cells_far"]["cells"], 0)
        self.assertEqual(metrics["primary"]["ghost_cells_far"], 0)
        self.assertIsNotNone(metrics["trajectory"])
        self.assertAlmostEqual(metrics["trajectory"]["delta_median"], -1.0,
                               places=2)
        self.assertAlmostEqual(
            metrics["primary"]["trajectory_ground_like_median"], -1.0,
            places=2)
        self.assertEqual(metrics["trajectory"]["canopy_cells"], 0)

    def test_legacy_aggregation_needs_two_batches(self):
        args = eval_dsm.argparse.Namespace(
            resolution=0.5, corridor_radius=0.0, corridor_cell=5.0,
            voxel=0.3, min_neighbors=3, cell_rank=3, batch_points=1000,
            min_cell_hits=2, max_jump=3.0, ghost_x=45.0,
            ghost_distance=30.0, traj_radius=1.0,
            plane_normal=(0.0, 0.0, 1.0), plane_point=(0.0, 0.0, 0.0))
        points = np.column_stack((np.arange(0.0, 5.0, 0.1),
                                  np.zeros(50), np.zeros(50)))
        trajectory = np.zeros((1, 3))
        result = eval_dsm.run_pipeline(points, args, trajectory, legacy=True)
        self.assertEqual(result["published_cells"], 0)


if __name__ == "__main__":
    unittest.main()
