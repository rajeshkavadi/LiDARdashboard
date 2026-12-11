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

    def test_ground_level_ignores_canopy_and_deep_ghosts(self):
        # 300 cells on the ground at -1.2 m, 100 in the canopy, 20 deep ghosts.
        delta = np.concatenate((
            np.full(300, -1.2) + np.linspace(-0.05, 0.05, 300),
            np.full(100, 8.0),
            np.full(20, -6.0)))
        level, in_window = eval_dsm._ground_level(delta)
        self.assertAlmostEqual(level, -1.2, places=1)
        self.assertEqual(in_window, 300)

    def test_ground_like_p90_is_the_offset_from_ground(self):
        trajectory = self._trajectory()
        rng = np.random.RandomState(3)
        n = 400
        x = rng.uniform(0.5, 19.5, n)
        y = rng.uniform(-0.9, 0.9, n)
        z = np.concatenate((
            np.full(300, -1.2) + rng.normal(0.0, 0.03, 300),   # ground
            np.full(80, 9.0),                                  # canopy
            np.full(20, -7.0)))                                # ghosts below
        stats = eval_dsm.trajectory_stats(x, y, z, trajectory, radius=1.0)
        self.assertAlmostEqual(stats["ground_height_m"], 1.2, places=1)
        self.assertLess(abs(stats["ground_like_p90"]), 0.15)
        self.assertLess(abs(stats["ground_like_abs_p90"]), 0.15)
        self.assertEqual(stats["canopy_cells"], 80)
        self.assertEqual(stats["below_ground_cells"], 20)
        self.assertEqual(stats["ground_like_cells"], 300)

    def test_ground_level_reports_none_when_no_ground_is_visible(self):
        # Everything is canopy: nothing inside the plausible height window.
        level, in_window = eval_dsm._ground_level(np.full(50, 6.0))
        self.assertIsNone(level)
        self.assertEqual(in_window, 0)


class GhostMetricTest(unittest.TestCase):

    def _args(self, **kwargs):
        base = dict(
            resolution=0.5, corridor_radius=30.0, corridor_cell=5.0,
            voxel=0.3, min_neighbors=3, cell_rank=3, batch_points=20000,
            min_cell_hits=1, max_jump=0.0, ghost_x=45.0, traj_radius=1.0,
            ground_band=1.0, ground_height=None,
            plane_normal=(0.0, 0.0, 1.0), plane_point=(0.0, 0.0, 0.0))
        base.update(kwargs)
        return eval_dsm.argparse.Namespace(**base)

    def test_auto_threshold_is_the_corridor_admission_bound(self):
        # A 30 m corridor with a 5 m lookup grid admits whole cells whose near
        # edge is inside the radius, i.e. real surface out to ~radius + 5*sqrt2.
        args = self._args(ghost_distance="auto")
        cells = np.arange(0.0, 80.0, 0.5)
        x = np.repeat(cells, 2)
        y = np.concatenate((np.zeros(cells.size), np.zeros(cells.size)))
        z = np.full(x.size, -1.2)
        valid = np.ones((2, x.size // 2), dtype=bool)
        values = np.full(valid.shape, -1.2, dtype=np.float32)
        result = {"values": values, "valid": valid, "origin": (0.0, 0.0),
                  "resolution": 0.5, "stages": {}, "memory_bytes": 0,
                  "raw_cells": valid.size, "noise_cells": valid.size,
                  "pit_masked": 0, "outliers": 0, "batches": 1,
                  "corridor_points": valid.size, "points": valid.size}
        trajectory = np.column_stack((np.zeros(5), np.zeros(5), np.zeros(5)))
        metrics, _arrays = eval_dsm.evaluate(result, trajectory, args)
        far = metrics["ghost_cells_far"]
        self.assertEqual(far["basis"], "corridor_bound")
        self.assertAlmostEqual(far["distance_m"], 30.0 + 5.0 * np.sqrt(2.0),
                               places=3)
        # 39.6 m-79.6 m cells are outside the bound; 30-37 m ones are not.
        self.assertGreater(far["cells"], 0)
        self.assertEqual(far["cells"], metrics["cells_beyond_corridor_bound"])
        self.assertGreater(far["max_distance_m"], 39.6)

    def test_explicit_distance_is_honoured(self):
        args = self._args(ghost_distance=12.0)
        valid = np.ones((1, 60), dtype=bool)
        result = {"values": np.zeros((1, 60), np.float32), "valid": valid,
                  "origin": (0.0, 0.0), "resolution": 0.5, "stages": {},
                  "memory_bytes": 0, "raw_cells": 60, "noise_cells": 60,
                  "pit_masked": 0, "outliers": 0, "batches": 1,
                  "corridor_points": 60, "points": 60}
        trajectory = np.zeros((1, 3))
        metrics, _arrays = eval_dsm.evaluate(result, trajectory, args)
        self.assertEqual(metrics["ghost_cells_far"]["basis"], "explicit")
        self.assertAlmostEqual(metrics["ghost_cells_far"]["distance_m"], 12.0)


class ReferencePlaneTest(unittest.TestCase):

    def _trajectory(self, z=None, n=40, flatten=False):
        x = np.linspace(0.0, 20.0, n)
        # A real walk spans two horizontal directions; a straight line does not
        # determine a plane, so the default path curves gently.
        y = np.zeros(n) if flatten else 1.5 * np.sin(x / 3.0)
        if z is None:
            z = np.zeros(n)
        return np.column_stack((x, y, z))

    def test_plane_fit_recovers_a_known_tilt(self):
        trajectory = self._trajectory(flatten=True)
        trajectory[:, 2] = 0.1 * trajectory[:, 0]
        plane, reason = eval_dsm.fit_trajectory_plane(
            trajectory, allow_collinear=True)
        self.assertIsNone(reason)
        self.assertAlmostEqual(plane["coefficients"][0], 0.1, places=6)
        self.assertAlmostEqual(plane["coefficients"][1], 0.0, places=6)
        self.assertLess(plane["rms_m"], 1e-6)

    def test_collinear_path_does_not_define_a_plane(self):
        plane, reason = eval_dsm.fit_trajectory_plane(
            self._trajectory(flatten=True))
        self.assertIsNone(plane)
        self.assertIn("rank 2", reason)

    def test_non_planar_trajectory_is_rejected(self):
        z = np.concatenate((np.zeros(20), np.full(20, 5.0)))
        plane, reason = eval_dsm.fit_trajectory_plane(
            self._trajectory(z=z), max_rms=0.25)
        self.assertIsNone(plane)
        self.assertIn("not planar", reason)

    def test_too_few_poses_is_rejected(self):
        plane, reason = eval_dsm.fit_trajectory_plane(np.zeros((3, 3)))
        self.assertIsNone(plane)
        self.assertIn("too_few_poses", reason)

    def test_classification_and_percentiles_use_every_near_cell(self):
        trajectory = self._trajectory(flatten=True)
        plane, _reason = eval_dsm.fit_trajectory_plane(trajectory,
                                                      allow_collinear=True)
        # 8 below (-1.0), 6 within (+/-0.2), 6 above (+1.0), all on the path.
        residuals = np.concatenate((np.full(8, -1.0), np.full(6, 0.2),
                                    np.full(6, 1.0)))
        x = np.linspace(0.0, 20.0, residuals.size)
        y = np.zeros(x.size)
        stats = eval_dsm.reference_plane_stats(
            x, y, residuals, trajectory, plane)
        self.assertEqual(stats["sample_cells"], 20)
        self.assertEqual(stats["below"]["cells"], 8)
        self.assertEqual(stats["within"]["cells"], 6)
        self.assertEqual(stats["above"]["cells"], 6)
        self.assertAlmostEqual(stats["below"]["pct"], 40.0)
        # No cell is dropped by elevation: sample == below + within + above.
        self.assertEqual(stats["sample_cells"],
                         stats["below"]["cells"] + stats["within"]["cells"]
                         + stats["above"]["cells"])
        self.assertEqual(stats["excluded"]["reasons"]["elevation_filter"],
                         "none - no cell is dropped by elevation")
        self.assertAlmostEqual(stats["within"]["median_residual_m"], 0.2,
                               places=6)
        self.assertAlmostEqual(stats["within"]["abs_dev_p90_m"], 0.0, places=6)
        self.assertTrue(stats["targets"]["below_pass"] is False)
        self.assertFalse(stats["absolute_accuracy"])
        self.assertEqual(stats["claim"],
                         "trajectory-relative surface consistency")

    def test_cells_outside_the_radius_are_not_samples(self):
        trajectory = self._trajectory(flatten=True)
        plane, _reason = eval_dsm.fit_trajectory_plane(trajectory,
                                                      allow_collinear=True)
        x = np.asarray([0.0, 500.0])
        y = np.zeros(2)
        stats = eval_dsm.reference_plane_stats(x, y, np.zeros(2), trajectory,
                                               plane)
        self.assertEqual(stats["sample_cells"], 1)

    def test_band_is_configurable(self):
        trajectory = self._trajectory(flatten=True)
        plane, _reason = eval_dsm.fit_trajectory_plane(trajectory,
                                                      allow_collinear=True)
        x = np.linspace(0.0, 20.0, 10)
        y = np.zeros(10)
        z = np.full(10, 0.5)
        tight = eval_dsm.reference_plane_stats(x, y, z, trajectory, plane,
                                               band=0.3)
        loose = eval_dsm.reference_plane_stats(x, y, z, trajectory, plane,
                                               band=1.0)
        self.assertEqual(tight["within"]["cells"], 0)
        self.assertEqual(loose["within"]["cells"], 10)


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
        self.assertEqual(metrics["cells_beyond_corridor_bound"], 0)
        self.assertIsNotNone(metrics["trajectory"])
        self.assertAlmostEqual(metrics["trajectory"]["delta_median"], -1.0,
                               places=2)
        self.assertAlmostEqual(
            metrics["primary"]["trajectory_ground_like_median"], -1.0,
            places=2)
        self.assertEqual(metrics["trajectory"]["canopy_cells"], 0)

    def test_pipeline_is_deterministic(self):
        # Same input, same batch boundaries, same output: a replay must not
        # change the surface because of ordering or dict iteration.
        grid = np.arange(0.0, 8.0, 0.5)
        gx, gy = np.meshgrid(grid, grid)
        points = np.column_stack((np.repeat(gx.ravel(), 3),
                                  np.repeat(gy.ravel(), 3),
                                  np.tile([-1.0, -1.1, -0.9], gx.size)))
        trajectory = np.column_stack((np.arange(0.0, 8.0, 0.5),
                                      np.full(16, 4.0), np.zeros(16)))
        args = eval_dsm.argparse.Namespace(
            resolution=0.5, corridor_radius=30.0, corridor_cell=5.0,
            voxel=0.3, min_neighbors=3, cell_rank=3, batch_points=500,
            min_cell_hits=1, max_jump=0.0, ghost_x=45.0,
            ghost_distance="auto", traj_radius=1.0,
            plane_normal=(0.0, 0.0, 1.0), plane_point=(0.0, 0.0, -1.0))
        first = eval_dsm.run_pipeline(points, args, trajectory)
        second = eval_dsm.run_pipeline(points, args, trajectory)
        self.assertEqual(first["values"].shape, second["values"].shape)
        np.testing.assert_array_equal(first["values"], second["values"])
        np.testing.assert_array_equal(first["valid"], second["valid"])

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
