#!/usr/bin/env python3
"""Regression tests for the DSM-only surface pipeline.

DTM/ground classification was removed from the live path; these tests cover
the stages that replaced it (corridor filter, voxel noise filter, robust
elevation, incremental robust aggregation, pit detection) plus the unchanged
LVD1 wire protocol and the GeoTIFF writer.

Run:  python3 -m unittest discover -s tests -v
"""

import argparse
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WEBAPP = os.path.join(os.path.dirname(HERE), "webapp")
sys.path.insert(0, WEBAPP)

import dem_service  # noqa: E402
import dem_hub  # noqa: E402
import protocol  # noqa: E402


def make_args(**overrides):
    args = argparse.Namespace(
        backend="http://127.0.0.1:9",       # never reached in these tests
        resolution=0.5, origin_x=0.0, origin_y=0.0,
        min_cell_hits=1, max_jump=0.0,
        corridor_radius=30.0, corridor_cell=5.0,
        voxel=0.3, min_neighbors=3, cell_rank=3,
        flush_interval=2.0, batch_points=20000,
        pit_depth=1.0, spike_height=2.0, pit_max_hits=2,
        export_interval=0.0,
        out_dir=tempfile.mkdtemp(prefix="dsm_test_"))
    for name, value in overrides.items():
        setattr(args, name, value)
    return args


def make_service(**overrides):
    service = dem_service.DemService(make_args(**overrides))
    service._post = lambda *a, **k: 200          # discard network
    service._maybe_export = lambda: None         # no disk writes
    return service


def flat_patch(x0, y0, nx, ny, step=0.5, z=0.0):
    """Deterministic grid of points, one per DSM cell, with 4 returns each."""
    xs = []
    ys = []
    for r in range(ny):
        for c in range(nx):
            for _ in range(4):
                xs.append(x0 + (c + 0.25) * step)
                ys.append(y0 + (r + 0.25) * step)
    points = np.column_stack([xs, ys, np.full(len(xs), float(z))])
    return points


class Stage1CorridorTest(unittest.TestCase):

    def test_true_inside_and_outside(self):
        corridor = dem_service.TrajectoryCorridor(radius=30.0, cell=5.0)
        corridor.add(np.asarray([[0.0, 0.0, 0.0], [50.0, 0.0, 0.0]]))
        inside = corridor.contains(np.asarray([0.0, 50.0, 100.0]),
                                   np.asarray([0.0, 0.0, 0.0]))
        self.assertTrue(inside[0])
        self.assertTrue(inside[1])
        self.assertFalse(inside[2], "100 m from every pose must be rejected")

    def test_disabled_corridor_keeps_everything(self):
        corridor = dem_service.TrajectoryCorridor(radius=0.0)
        mask = corridor.contains(np.asarray([1e6]), np.asarray([1e6]))
        self.assertTrue(mask[0])


class Stage2NoiseTest(unittest.TestCase):

    def test_isolated_point_is_rejected(self):
        grid = np.arange(-1.0, 5.0, 0.1)
        gx, gy = np.meshgrid(grid, grid)
        dense = np.column_stack([gx.ravel(), gy.ravel(),
                                 np.zeros(gx.size)])
        lone = np.asarray([[50.0, 50.0, 0.0]])
        points = np.vstack([dense, lone])
        keep = dem_service.voxel_neighbour_mask(points, 0.3, 3)
        self.assertFalse(keep[-1], "a lone return has no neighbourhood")
        # The interior of a dense patch must survive (the 1-voxel border is
        # expected to lose support).
        interior = ((dense[:, 0] > 0.0) & (dense[:, 0] < 4.0) &
                    (dense[:, 1] > 1.0) & (dense[:, 1] < 3.0))
        self.assertTrue(keep[:-1][interior].all())

    def test_empty_and_small_batches_are_safe(self):
        empty = np.zeros((0, 3))
        keep = dem_service.voxel_neighbour_mask(empty, 0.3, 3)
        self.assertEqual(keep.shape[0], 0)
        one = np.asarray([[0.0, 0.0, 0.0]])
        keep = dem_service.voxel_neighbour_mask(one, 0.3, 3)
        self.assertFalse(keep[0])


class Stage3ElevationTest(unittest.TestCase):

    def test_stray_high_point_does_not_raise_cell(self):
        points = np.asarray([[0.1, 0.1, 0.0],
                             [0.2, 0.2, 0.05],
                             [0.3, 0.3, 50.0]])
        _x, _y, z = dem_service.robust_cell_elevation(
            points, 0.5, 0.0, 0.0, rank=3)
        self.assertEqual(z.shape[0], 1)
        self.assertLess(z[0], 0.1,
                        "3rd-highest must not pick the +50 m stray return")

    def test_rank_with_fewer_points_is_ignored(self):
        points = np.asarray([[0.1, 0.1, 1.0], [0.2, 0.2, 2.0]])
        x, _y, _z = dem_service.robust_cell_elevation(
            points, 0.5, 0.0, 0.0, rank=3)
        self.assertEqual(x.shape[0], 0)


class Stage4GridTest(unittest.TestCase):

    def test_two_batches_required_before_valid(self):
        grid = dem_service.DemGrid(0.5, min_hits=2)
        xs = np.asarray([1.0])
        ys = np.asarray([1.0])
        grid.aggregate(xs, ys, np.asarray([2.0]), 1)
        self.assertFalse(grid.valid_mask().any(),
                         "one batch must not publish a cell")
        grid.aggregate(xs, ys, np.asarray([2.1]), 2)
        self.assertTrue(grid.valid_mask().any())

    def test_reprocessing_same_batch_does_not_increment(self):
        grid = dem_service.DemGrid(0.5, min_hits=2)
        xs = np.asarray([1.0])
        ys = np.asarray([1.0])
        z = np.asarray([2.0])
        grid.aggregate(xs, ys, z, 7)
        grid.aggregate(xs, ys, z, 7)
        self.assertEqual(int(grid.hits.max()), 1)

    def test_running_estimate_is_a_median_not_the_first_value(self):
        grid = dem_service.DemGrid(0.5, min_hits=2)
        xs = np.asarray([1.0])
        ys = np.asarray([1.0])
        grid.aggregate(xs, ys, np.asarray([0.0]), 1)
        grid.aggregate(xs, ys, np.asarray([1.0]), 2)
        grid.aggregate(xs, ys, np.asarray([2.0]), 3)
        value = float(grid.values[grid.valid_mask()][0])
        self.assertAlmostEqual(value, 1.0, places=3,
                               msg="estimate must follow the 3-sample median")

    def test_single_isolated_high_point_does_not_raise_the_cell(self):
        grid = dem_service.DemGrid(0.5, min_hits=1)
        xs = np.asarray([1.0])
        ys = np.asarray([1.0])
        grid.aggregate(xs, ys, np.asarray([2.0]), 1)
        grid.aggregate(xs, ys, np.asarray([2.0]), 2)
        grid.aggregate(xs, ys, np.asarray([60.0]), 3)     # one stray return
        value = float(grid.values[grid.valid_mask()][0])
        self.assertAlmostEqual(value, 2.0, places=3,
                               msg="a lone outlier must not lift the surface")
        grid.aggregate(xs, ys, np.asarray([2.0]), 4)
        self.assertAlmostEqual(float(grid.values[grid.valid_mask()][0]), 2.0,
                               places=3)

    def test_legitimate_surface_may_rise_more_than_three_metres(self):
        """A wall seen low first, then its roof: no jump limit may block it."""
        grid = dem_service.DemGrid(0.5, min_hits=1, max_jump=3.0)
        xs = np.asarray([1.0])
        ys = np.asarray([1.0])
        for batch, z in enumerate((0.5, 0.5), start=1):
            grid.aggregate(xs, ys, np.asarray([z]), batch)
        grid.aggregate(xs, ys, np.asarray([9.5]), 3)   # +9 m in one batch
        grid.aggregate(xs, ys, np.asarray([9.5]), 4)
        self.assertAlmostEqual(float(grid.values[grid.valid_mask()][0]), 9.5,
                               places=3,
                               msg="upward changes must never be gated")
        self.assertEqual(grid.outliers, 0)

    def test_multiple_consistent_higher_observations_update_the_surface(self):
        grid = dem_service.DemGrid(0.5, min_hits=1)
        xs = np.asarray([1.0])
        ys = np.asarray([1.0])
        for batch, z in enumerate((0.0, 6.0, 6.0), start=1):
            grid.aggregate(xs, ys, np.asarray([z]), batch)
        valid = grid.valid_mask()
        self.assertAlmostEqual(float(grid.values[valid][0]), 6.0, places=3)
        self.assertEqual(int(grid.hits[valid][0]), 3)

    def test_optional_downward_gate_rejects_a_dropout_only(self):
        grid = dem_service.DemGrid(0.5, min_hits=1, max_jump=3.0)
        xs = np.asarray([1.0])
        ys = np.asarray([1.0])
        grid.aggregate(xs, ys, np.asarray([0.0]), 1)
        grid.aggregate(xs, ys, np.asarray([0.0]), 2)
        grid.aggregate(xs, ys, np.asarray([-50.0]), 3)   # downward dropout
        self.assertLess(abs(float(grid.values[grid.valid_mask()][0])), 0.5)
        self.assertGreaterEqual(grid.outliers, 1)

    def test_grid_growth_preserves_cells(self):
        grid = dem_service.DemGrid(0.5, min_hits=1)
        grid.aggregate(np.asarray([0.5]), np.asarray([0.5]),
                       np.asarray([1.0]), 1)
        before = (grid.width, grid.height)
        bbox = grid.aggregate(np.asarray([100.0]), np.asarray([-100.0]),
                              np.asarray([2.0]), 2)
        self.assertGreater(grid.width, before[0])
        self.assertGreater(grid.height, before[1])
        self.assertIsNotNone(bbox)
        self.assertTrue(np.isfinite(grid.values[grid.hits > 0]).all(),
                        "existing cells must survive a reallocation")

    def test_pit_is_detected_and_masked(self):
        grid = dem_service.DemGrid(0.5, min_hits=2)
        xs, ys = [], []
        for r in range(9):
            for c in range(9):
                xs.append((c + 0.25) * 0.5)
                ys.append((r + 0.25) * 0.5)
        xs = np.asarray(xs)
        ys = np.asarray(ys)
        z = np.zeros(xs.shape[0])
        for batch in (1, 2):
            bbox = grid.aggregate(xs, ys, z, batch)
        # Simulate a published low ghost: -6 m with only two contributions.
        ix, iy = grid.cell_indices(np.asarray([2.25]), np.asarray([2.25]))
        grid.values[iy[0], ix[0]] = -6.0
        grid.hits[iy[0], ix[0]] = 2
        report = grid.pit_spike_report(bbox, pit_depth=1.0,
                                       spike_height=2.0, pit_max_hits=2)
        self.assertEqual(report["masked"], 1)
        self.assertEqual(grid.hits[iy[0], ix[0]], 0)

    def test_supported_depression_is_kept(self):
        grid = dem_service.DemGrid(0.5, min_hits=2)
        xs, ys = [], []
        for r in range(9):
            for c in range(9):
                xs.append((c + 0.25) * 0.5)
                ys.append((r + 0.25) * 0.5)
        xs = np.asarray(xs)
        ys = np.asarray(ys)
        for batch in (1, 2):
            bbox = grid.aggregate(xs, ys, np.zeros(xs.shape[0]), batch)
        ix, iy = grid.cell_indices(np.asarray([2.25]), np.asarray([2.25]))
        grid.values[iy[0], ix[0]] = -6.0
        grid.hits[iy[0], ix[0]] = 6          # genuinely observed repeatedly
        report = grid.pit_spike_report(bbox, pit_max_hits=2)
        self.assertEqual(report["masked"], 0)

    def test_spike_ratio_reported(self):
        grid = dem_service.DemGrid(0.5, min_hits=2)
        xs, ys = [], []
        for r in range(9):
            for c in range(9):
                xs.append((c + 0.25) * 0.5)
                ys.append((r + 0.25) * 0.5)
        xs = np.asarray(xs)
        ys = np.asarray(ys)
        z = np.zeros(xs.shape[0])
        for batch in (1, 2):
            bbox = grid.aggregate(xs, ys, z, batch)
        ix, iy = grid.cell_indices(np.asarray([2.25]), np.asarray([2.25]))
        grid.values[iy[0], ix[0]] = 8.0
        report = grid.pit_spike_report(bbox)
        self.assertEqual(report["spike_cells"], 1)


class ServiceBatchTest(unittest.TestCase):

    def test_empty_batch_does_not_crash(self):
        service = make_service()
        service.flush(force=True)
        self.assertEqual(service.batches, 0)

    def test_geotiff_failure_is_surfaced_not_swallowed(self):
        service = make_service()
        service.args.export_interval = 0.0
        original = dem_service.write_dsm_geotiff
        dem_service.write_dsm_geotiff = lambda *a, **k: (_ for _ in ()).throw(
            RuntimeError("disk full"))
        try:
            # A grid with one cell so the export path is reached.
            service.grid.aggregate(np.asarray([1.0]), np.asarray([1.0]),
                                   np.asarray([0.0]), 1)
            service.last_export = 0.0
            service.write_exports()
        finally:
            dem_service.write_dsm_geotiff = original
        self.assertIn("disk full", service.geotiff_error or "")
        self.assertIn("geotiff", service.error or "")

    def test_short_batch_leaves_grid_empty(self):
        service = make_service(batch_points=10)
        service.ingest(np.asarray([[0.0, 0.0, 1.0], [0.1, 0.1, 1.0]]))
        service.flush(force=True)
        self.assertEqual(service.batches, 1)
        self.assertEqual(service.grid.width, 0)

    def test_full_batch_produces_dsm_cells(self):
        service = make_service(batch_points=100)
        service.corridor.add(np.asarray([[0.0, 0.0, 0.0]]))
        points = flat_patch(0.0, 0.0, 8, 8)
        service.ingest(points)
        service.flush(force=True)
        self.assertGreater(service.grid.width, 0)
        # min_hits=1: a single batch already publishes its cells, because the
        # exporter sends each voxel only once.
        status = service.grid.stats()
        self.assertGreater(status["confirmed_cells"], 0)
        self.assertGreater(status["valid_cells"], 0)
        self.assertEqual(status["valid_cells"], status["confirmed_cells"])

    def test_min_hits_one_publishes_a_single_batch(self):
        grid = dem_service.DemGrid(0.5, min_hits=1)
        grid.aggregate(np.asarray([1.0]), np.asarray([1.0]),
                       np.asarray([3.0]), 1)
        valid = grid.valid_mask()
        self.assertTrue(valid.any())
        self.assertAlmostEqual(float(grid.values[valid][0]), 3.0, places=3)


class ProtocolTest(unittest.TestCase):

    def _grid(self):
        grid = dem_service.DemGrid(0.5, min_hits=2)
        xs, ys = [], []
        for r in range(4):
            for c in range(4):
                xs.append((c + 0.25) * 0.5)
                ys.append((r + 0.25) * 0.5)
        xs = np.asarray(xs)
        ys = np.asarray(ys)
        for batch in (1, 2):
            grid.aggregate(xs, ys, np.full(xs.shape[0], 3.25), batch)
        return grid

    def test_lvd1_full_and_patch_round_trip(self):
        grid = self._grid()
        hub = dem_hub.DemHub()
        full = protocol.dem_patch(
            grid.origin_x, grid.origin_y, grid.resolution,
            grid.width, grid.height, 0, 0, grid.width, grid.height,
            dem_service.NODATA, grid.to_bytes(), full=True)
        self.assertTrue(hub.apply_message(full))
        self.assertTrue(hub.stats()["has_grid"])

        block = grid.publish_slice(0, 0, 2, 2)
        patch = protocol.dem_patch(
            grid.origin_x, grid.origin_y, grid.resolution,
            grid.width, grid.height, 0, 0, 2, 2,
            dem_service.NODATA, np.ascontiguousarray(block, "<f4").tobytes())
        self.assertTrue(hub.apply_message(patch))
        array, meta = hub.grid_copy()
        self.assertEqual(array.shape, (grid.height, grid.width))
        iy, ix = np.nonzero(grid.valid_mask())
        self.assertTrue(np.isfinite(array[iy[0], ix[0]]))
        self.assertEqual(meta["nodata"], dem_service.NODATA)

    def test_patch_without_full_is_rejected(self):
        grid = self._grid()
        hub = dem_hub.DemHub()
        block = grid.publish_slice(0, 0, 2, 2)
        patch = protocol.dem_patch(
            grid.origin_x, grid.origin_y, grid.resolution,
            grid.width, grid.height, 0, 0, 2, 2,
            dem_service.NODATA, np.ascontiguousarray(block, "<f4").tobytes())
        self.assertFalse(hub.apply_message(patch))


class GeoTiffTest(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="dsm_tif_")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_geotiff_metadata_and_values(self):
        grid = ProtocolTest()._grid()
        path = os.path.join(self.tmp, "current.tif")
        self.assertTrue(dem_service.write_dsm_geotiff(path, grid))
        array, scale, tie, nodata = dem_service.read_dsm_geotiff(path)
        self.assertEqual(array.dtype, np.float32)
        self.assertEqual(array.shape, (grid.height, grid.width))
        self.assertAlmostEqual(scale[0], grid.resolution)
        self.assertAlmostEqual(scale[1], grid.resolution)
        self.assertAlmostEqual(tie[3], grid.origin_x)
        self.assertAlmostEqual(
            tie[4], grid.origin_y + grid.height * grid.resolution)
        self.assertEqual(nodata, "-9999")
        # Row 0 of the file is the northern (last) grid row.
        valid = grid.valid_mask()
        self.assertTrue(np.allclose(array[valid[::-1]], grid.values[valid],
                                    atol=1e-4))
        # Unconfirmed cells are written as the no-data sentinel.
        self.assertEqual(int((array == dem_service.NODATA).sum()),
                         int((~valid).sum()))


if __name__ == "__main__":
    unittest.main()
