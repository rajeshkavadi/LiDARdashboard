#!/usr/bin/env python3
"""Tests for the live DSM preview snapshot (no ROS, no recording needed).

The web dashboard polls ``<session>/.dsm_incremental/dsm_live.bin`` while a
standalone recording runs and renders it with the existing DemViewer, so the
snapshot must stay a valid LVD1 DEM_FULL message and must never be written
half-way (atomic replace).

Run with:

    python3 -m unittest tests.test_incremental_live -v
"""

import argparse
import glob
import json
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, os.path.join(ROOT, "webapp"))

import incremental_dsm as inc  # noqa: E402
import post_record_dsm as post  # noqa: E402
import protocol  # noqa: E402

RANK = 3


def _cell_key(ix, iy):
    return post._pack3(np.array([ix + post._BIAS]), np.array([iy + post._BIAS]),
                       np.array([0]))[0]


def _state(groups):
    """Build (keys, tops, counts) from [(ix, iy, [z...]), ...] groups."""
    keys = []
    tops = []
    counts = []
    for ix, iy, zs in groups:
        row = np.full(RANK, -np.inf, dtype=np.float32)
        row[:len(zs)] = zs
        keys.append((0, int(_cell_key(ix, iy)), 0))
        tops.append(row)
        counts.append(len(zs))
    keys_arr = np.array(keys, dtype=inc.KEY_DTYPE)
    tops_arr = np.array(tops, dtype=np.float32).reshape(-1, RANK)
    counts_arr = np.array(counts, dtype=np.int64)
    return keys_arr, tops_arr, counts_arr


def _args(**over):
    base = dict(resolution=0.5, corridor_radius=0.0, corridor_cell=5.0,
                cell_rank=RANK, live_out=None, live_snapshot=True,
                live_snapshot_seconds=0.0)
    base.update(over)
    return argparse.Namespace(**base)


class PreviewCellTests(unittest.TestCase):
    def test_picks_last_available_rank(self):
        keys, tops, _counts = _state([
            (0, 0, [5.0, 4.0, 3.0]),
            (0, 0, [6.0, 5.0, 2.0]),   # same cell, second voxel group
            (1, 0, [7.0]),             # sparse cell: fall back to top value
        ])
        ix, iy, z = inc._preview_cell_xyz(keys, tops, RANK)
        got = dict(zip(zip(ix.tolist(), iy.tolist()), z.tolist()))
        self.assertEqual(len(got), 2)
        self.assertAlmostEqual(got[(0, 0)], 3.0, places=5)
        self.assertAlmostEqual(got[(1, 0)], 7.0, places=5)

    def test_corridor_row_mask_keeps_cell_if_any_group_inside(self):
        keys, tops, _counts = _state([
            (0, 0, [5.0, 4.0, 3.0]),
            (0, 0, [9.0, 8.0, 7.0]),
        ])
        ix, iy, z = inc._preview_cell_xyz(keys, tops, RANK,
                                          row_mask=np.array([False, True]))
        self.assertEqual(len(z), 1)
        self.assertAlmostEqual(float(z[0]), 7.0, places=5)

    def test_outside_corridor_hidden(self):
        keys, tops, _counts = _state([(0, 0, [1.0, 2.0, 3.0])])
        ix, iy, z = inc._preview_cell_xyz(keys, tops, RANK,
                                          row_mask=np.array([False]))
        self.assertEqual(len(z), 0)


class RasterTests(unittest.TestCase):
    def test_grid_fill_nan_and_origin(self):
        ix = np.array([0, 1, 0])
        iy = np.array([0, 0, 1])
        z = np.array([1.0, 2.0, 3.0], dtype=np.float32)
        grid = inc._rasterize_preview(ix, iy, z, 0.5)
        self.assertEqual((grid["height"], grid["width"]), (2, 2))
        self.assertAlmostEqual(grid["origin_x"], 0.0)
        self.assertAlmostEqual(grid["origin_y"], 0.0)
        self.assertAlmostEqual(grid["resolution"], 0.5)
        heights = grid["heights"]
        self.assertAlmostEqual(float(heights[0, 0]), 1.0)
        self.assertAlmostEqual(float(heights[0, 1]), 2.0)
        self.assertAlmostEqual(float(heights[1, 0]), 3.0)
        self.assertTrue(np.isnan(heights[1, 1]))

    def test_negative_cells_shift_origin(self):
        ix = np.array([-4, -2])
        iy = np.array([-3, -3])
        z = np.array([1.0, 2.0], dtype=np.float32)
        grid = inc._rasterize_preview(ix, iy, z, 0.5)
        self.assertEqual((grid["height"], grid["width"]), (1, 3))
        self.assertAlmostEqual(grid["origin_x"], -2.0)
        self.assertAlmostEqual(grid["origin_y"], -1.5)
        self.assertAlmostEqual(float(grid["heights"][0, 0]), 1.0)
        self.assertAlmostEqual(float(grid["heights"][0, 2]), 2.0)

    def test_coarsens_above_cell_budget(self):
        xs = np.arange(0, 100)
        grid_x, grid_y = np.meshgrid(xs, xs)
        ix = grid_x.ravel()
        iy = grid_y.ravel()
        z = (ix + iy).astype(np.float32)
        grid = inc._rasterize_preview(ix, iy, z, 0.5, max_cells=100)
        self.assertLessEqual(grid["width"] * grid["height"], 100)
        self.assertEqual(grid["width"], 10)
        self.assertAlmostEqual(grid["resolution"], 5.0)
        # Highest value of each block survives the maximum aggregation.
        self.assertAlmostEqual(float(np.nanmax(grid["heights"])), 198.0)


class SnapshotFileTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="incr_live_")
        self.session = os.path.join(self.tmp, "session")
        self.state_dir = os.path.join(self.session, inc.STATE_DIRNAME)
        os.makedirs(self.state_dir)

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_writes_valid_lvd1_full_and_sidecar(self):
        keys, tops, counts = _state([
            (0, 0, [5.0, 4.0, 3.0]),
            (1, 0, [7.0, 6.0, 2.0]),
            (0, 1, [1.0, 0.5, 0.25]),
        ])
        meta = {"processed": {"0000": {}}, "total_points": 42}
        live = {}
        ok = inc.write_live_snapshot(self.session, _args(), (keys, tops, counts),
                                     meta, self.state_dir, live=live,
                                     reason="chunk")
        self.assertTrue(ok)
        path = os.path.join(self.state_dir, inc.LIVE_FILENAME)
        with open(path, "rb") as handle:
            data = handle.read()
        msg_type, hdr, body = protocol.parse_dem_message(data)
        self.assertEqual(msg_type, protocol.DEM_FULL)
        self.assertEqual((hdr["width"], hdr["height"]), (2, 2))
        self.assertAlmostEqual(hdr["resolution"], 0.5)
        self.assertAlmostEqual(hdr["nodata"], inc.LIVE_NODATA)
        heights = np.frombuffer(body, dtype="<f4").reshape(2, 2)
        self.assertAlmostEqual(float(heights[0, 0]), 3.0)
        self.assertAlmostEqual(float(heights[0, 1]), 2.0)
        self.assertAlmostEqual(float(heights[1, 0]), 0.25)

        sidecar = os.path.join(self.state_dir, "dsm_live.json")
        with open(sidecar) as handle:
            info = json.load(handle)
        self.assertEqual(info["schema"], inc.LIVE_SCHEMA)
        self.assertEqual(info["rev"], 1)
        self.assertEqual(info["chunks_processed"], 1)
        self.assertEqual(info["cells"], 3)
        self.assertTrue(info["approximate"])
        self.assertAlmostEqual(info["elevation"]["min"], 0.25)
        self.assertAlmostEqual(info["elevation"]["max"], 3.0)
        self.assertEqual(live["rev"], 1)
        # Atomic replace: no temporary file may survive.
        self.assertEqual(glob.glob(os.path.join(self.state_dir, "*.tmp.*")), [])

    def test_revision_increases_and_custom_path(self):
        keys, tops, counts = _state([(0, 0, [1.0, 0.5, 0.25])])
        meta = {"processed": {"0000": {}}, "total_points": 1}
        live = {}
        out = os.path.join(self.session, "custom_live.bin")
        args = _args(live_out=out)
        self.assertTrue(inc.write_live_snapshot(
            self.session, args, (keys, tops, counts), meta, self.state_dir,
            live=live, reason="chunk"))
        self.assertTrue(os.path.isfile(out))
        self.assertTrue(os.path.isfile(
            os.path.join(self.session, "custom_live.json")))
        meta["processed"]["0001"] = {}
        self.assertTrue(inc.write_live_snapshot(
            self.session, args, (keys, tops, counts), meta, self.state_dir,
            live=live, reason="chunk"))
        with open(os.path.join(self.session, "custom_live.json")) as handle:
            self.assertEqual(json.load(handle)["rev"], 2)

    def test_final_cells_are_published_exactly(self):
        keys = np.zeros(0, dtype=inc.KEY_DTYPE)
        tops = np.zeros((0, RANK), dtype=np.float32)
        counts = np.zeros(0, dtype=np.int64)
        meta = {"processed": {"0000": {}}, "total_points": 0}
        live = {}
        cells = (np.array([3, 4]), np.array([2, 2]),
                 np.array([10.0, 11.0], dtype=np.float64))
        self.assertTrue(inc.write_live_snapshot(
            self.session, _args(), (keys, tops, counts), meta, self.state_dir,
            live=live, cells=cells, reason="final"))
        with open(os.path.join(self.state_dir, "dsm_live.json")) as handle:
            info = json.load(handle)
        self.assertEqual(info["reason"], "final")
        self.assertEqual(info["grid"]["width"], 2)
        self.assertAlmostEqual(info["grid"]["origin_x"], 1.5)

    def test_missing_trajectory_does_not_raise(self):
        keys, tops, counts = _state([(0, 0, [1.0, 0.5, 0.25])])
        meta = {"processed": {}, "total_points": 0}
        # corridor_radius > 0 but there is no odometry CSV: skip the filter.
        self.assertTrue(inc.write_live_snapshot(
            self.session, _args(corridor_radius=30.0),
            (keys, tops, counts), meta, self.state_dir, live={},
            reason="chunk"))


if __name__ == "__main__":
    unittest.main()
