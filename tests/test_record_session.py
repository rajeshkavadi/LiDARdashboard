#!/usr/bin/env python3
"""Unit tests for the standalone recording core (no ROS required).

Run with:

    python3 -m unittest tests.test_record_session -v

The ROS node itself (record_session.py) is a thin wrapper: these tests cover
the PCD/CSV/index writers, the per-stream queues, same-clock-domain lag,
timestamp-based chunking, the input/registered counters and the disk guard,
i.e. everything that can silently corrupt a recording or misreport it.
"""

import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.join(ROOT, "slam_ws", "src", "lidar_slam_bridge", "scripts")
sys.path.insert(0, SCRIPTS)

import record_core  # noqa: E402


class _Field(object):
    def __init__(self, name, offset, datatype):
        self.name = name
        self.offset = offset
        self.datatype = datatype


def cloud_fields():
    # PointXYZINormal layout: x, y, z, pad, intensity, pad, normal..., curvature
    return [
        _Field("x", 0, 7),
        _Field("y", 4, 7),
        _Field("z", 8, 7),
        _Field("intensity", 16, 7),
    ]


def make_cloud(count=5, point_step=48, with_intensity=True):
    dtype = np.dtype({
        "names": ["x", "y", "z", "pad0", "intensity", "pad1", "normal_x"],
        "formats": ["<f4", "<f4", "<f4", "<u4", "<f4", "<u4", "<f4"],
        "offsets": [0, 4, 8, 12, 16, 20, 24],
        "itemsize": point_step,
    })
    points = np.zeros(count, dtype=dtype)
    points["x"] = np.arange(count, dtype=np.float32) + 1.0
    points["y"] = np.arange(count, dtype=np.float32) * 2.0
    points["z"] = np.arange(count, dtype=np.float32) * -0.5
    points["intensity"] = np.arange(count, dtype=np.float32) + 100.0
    fields = cloud_fields()
    if not with_intensity:
        fields = [f for f in fields if f.name != "intensity"]
    return points.tobytes(), fields, point_step, count


def read_pcd(path):
    header = []
    with open(path, "rb") as fh:
        while True:
            line = fh.readline()
            if not line:
                raise AssertionError("no DATA line in %s" % path)
            text = line.decode("ascii").rstrip("\n")
            header.append(text)
            if text.startswith("DATA"):
                break
        body = fh.read()
    meta = {}
    for line in header:
        parts = line.split()
        if parts and parts[0] in ("FIELDS", "SIZE", "TYPE", "COUNT", "WIDTH",
                                  "POINTS", "DATA"):
            meta[parts[0]] = parts[1:]
    return meta, body


def read_csv_dicts(path):
    with open(path) as fh:
        lines = [line.rstrip("\n") for line in fh if line.strip()]
    header = lines[0].split(",")
    return [dict(zip(header, line.split(","))) for line in lines[1:]]


def read_all_index(session_dir):
    return read_csv_dicts(os.path.join(session_dir, "index.csv"))


class PointCloud2ConversionTests(unittest.TestCase):
    def test_padded_layout_and_intensity(self):
        data, fields, point_step, count = make_cloud(4)
        packed, n, missing = record_core.pointcloud2_to_bytes(
            data, fields, point_step, count, 1)
        self.assertEqual(n, 4)
        self.assertFalse(missing)
        self.assertEqual(len(packed), 4 * 16)
        arr = np.frombuffer(packed, dtype="<f4").reshape(4, 4)
        np.testing.assert_allclose(arr[:, 0], [1, 2, 3, 4])
        np.testing.assert_allclose(arr[:, 1], [0, 2, 4, 6])
        np.testing.assert_allclose(arr[:, 2], [0, -0.5, -1.0, -1.5])
        np.testing.assert_allclose(arr[:, 3], [100, 101, 102, 103])

    def test_missing_intensity_is_zero_and_flagged(self):
        data, fields, point_step, count = make_cloud(3, with_intensity=False)
        packed, n, missing = record_core.pointcloud2_to_bytes(
            data, fields, point_step, count, 1)
        self.assertTrue(missing)
        arr = np.frombuffer(packed, dtype="<f4").reshape(3, 4)
        np.testing.assert_allclose(arr[:, 3], [0, 0, 0])

    def test_missing_xyz_raises(self):
        fields = [_Field("y", 4, 7), _Field("z", 8, 7)]
        with self.assertRaises(ValueError):
            record_core.pointcloud2_to_bytes(b"\0" * 48, fields, 48, 1, 1)

    def test_truncated_data_raises(self):
        data, fields, point_step, count = make_cloud(5)
        with self.assertRaises(ValueError):
            record_core.pointcloud2_to_bytes(data[:-16], fields, point_step,
                                             count, 1)

    def test_empty_cloud(self):
        packed, n, missing = record_core.pointcloud2_to_bytes(
            b"", [], 0, 0, 1)
        self.assertEqual((packed, n, missing), (b"", 0, False))


class SerializedHeaderTests(unittest.TestCase):
    def test_valid_stamp(self):
        buf = struct.pack("<III", 7, 100, 500000000) + b"\x00frame_id"
        self.assertAlmostEqual(
            record_core.header_stamp_from_serialized(buf), 100.5)

    def test_zero_stamp_is_not_a_timestamp(self):
        buf = struct.pack("<III", 0, 0, 0)
        self.assertIsNone(record_core.header_stamp_from_serialized(buf))

    def test_short_buffer(self):
        self.assertIsNone(record_core.header_stamp_from_serialized(b"\0" * 8))
        self.assertIsNone(record_core.header_stamp_from_serialized(b""))
        self.assertIsNone(record_core.header_stamp_from_serialized(None))

    def test_invalid_nanoseconds(self):
        buf = struct.pack("<III", 1, 100, 1000000000)
        self.assertIsNone(record_core.header_stamp_from_serialized(buf))


class PcdWriterTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="record_pcd_")

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    def test_finalize_rewrites_header_and_renames(self):
        path = os.path.join(self.dir, "chunk_0000.pcd")
        writer = record_core.PcdStreamWriter(path)
        data, fields, point_step, count = make_cloud(7)
        packed, n, _ = record_core.pointcloud2_to_bytes(
            data, fields, point_step, count, 1)
        writer.write(packed, n)
        tmp = path + ".tmp"
        self.assertTrue(os.path.exists(tmp))
        out_path, points = writer.finalize()
        self.assertEqual(out_path, path)
        self.assertEqual(points, 7)
        self.assertFalse(os.path.exists(tmp))

        meta, body = read_pcd(path)
        self.assertEqual(meta["FIELDS"], ["x", "y", "z", "intensity"])
        self.assertEqual(meta["SIZE"], ["4", "4", "4", "4"])
        self.assertEqual(meta["TYPE"], ["F", "F", "F", "F"])
        self.assertEqual(meta["WIDTH"], ["7"])
        self.assertEqual(meta["POINTS"], ["7"])
        self.assertEqual(meta["DATA"], ["binary"])
        self.assertEqual(len(body), 7 * 16)
        self.assertEqual(os.stat(path).st_mode & 0o777, 0o666)

    def test_header_length_is_stable(self):
        self.assertEqual(len(record_core.pcd_header(0, 0)),
                         len(record_core.pcd_header(123456, 123456)))
        self.assertEqual(len(record_core.pcd_header(1, 1)),
                         len(record_core.pcd_header(999999999, 999999999)))

    def test_abort_removes_temporary_file(self):
        path = os.path.join(self.dir, "chunk_0001.pcd")
        writer = record_core.PcdStreamWriter(path)
        writer.abort()
        self.assertFalse(os.path.exists(path + ".tmp"))
        self.assertFalse(os.path.exists(path))

    def test_write_rejects_wrong_payload_size(self):
        path = os.path.join(self.dir, "chunk_0002.pcd")
        writer = record_core.PcdStreamWriter(path)
        with self.assertRaises(ValueError):
            writer.write(b"\0" * 15, 1)
        writer.abort()


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.base = tempfile.mkdtemp(prefix="record_session_")
        self.dir = os.path.join(self.base, "session")

    def tearDown(self):
        shutil.rmtree(self.base, ignore_errors=True)

    def _add_cloud(self, session, stamp, count=5):
        data, fields, point_step, _ = make_cloud(count)
        return session.add_cloud(stamp, stamp + 0.001, data, fields,
                                 point_step, count, 1)

    def test_chunk_rollover_and_matching_files(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=1.0)
        self.assertEqual(os.stat(self.dir).st_mode & 0o777, 0o777)

        # 3 scans in chunk 0, then the boundary crossing scan opens chunk 1.
        for stamp in (10.0, 10.4, 10.9):
            self._add_cloud(session, stamp, count=4)
            session.add_imu(stamp + 0.002, stamp + 0.002,
                            [0.01, 0.02, 0.99, 0.0, 0.0, 0.0])
            session.add_odom(stamp + 0.003, stamp + 0.003,
                             [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                              0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        for stamp in (11.0, 11.5):
            self._add_cloud(session, stamp, count=2)
        summary = session.close()

        self.assertEqual(summary["chunks"], 2)
        self.assertEqual(summary["points"], 3 * 4 + 2 * 2)
        self.assertEqual(summary["registered_scans"], 5)
        self.assertEqual(summary["imu_samples"], 3)
        self.assertEqual(summary["odom_samples"], 3)

        for index in (0, 1):
            pcd = os.path.join(self.dir, "chunk_%04d.pcd" % index)
            imu = os.path.join(self.dir, "chunk_%04d_imu.csv" % index)
            odom = os.path.join(self.dir, "chunk_%04d_odom.csv" % index)
            for path in (pcd, imu, odom):
                self.assertTrue(os.path.exists(path), path)
                self.assertEqual(os.stat(path).st_mode & 0o777, 0o666)
            meta, body = read_pcd(pcd)
            self.assertEqual(int(meta["POINTS"][0]) * 16, len(body))
            with open(imu) as fh:
                self.assertEqual(fh.readline().strip(),
                                 ",".join(record_core.IMU_COLUMNS))
            with open(odom) as fh:
                self.assertTrue(fh.readline().startswith("stamp_ros_s"))

        meta0, body0 = read_pcd(os.path.join(self.dir, "chunk_0000.pcd"))
        meta1, body1 = read_pcd(os.path.join(self.dir, "chunk_0001.pcd"))
        self.assertEqual(meta0["POINTS"], ["12"])
        self.assertEqual(meta1["POINTS"], ["4"])
        self.assertEqual(len(body0), 12 * 16)
        self.assertEqual(len(body1), 4 * 16)

        # No temporary files left behind, chunks numbered without gaps.
        leftovers = [n for n in os.listdir(self.dir) if n.endswith(".tmp")]
        self.assertEqual(leftovers, [])
        self.assertEqual(sorted(n for n in os.listdir(self.dir)
                                if n.startswith("chunk_") and n.endswith(".pcd")),
                         ["chunk_0000.pcd", "chunk_0001.pcd"])

        rows = read_all_index(self.dir)
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0]["chunk"], "0")
        self.assertEqual(rows[0]["points"], "12")
        self.assertEqual(rows[0]["registered_scans"], "3")
        self.assertEqual(rows[0]["input_scans"], "0")
        self.assertEqual(rows[0]["scans_processed"], "n/a")
        self.assertEqual(rows[0]["dropped_scans"], "n/a")
        self.assertEqual(rows[0]["imu_samples"], "3")
        self.assertEqual(rows[0]["odom_samples"], "3")
        self.assertEqual(rows[0]["status"], "complete")
        self.assertAlmostEqual(float(rows[0]["chunk_start_s"]), 10.0)
        self.assertAlmostEqual(float(rows[0]["chunk_end_s"]), 11.0)
        self.assertEqual(rows[1]["chunk"], "1")
        self.assertAlmostEqual(float(rows[1]["chunk_start_s"]), 11.0)

    def test_close_writes_partial_chunk_at_shutdown(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=60.0)
        self._add_cloud(session, 100.0, count=3)
        summary = session.close(status="aborted", reason="test shutdown")
        self.assertEqual(summary["chunks"], 1)
        meta, body = read_pcd(os.path.join(self.dir, "chunk_0000.pcd"))
        self.assertEqual(meta["POINTS"], ["3"])
        self.assertEqual(len(body), 48)
        row = read_all_index(self.dir)[0]
        self.assertEqual(row["status"], "aborted")
        self.assertEqual(row["reason"], "test shutdown")

    def test_imu_only_chunk_is_empty_but_valid(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=60.0)
        session.add_imu(1.0, 1.0, [0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        summary = session.close()
        self.assertEqual(summary["chunks"], 1)
        meta, body = read_pcd(os.path.join(self.dir, "chunk_0000.pcd"))
        self.assertEqual(meta["POINTS"], ["0"])
        self.assertEqual(body, b"")
        row = read_all_index(self.dir)[0]
        # With no registered scan the timeline is anchored on the first row.
        self.assertAlmostEqual(float(row["chunk_start_s"]), 1.0)
        self.assertEqual(row["points"], "0")
        self.assertEqual(row["imu_samples"], "1")

    def test_health_rows_and_header(self):
        session = record_core.RecordingSession(self.dir)
        row = ["0.0"] * len(record_core.HEALTH_COLUMNS)
        row[1] = "2026-12-15T10:00:00+0000"
        session.add_health(tuple(row))
        session.close()
        path = os.path.join(self.dir, "health.csv")
        self.assertTrue(os.path.exists(path))
        with open(path) as fh:
            lines = [line.strip() for line in fh if line.strip()]
        self.assertEqual(lines[0], ",".join(record_core.HEALTH_COLUMNS))
        self.assertEqual(len(lines), 2)
        self.assertEqual(len(lines[1].split(",")),
                         len(record_core.HEALTH_COLUMNS))

    def test_disk_guard(self):
        session = record_core.RecordingSession(self.dir, min_free_bytes=0)
        self.assertTrue(session.disk_ok())
        session.min_free_bytes = record_core.free_bytes(self.dir) + (1 << 40)
        self.assertFalse(session.disk_ok())
        session.close()

    def test_double_close_is_safe(self):
        session = record_core.RecordingSession(self.dir)
        self._add_cloud(session, 1.0)
        session.close()
        summary = session.close()
        self.assertEqual(summary["chunks"], 1)


class TimestampChunkingTests(unittest.TestCase):
    def setUp(self):
        self.base = tempfile.mkdtemp(prefix="record_chunk_")
        self.dir = os.path.join(self.base, "session")

    def tearDown(self):
        shutil.rmtree(self.base, ignore_errors=True)

    def _cloud(self, session, stamp, count=2):
        data, fields, point_step, _ = make_cloud(count)
        return session.add_cloud(stamp, stamp, data, fields, point_step,
                                 count, 1)

    def test_rows_before_origin_are_buffered_then_flushed(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=1.0)
        # IMU and odometry arrive before the first registered scan.
        session.add_imu(999.6, 999.6, [0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        session.add_imu(999.8, 999.8, [0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        self._cloud(session, 1000.0)
        summary = session.close()
        self.assertEqual(summary["chunks"], 1)
        self.assertEqual(summary["imu_samples"], 2)
        self.assertEqual(summary["pending_overflow"], 0)

    def test_delayed_row_inside_reorder_window_reaches_its_chunk(self):
        session = record_core.RecordingSession(
            self.dir, chunk_seconds=1.0, reorder_seconds=5.0)
        self._cloud(session, 1000.0)
        self._cloud(session, 1001.0)              # opens chunk 1
        # chunk 0 is still open (watermark 1001, reorder 5 s).
        session.add_imu(1000.5, 1000.5, [0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        summary = session.close()
        self.assertEqual(summary["chunks"], 2)
        self.assertEqual(summary["late_imu"], 0)
        with open(os.path.join(self.dir, "chunk_0000_imu.csv")) as fh:
            rows = [line for line in fh if line.strip()][1:]
        self.assertEqual(len(rows), 1)

    def test_row_beyond_reorder_window_is_late_but_kept(self):
        session = record_core.RecordingSession(
            self.dir, chunk_seconds=1.0, reorder_seconds=1.0)
        self._cloud(session, 1000.0)
        self._cloud(session, 1010.0)              # chunk 0 closed by watermark
        session.add_imu(1000.2, 1000.2, [0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        session.add_odom(1000.3, 1000.3, [0.0] * 13)
        summary = session.close()
        self.assertEqual(summary["late_imu"], 1)
        self.assertEqual(summary["late_odom"], 1)
        self.assertEqual(summary["imu_samples"], 1)
        self.assertEqual(summary["odom_samples"], 1)

    def test_chunk_gap_is_counted_not_hidden(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=1.0)
        self._cloud(session, 1000.0)
        self._cloud(session, 1005.0)              # chunks 1..4 never existed
        summary = session.close()
        self.assertEqual(summary["chunks"], 2)
        self.assertEqual(summary["chunks_skipped"], 4)
        names = sorted(n for n in os.listdir(self.dir) if n.endswith(".pcd"))
        self.assertEqual(names, ["chunk_0000.pcd", "chunk_0005.pcd"])

    def test_open_chunk_limit_bounds_open_files(self):
        session = record_core.RecordingSession(
            self.dir, chunk_seconds=1.0, reorder_seconds=100.0,
            max_open_chunks=2)
        for i in range(5):
            self._cloud(session, 1000.0 + i)
        # Only the most recent chunks may still be open.
        open_tmp = [n for n in os.listdir(self.dir) if n.endswith(".tmp")]
        self.assertLessEqual(len(open_tmp), 2)
        session.close()

    def test_input_counter_and_percentage(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=1.0)
        self._cloud(session, 1000.0)
        for stamp in (1000.1, 1000.2, 1000.3, 1000.4):
            session.note_input_scan(stamp)
        self._cloud(session, 1000.5)
        self._cloud(session, 1000.6)
        summary = session.close()
        self.assertEqual(summary["input_scans"], 4)
        self.assertEqual(summary["registered_scans"], 3)
        self.assertAlmostEqual(summary["registered_pct"], 75.0)
        row = read_all_index(self.dir)[0]
        self.assertEqual(row["input_scans"], "4")
        self.assertEqual(row["registered_scans"], "3")
        self.assertEqual(row["registered_pct"], "75.0")

    def test_input_before_origin_is_attributed(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=1.0)
        session.note_input_scan(999.9)
        self._cloud(session, 1000.0)
        summary = session.close()
        self.assertEqual(summary["input_scans"], 1)
        self.assertEqual(summary["input_unattributed"], 0)

    def test_pending_overflow_is_counted_not_silent(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=1.0)
        old_limit = record_core.RecordingSession.PENDING_LIMIT
        record_core.RecordingSession.PENDING_LIMIT = 2
        try:
            for i in range(5):
                session.add_imu(999.0 + i * 0.001, 999.0,
                                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        finally:
            record_core.RecordingSession.PENDING_LIMIT = old_limit
        self._cloud(session, 1000.0)
        summary = session.close()
        self.assertEqual(summary["pending_overflow"], 3)
        self.assertTrue(any("overflow" in e for e in summary["errors"]))


class MultiStreamQueueTests(unittest.TestCase):
    def test_independent_capacities_and_overflow(self):
        queue = record_core.MultiStreamQueue(
            {"cloud": 1, "imu": 2, "odom": 1})
        self.assertTrue(queue.put("cloud", "c1"))
        self.assertTrue(queue.put("imu", "i1"))
        self.assertTrue(queue.put("imu", "i2"))
        # Cloud is full: only the cloud counter grows, IMU keeps working.
        self.assertFalse(queue.put("cloud", "c2"))
        self.assertTrue(queue.put("odom", "o1"))
        snap = queue.snapshot()
        self.assertEqual(snap["dropped"]["cloud"], 1)
        self.assertEqual(snap["dropped"]["imu"], 0)
        self.assertEqual(snap["dropped"]["odom"], 0)
        self.assertEqual(snap["high_water"]["imu"], 2)
        self.assertEqual(queue.size("imu"), 2)
        self.assertEqual(queue.size(), 4)

    def test_round_robin_serves_every_stream(self):
        queue = record_core.MultiStreamQueue(
            {"cloud": 10, "input": 10, "imu": 10, "odom": 10},
            order=("cloud", "input", "imu", "odom"))
        for i in range(3):
            queue.put("cloud", ("cloud", i))
            queue.put("imu", ("imu", i))
            queue.put("odom", ("odom", i))
        seen = []
        for _ in range(9):
            item = queue.get(0.1)
            self.assertIsNotNone(item)
            seen.append(item[0])
        # No stream may be starved: all three appear before any repeats 3 deep.
        self.assertEqual(sorted(set(seen)), ["cloud", "imu", "odom"])
        self.assertEqual(len(seen), 9)
        self.assertIsNone(queue.get(0.05))

    def test_close_unblocks_reader(self):
        queue = record_core.MultiStreamQueue(
            {"cloud": 1, "imu": 1, "odom": 1})
        queue.close()
        self.assertIsNone(queue.get(0.05))


class LagTrackerTests(unittest.TestCase):
    def test_undefined_until_both_sides_seen(self):
        lag = record_core.LagTracker()
        self.assertIsNone(lag.value())
        lag.note_input(100.0)
        self.assertIsNone(lag.value())
        lag.note_registered(99.9)
        self.assertAlmostEqual(lag.value(), 0.1)

    def test_positive_lag_is_backlog(self):
        lag = record_core.LagTracker()
        lag.note_input(100.0)
        lag.note_registered(99.9)
        lag.note_input(110.0)          # input advanced, output stalled
        self.assertAlmostEqual(lag.value(), 10.1)

    def test_backward_jump_resets_pairing(self):
        lag = record_core.LagTracker()
        lag.note_input(200.0)
        lag.note_registered(199.9)
        lag.note_input(50.0)           # loop / restart
        self.assertEqual(lag.resets, 1)
        self.assertIsNone(lag.value())
        lag.note_registered(50.0)
        self.assertAlmostEqual(lag.value(), 0.0)

    def test_registered_backward_jump_resets(self):
        lag = record_core.LagTracker()
        lag.note_input(100.0)
        lag.note_registered(99.0)
        lag.note_registered(50.0)
        self.assertEqual(lag.resets, 1)
        self.assertIsNone(lag.value())

    def test_incomparable_clock_domains_are_rejected(self):
        lag = record_core.LagTracker(max_lag=600.0)
        lag.note_input(1000.0)
        lag.note_registered(0.0)
        self.assertIsNone(lag.value())
        self.assertEqual(lag.incomparable, 1)

    def test_forward_jump_beyond_max_jump_resets(self):
        lag = record_core.LagTracker(max_jump=600.0)
        lag.note_input(100.0)
        lag.note_registered(99.0)
        lag.note_input(1000.0)         # 900 s forward: discontinuity
        self.assertEqual(lag.resets, 1)
        self.assertIsNone(lag.value())


class SummaryTests(unittest.TestCase):
    def setUp(self):
        self.base = tempfile.mkdtemp(prefix="record_summary_")
        self.dir = os.path.join(self.base, "session")

    def tearDown(self):
        shutil.rmtree(self.base, ignore_errors=True)

    def test_summary_reports_measured_counters(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=60.0)
        data, fields, point_step, count = make_cloud(2)
        session.add_cloud(100.0, 100.0, data, fields, point_step, count, 1)
        session.note_input_scan(100.0)
        session.note_input_scan(100.1)
        summary = session.close()
        for key in ("session_dir", "chunks", "points", "registered_scans",
                    "input_scans", "registered_pct", "late_imu", "late_odom",
                    "pending_overflow", "reorder_seconds", "health_samples",
                    "errors"):
            self.assertIn(key, summary)
        self.assertEqual(summary["registered_scans"], 1)
        self.assertEqual(summary["input_scans"], 2)
        self.assertAlmostEqual(summary["registered_pct"], 50.0)


class StartRecordScriptTests(unittest.TestCase):
    """Cheap checks on the shell entry point (no ROS, no sensor)."""

    script = os.path.join(ROOT, "scripts", "start_record.sh")

    def _run(self, *args, **kwargs):
        return subprocess.run(
            ["bash", self.script] + list(args), cwd=ROOT,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            universal_newlines=True, timeout=60)

    def test_help_lists_new_options(self):
        result = self._run("--help")
        self.assertEqual(result.returncode, 0)
        for token in ("--custommsg", "--pointcloud2", "--queue-imu",
                      "--queue-odom", "--queue-cloud", "--reorder-seconds",
                      "--input-format"):
            self.assertIn(token, result.stdout)

    def test_bad_input_format_is_rejected_before_ros(self):
        result = self._run("--live", "--input-format", "bogus")
        self.assertEqual(result.returncode, 2)
        self.assertIn("--input-format", result.stderr)

    def test_bad_queue_value_is_rejected(self):
        result = self._run("--live", "--queue-imu", "abc")
        self.assertEqual(result.returncode, 2)
        self.assertIn("queue", result.stderr)

    def test_live_without_input_or_replay_is_rejected(self):
        result = self._run()
        self.assertEqual(result.returncode, 2)
        self.assertIn("--live is required", result.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=2)
