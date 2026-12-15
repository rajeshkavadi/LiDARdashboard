#!/usr/bin/env python3
"""Unit tests for the standalone recording core (no ROS required).

Run with:

    python3 -m unittest tests.test_record_session -v

The ROS node itself (record_session.py) is a thin wrapper: these tests cover
the PCD/CSV/index writers, chunk rollover, the bounded queue and the disk guard,
i.e. everything that can silently corrupt a recording.
"""

import os
import shutil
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

        with open(os.path.join(self.dir, "index.csv")) as fh:
            lines = [line.strip() for line in fh if line.strip()]
        self.assertEqual(lines[0], ",".join(record_core.INDEX_COLUMNS))
        self.assertEqual(len(lines), 3)
        row0 = lines[1].split(",")
        row1 = lines[2].split(",")
        self.assertEqual(row0[0], "0")
        self.assertEqual(row0[5], "12")
        self.assertEqual(row0[6], "3")
        self.assertEqual(row0[7], "n/a")
        self.assertEqual(row0[8], "n/a")
        self.assertEqual(row0[9], "3")
        self.assertEqual(row0[10], "3")
        self.assertEqual(row0[11], "complete")
        self.assertEqual(float(row0[1]), 10.0)
        self.assertEqual(float(row0[2]), 10.9)
        self.assertEqual(row1[0], "1")
        self.assertEqual(float(row1[1]), 11.0)
        self.assertEqual(float(row1[2]), 11.5)

    def test_close_writes_partial_chunk_at_shutdown(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=60.0)
        self._add_cloud(session, 100.0, count=3)
        summary = session.close(status="aborted", reason="test shutdown")
        self.assertEqual(summary["chunks"], 1)
        meta, body = read_pcd(os.path.join(self.dir, "chunk_0000.pcd"))
        self.assertEqual(meta["POINTS"], ["3"])
        self.assertEqual(len(body), 48)
        with open(os.path.join(self.dir, "index.csv")) as fh:
            row = [line.strip() for line in fh if line.strip()][1].split(",")
        self.assertEqual(row[11], "aborted")
        self.assertEqual(row[12], "test shutdown")

    def test_imu_only_chunk_is_empty_but_valid(self):
        session = record_core.RecordingSession(self.dir, chunk_seconds=60.0)
        session.add_imu(1.0, 1.0, [0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        summary = session.close()
        self.assertEqual(summary["chunks"], 1)
        meta, body = read_pcd(os.path.join(self.dir, "chunk_0000.pcd"))
        self.assertEqual(meta["POINTS"], ["0"])
        self.assertEqual(body, b"")
        with open(os.path.join(self.dir, "index.csv")) as fh:
            row = [line.strip() for line in fh if line.strip()][1].split(",")
        self.assertEqual(row[1], "")   # no LiDAR stamp in this chunk
        self.assertEqual(row[5], "0")
        self.assertEqual(row[9], "1")

    def test_health_rows_and_header(self):
        session = record_core.RecordingSession(self.dir)
        session.add_health((
            record_core.fmt_float(5.0), "2026-12-15T10:00:00+0000", "12.5",
            "100", "1000", "10.0", "45.0", "1200", "5.0", "0", "0",
            "0", "0", "0", "", "10", "200", "10", "1"))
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


class QueueTests(unittest.TestCase):
    def test_overflow_is_counted_per_stream(self):
        queue = record_core.BoundedEventQueue(maxlen=2)
        self.assertTrue(queue.put("imu", 1))
        self.assertTrue(queue.put("imu", 2))
        self.assertFalse(queue.put("cloud", 3))
        self.assertFalse(queue.put("imu", 4))
        snap = queue.snapshot()
        self.assertEqual(snap["total_received"], 4)
        self.assertEqual(snap["total_dropped"], 2)
        self.assertEqual(snap["dropped"], {"cloud": 1, "imu": 1})
        self.assertEqual(snap["length"], 2)
        self.assertEqual(queue.get(0.1), ("imu", 1))
        self.assertEqual(queue.get(0.1), ("imu", 2))

    def test_close_unblocks_reader(self):
        queue = record_core.BoundedEventQueue(maxlen=1)
        queue.close()
        self.assertIsNone(queue.get(0.05))


if __name__ == "__main__":
    unittest.main(verbosity=2)
