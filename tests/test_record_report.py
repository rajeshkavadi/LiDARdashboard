#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for scripts/record_report.py (the final_report.txt generator)."""

import json
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, "scripts"))

import record_report  # noqa: E402


def _write(path, text):
    with open(path, "w") as fh:
        fh.write(text)


def _make_session(root, points=2, truncate_pcd=False, status="complete"):
    os.makedirs(root)
    _write(os.path.join(root, "session.json"), json.dumps({
        "status": status,
        "errors": [],
        "hostname": "test-host",
        "platform": {"profile": "laptop", "arch": "x86_64"},
        "pcd": {"bytes_per_point": 16},
        "slam": {
            "input_format": "pointcloud2+converter",
            "binary": "/tmp/fastlio_mapping",
            "build_type": "release",
            "message_package": "livox_ros_driver",
            "workspace": "/tmp/ws",
            "events": {"skip_no_point": 1, "buffer_drops": 0,
                       "loop_back": 0},
        },
        "sensor": {"driver": "livox driver",
                   "extrinsics_T_lidar_in_imu_m": "0, 0, 0",
                   "extrinsics_R": "1, 0, 0, 0, 1, 0, 0, 0, 1"},
        "git": {"branch": "main", "commit": "abc123", "dirty": "no"},
        "lag": {"resets": 0, "samples_valid": 1, "incomparable_samples": 0},
        "recorder": {
            "chunk_seconds": 20.0,
            "chunks_written": 1,
            "duration_s": 20.0,
            "points_written": points,
            "registered_scans_written": 2,
            "input_scans_received": 2,
            "registered_pct": 100.0,
            "imu_samples_written": 2,
            "odom_samples_written": 2,
            "late_imu": 0,
            "late_odom": 0,
            "chunks_skipped": 0,
            "pending_overflow": 0,
            "min_free_gb": 1.0,
            "queue": {"total_dropped": 0, "total_received": 7,
                      "dropped": {"cloud": 0, "imu": 0, "odom": 0, "input": 0}},
            "started_host_time": "2026-01-01T00:00:00+0000",
            "finished_host_time": "2026-01-01T00:00:20+0000",
        },
    }))
    _write(os.path.join(root, "index.csv"),
           "chunk,chunk_start_s,chunk_end_s,points,registered_scans,"
           "input_scans,registered_pct,imu_samples,odom_samples,"
           "late_imu,late_odom,status,reason\n"
           "0,100.0,120.0,%d,2,2,100.0,2,2,0,0,complete,watermark\n" % points)
    _write(os.path.join(root, "health.csv"),
           "recording_active,cpu_pct,cpu_temp_c,mem_used_pct,disk_free_gb,"
           "queue_overflow_total,dropped_cloud,dropped_imu,dropped_odom,"
           "input_hz,cloud_hz,imu_hz,odom_hz,fastlio_lag_s,lag_valid,"
           "lag_resets,fastlio_skip_events,fastlio_buffer_drops\n"
           "1,20.0,50.0,40.0,10.0,0,0,0,0,10,10,200,10,-0.1,1,0,1,0\n")
    hdr = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\n"
           "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
           "WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
           "POINTS %d\nDATA binary\n" % (points, points))
    body = b"\x00" * (16 * points)
    if truncate_pcd:
        body = body[:-4]
    with open(os.path.join(root, "chunk_0000.pcd"), "wb") as fh:
        fh.write(hdr.encode("ascii") + body)
    imu_rows = "".join("100.%03d,100.%03d,0,0,1,0,0,0\n" % (i * 5, i * 5)
                       for i in range(2))
    _write(os.path.join(root, "chunk_0000_imu.csv"),
           "stamp_ros_s,host_stamp_s,acc_x_g,acc_y_g,acc_z_g,"
           "gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s\n" + imu_rows)
    odom_rows = "".join("110.%03d,110.%03d,0,0,0,0,0,0,1,0,0,0,0,0,0\n"
                        % (i * 5, i * 5) for i in range(2))
    _write(os.path.join(root, "chunk_0000_odom.csv"),
           "stamp_ros_s,host_stamp_s,x_m,y_m,z_m,qx,qy,qz,qw,"
           "vx,vy,vz,wx,wy,wz\n" + odom_rows)


class RecordReportTest(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="rec_report_")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_clean_session_passes(self):
        root = os.path.join(self.tmp, "s1")
        _make_session(root)
        text = record_report.build_report(root)
        self.assertIn("result     : PASS", text)
        self.assertIn("HOW TO READ THIS REPORT", text)
        self.assertIn("registered scans", text)

    def test_missing_session_fails_not_crashes(self):
        root = os.path.join(self.tmp, "empty")
        os.makedirs(root)
        text = record_report.build_report(root)
        self.assertIn("result     : FAIL", text)
        self.assertIn("session.json", text)

    def test_truncated_pcd_fails(self):
        root = os.path.join(self.tmp, "s2")
        _make_session(root, truncate_pcd=True)
        text = record_report.build_report(root)
        self.assertIn("result     : FAIL", text)
        self.assertIn("PCD header vs body size", text)

    def test_not_complete_fails(self):
        root = os.path.join(self.tmp, "s3")
        _make_session(root, status="recording")
        text = record_report.build_report(root)
        self.assertIn("result     : FAIL", text)

    def test_write_creates_file(self):
        root = os.path.join(self.tmp, "s4")
        _make_session(root)
        rc = record_report.main(["record_report.py", root, "--write"])
        self.assertEqual(rc, 0)
        path = os.path.join(root, "final_report.txt")
        self.assertTrue(os.path.isfile(path))
        with open(path) as fh:
            self.assertIn("RECORDING FINAL REPORT", fh.read())


if __name__ == "__main__":
    unittest.main()
