#!/usr/bin/env python3
"""Tests for the estimator lag reported by /api/status.

lag_s = newest LiDAR header stamp - newest odometry header stamp, both ROS time.
It must not be confused with pose_age_s (wall-clock age of the last pose).
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "webapp"))

from app import compute_lag  # noqa: E402


class ComputeLagTest(unittest.TestCase):
    def test_healthy(self):
        out = compute_lag(1000.05, 1000.00)
        self.assertEqual(out["state"], "ok")
        self.assertAlmostEqual(out["lag_s"], 0.05, places=3)
        self.assertFalse(out["warning"])

    def test_behind_threshold(self):
        out = compute_lag(1001.5, 1000.0)
        self.assertEqual(out["state"], "behind")
        self.assertTrue(out["warning"])
        self.assertAlmostEqual(out["lag_s"], 1.5, places=3)

    def test_at_threshold_is_not_a_warning(self):
        out = compute_lag(1001.0, 1000.0)
        self.assertEqual(out["state"], "ok")
        self.assertFalse(out["warning"])

    def test_small_negative_jitter_is_ok(self):
        out = compute_lag(999.95, 1000.0)
        self.assertEqual(out["state"], "ok")
        self.assertAlmostEqual(out["lag_s"], -0.05, places=3)

    def test_missing_timestamps(self):
        for lidar, odom in ((None, 1000.0), (1000.0, None), (0, 1000.0),
                            (1000.0, 0), (float("nan"), 1000.0),
                            (1000.0, float("inf")), ("x", 1000.0)):
            out = compute_lag(lidar, odom)
            self.assertEqual(out["state"], "unknown", (lidar, odom))
            self.assertIsNone(out["lag_s"])
            self.assertEqual(out["reason"], "missing_timestamp")

    def test_bag_loop_or_clock_reset_is_not_a_warning(self):
        # A loop restarts header stamps ~968 s in the past while odometry still
        # has the newest stamp.  That is not "lagging", it is a reset.
        out = compute_lag(5.0, 970.0)
        self.assertEqual(out["state"], "unknown")
        self.assertIsNone(out["lag_s"])
        self.assertFalse(out["warning"])
        self.assertEqual(out["reason"], "timestamp_reset")

    def test_custom_threshold(self):
        out = compute_lag(1002.0, 1000.0, warn_s=2.5)
        self.assertEqual(out["state"], "ok")
        out = compute_lag(1002.6, 1000.0, warn_s=2.5)
        self.assertEqual(out["state"], "behind")


class StatusEndpointTest(unittest.TestCase):
    """The new field must not disturb the existing /api/status contract."""

    def test_previous_fields_are_preserved(self):
        import app as webapp
        webapp.hub.publish(b"", 0, 1000.5, 1, "livox_frame")
        webapp.map_hub.set_pose((1000.0, 1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0))
        webapp.map_hub.set_slam_connection(True, "tcp://test")
        data = webapp.app.test_client().get("/api/status").get_json()

        self.assertTrue({"server_time", "uptime_s", "ros", "cloud",
                         "websocket", "tunnel", "rviz"}.issubset(data))
        self.assertTrue({"connected", "peer", "pose", "pose_age_s",
                         "status", "meta"}.issubset(data["slam"]))
        self.assertTrue({"points", "tiles", "trajectory_points",
                         "slam_connected", "pose_age_s"}.issubset(data["map"]))
        self.assertTrue({"seq", "points", "stamp", "fps"}.issubset(
            data["cloud"]))
        self.assertEqual(data["slam"]["lag_s"], 0.5)
        self.assertEqual(data["slam"]["lag_state"], "ok")

    def test_missing_odometry_reports_unknown(self):
        import app as webapp
        webapp.map_hub.reset()
        webapp.hub.publish(b"", 0, 1000.5, 2, "livox_frame")
        data = webapp.app.test_client().get("/api/status").get_json()
        self.assertIsNone(data["slam"]["lag_s"])
        self.assertEqual(data["slam"]["lag_state"], "unknown")
        self.assertEqual(data["slam"]["lag_reason"], "missing_timestamp")


if __name__ == "__main__":
    unittest.main()
