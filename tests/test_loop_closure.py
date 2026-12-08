#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Regression test for the FAST-LIO2 loop-closure / pose-graph back end.

Run with Python 2 (the ROS node is Python 2 and uses the vendored scipy):

    python2 tests/test_loop_closure.py -v

It builds a small rectangular-room scan set, feeds a drifting odometry
trajectory through ``LoopClosure``, and checks that a loop is detected and the
corrected keyframe poses stay close to the true path.
"""

import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "vendor", "py2"))
sys.path.insert(0, os.path.join(ROOT, "slam_ws", "src",
                                "lidar_slam_bridge", "scripts"))


def _pose(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = [x, y, 0]
    return T


def _room_cloud():
    points = []
    for x in np.arange(-4, 4, 0.25):
        for z in np.arange(0, 2.5, 0.25):
            points.append([x, -3, z])
            points.append([x, 3, z])
    for y in np.arange(-3, 3, 0.25):
        for z in np.arange(0, 2.5, 0.25):
            points.append([-4, y, z])
            points.append([4, y, z])
    return np.asarray(points, dtype=float)


class LoopClosureTest(unittest.TestCase):
    @unittest.skipIf(sys.version_info[0] != 2,
                     "the ROS node and vendored scipy are Python 2")
    def test_loop_is_detected_and_corrects_drift(self):
        from loop_closure import LoopClosure, inv, rotation_angle

        room = _room_cloud()
        true = []
        for i in range(12):
            true.append(_pose(i * 0.55 - 3.3, -3, 0))
        for i in range(10):
            true.append(_pose(3.3, -3 + i * 0.6, math.pi / 2))
        for i in range(12):
            true.append(_pose(3.3 - i * 0.55, 3, math.pi))
        for i in range(10):
            true.append(_pose(-3.3, 3 - i * 0.6, -math.pi / 2))
        for i in range(6):
            true.append(_pose(-3.3 + i * 0.55, -3, 0))

        lc = LoopClosure(keyframe_distance=0.7, keyframe_angle=0.30,
                         search_radius=2.5, min_gap=6, voxel=0.35,
                         icp_max_corr=1.2)
        for i, T in enumerate(true):
            frac = float(i) / len(true)
            odom = _pose(0.5 * frac, -0.4 * frac, 0.08 * frac).dot(T)
            lc.update_odometry(odom, float(i))
            local = (room - T[:3, 3]).dot(T[:3, :3])
            lc.add_frame(local, float(i))

        self.assertGreater(lc.loop_count, 0, "no loop closure was found")
        self.assertGreater(len(lc.keyframes), 5)

        # Compare corrected keyframes with the true path after fixing the
        # gauge at the first keyframe.
        poses = np.asarray([kf["pose"] for kf in lc.keyframes])
        truth = np.asarray([true[min(i * 2, len(true) - 1)]
                            for i in range(len(poses))])
        delta = truth[0].dot(inv(poses[0]))
        aligned = np.asarray([delta.dot(p) for p in poses])
        errors = [np.linalg.norm(a[:3, 3] - t[:3, 3])
                  for a, t in zip(aligned, truth)]
        angles = [rotation_angle(t[:3, :3].T.dot(a[:3, :3]))
                  for a, t in zip(aligned, truth)]
        self.assertLess(float(np.mean(errors)), 0.6,
                        "pose graph did not reduce drift")
        self.assertLess(float(np.mean(angles)), 0.10)


if __name__ == "__main__":
    unittest.main()
