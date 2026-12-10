#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Benchmark the Livox CustomMsg converter: reference vs fast numpy path.

Run under ROS Melodic Python 2 with a workspace that provides
``livox_ros_driver`` on PYTHONPATH:

    source /opt/ros/melodic/setup.bash
    source ~/pdal_dem/fastlio_ws/devel/setup.bash
    python2 tools/bench_converter.py

It measures the work the node does per scan *excluding* the ROS publish call
(socket write), which is identical for both paths:

  reference : build one CustomPoint object per point + genpy serialize()
  fast      : numpy 19-byte point records + one pre-serialized payload

Reported in milliseconds per scan and as a percentage of one CPU core at
10 Hz.  Nothing is published.
"""

import io
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "slam_ws", "src", "lidar_slam_bridge", "scripts"))

import livox_pc2_to_custom as conv  # noqa: E402
from livox_ros_driver.msg import CustomMsg, CustomPoint  # noqa: E402
from std_msgs.msg import Header  # noqa: E402

COUNT = 19968
REPEATS = 10


def make_header(seq):
    header = Header()
    header.seq = seq
    header.stamp.secs = 1796742742
    header.stamp.nsecs = 440000000
    header.frame_id = "livox_frame"
    return header


def sample_arrays():
    rng = np.random.RandomState(11)
    return (
        np.arange(COUNT, dtype=np.uint32),
        rng.uniform(-40.0, 40.0, COUNT).astype(np.float32),
        rng.uniform(-40.0, 40.0, COUNT).astype(np.float32),
        rng.uniform(-3.0, 3.0, COUNT).astype(np.float32),
        rng.randint(0, 256, COUNT).astype(np.uint8),
        rng.randint(0, 256, COUNT).astype(np.uint8),
        rng.randint(0, 4, COUNT).astype(np.uint8),
    )


def reference_once(arrays):
    (offsets, x, y, z, reflectivity, tag, line) = arrays
    message = CustomMsg()
    message.header = make_header(1)
    message.timebase = np.uint64(1796742742440000000)
    message.point_num = np.uint32(COUNT)
    message.lidar_id = np.uint8(0)
    message.rsvd = [0, 0, 0]
    xs = x.tolist()
    ys = y.tolist()
    zs = z.tolist()
    offs = offsets.tolist()
    refl = reflectivity.tolist()
    tags = tag.tolist()
    lines = line.tolist()
    points = [None] * COUNT
    for i in xrange(COUNT):
        point = CustomPoint()
        point.offset_time = offs[i]
        point.x = xs[i]
        point.y = ys[i]
        point.z = zs[i]
        point.reflectivity = refl[i]
        point.tag = tags[i]
        point.line = lines[i]
        points[i] = point
    message.points = points
    buffer = io.BytesIO()
    message.serialize(buffer)
    return buffer.getvalue()


def fast_once(arrays):
    return conv.build_payload(make_header(1), 1796742742440000000, COUNT,
                              conv.points_to_bytes(*arrays))


def timed(function, arrays):
    best = None
    total = 0.0
    for _ in range(REPEATS):
        started = time.time()
        result = function(arrays)
        elapsed = (time.time() - started) * 1000.0
        total += elapsed
        best = elapsed if best is None else min(best, elapsed)
    return best, total / REPEATS, len(result)


def main():
    arrays = sample_arrays()
    ref_best, ref_avg, ref_bytes = timed(reference_once, arrays)
    fast_best, fast_avg, fast_bytes = timed(fast_once, arrays)
    identical = reference_once(arrays) == fast_once(arrays)
    print("points per scan      : %d" % COUNT)
    print("payload bytes        : %d (reference) / %d (fast)" %
          (ref_bytes, fast_bytes))
    print("byte-identical       : %s" % identical)
    print("reference  best/avg  : %.1f / %.1f ms  (%.0f%% of one core at 10 Hz)"
          % (ref_best, ref_avg, ref_avg * 10.0 / 10.0))
    print("fast       best/avg  : %.1f / %.1f ms  (%.0f%% of one core at 10 Hz)"
          % (fast_best, fast_avg, fast_avg * 10.0 / 10.0))
    print("speed-up             : %.1fx" % (ref_avg / fast_avg))


if __name__ == "__main__":
    main()
