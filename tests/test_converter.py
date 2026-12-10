#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Byte-for-byte validation of the fast Livox CustomMsg serializer.

Runs under ROS Melodic Python 2 with a workspace that provides
``livox_ros_driver`` (or ``livox_ros_driver2``) on PYTHONPATH:

    source /opt/ros/melodic/setup.bash
    source ~/pdal_dem/fastlio_ws/devel/setup.bash
    python2 tests/test_converter.py -v

The fast path publishes the same bytes the generated genpy ``serialize()``
would produce (header, timebase, point_num, lidar_id, rsvd, points), only built
with numpy instead of one ``CustomPoint`` object per point.  These tests prove
byte equality, field equality and the AnyMsg hand-off, so the wire format can
never silently drift from the message definition.
"""

import io
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CONVERTER_DIR = os.path.join(os.path.dirname(HERE), "slam_ws", "src",
                             "lidar_slam_bridge", "scripts")
sys.path.insert(0, CONVERTER_DIR)

import livox_pc2_to_custom as conv  # noqa: E402

try:
    from livox_ros_driver.msg import CustomMsg, CustomPoint
except ImportError:  # pragma: no cover - depends on the sourced workspace
    CustomMsg = None
    CustomPoint = None

from std_msgs.msg import Header  # noqa: E402


def make_header(seq, secs, nsecs, frame_id):
    header = Header()
    header.seq = seq
    header.stamp.secs = secs
    header.stamp.nsecs = nsecs
    header.frame_id = frame_id
    return header


def sample_arrays(count=5):
    offsets = np.asarray([0, 1000, 2 ** 31, 2 ** 32 - 1, 123456],
                         dtype=np.uint32)
    x = np.asarray([0.0, -1.5, 3.25, 100.125, -0.0009765625],
                   dtype=np.float32)
    y = np.asarray([0.5, 2.0, -7.5, 0.0, 42.5], dtype=np.float32)
    z = np.asarray([-0.25, 0.0, 1.0, -100.0, 0.75], dtype=np.float32)
    reflectivity = np.asarray([0, 1, 128, 254, 255], dtype=np.uint8)
    tag = np.asarray([0, 1, 2, 3, 255], dtype=np.uint8)
    line = np.asarray([0, 1, 2, 3, 3], dtype=np.uint8)
    return (offsets[:count], x[:count], y[:count], z[:count],
            reflectivity[:count], tag[:count], line[:count])


@unittest.skipIf(CustomMsg is None, "livox_ros_driver message package missing")
class ConverterSerializationTest(unittest.TestCase):

    def _reference_bytes(self, header, timebase, arrays):
        (offsets, x, y, z, reflectivity, tag, line) = arrays
        message = CustomMsg()
        message.header = header
        message.timebase = np.uint64(timebase)
        message.point_num = np.uint32(x.shape[0])
        message.lidar_id = np.uint8(0)
        message.rsvd = [0, 0, 0]
        points = []
        for i in xrange(x.shape[0]):
            point = CustomPoint()
            point.offset_time = int(offsets[i])
            point.x = float(x[i])
            point.y = float(y[i])
            point.z = float(z[i])
            point.reflectivity = int(reflectivity[i])
            point.tag = int(tag[i])
            point.line = int(line[i])
            points.append(point)
        message.points = points
        buffer = io.BytesIO()
        message.serialize(buffer)
        return buffer.getvalue()

    def test_layout_is_supported(self):
        self.assertTrue(conv.fast_layout_supported(CustomMsg, CustomPoint))

    def test_point_record_is_nineteen_bytes(self):
        self.assertEqual(conv.POINT_BYTES, 19)
        self.assertEqual(conv.POINT_DTYPE.itemsize, 19)

    def test_fast_bytes_equal_genpy_bytes(self):
        arrays = sample_arrays()
        header = make_header(7, 1796742742, 440000000, "livox_frame")
        timebase = 1796742742440000000
        reference = self._reference_bytes(
            make_header(7, 1796742742, 440000000, "livox_frame"),
            timebase, arrays)
        fast = conv.build_payload(header, timebase, arrays[0].shape[0],
                                  conv.points_to_bytes(*arrays))
        self.assertEqual(len(fast), len(reference))
        self.assertEqual(fast, reference,
                         "fast serializer must reproduce genpy bytes exactly")

    def test_fast_bytes_equal_for_1000_points(self):
        rng = np.random.RandomState(3)
        count = 1000
        arrays = (
            np.arange(count, dtype=np.uint32),
            rng.uniform(-50.0, 50.0, count).astype(np.float32),
            rng.uniform(-50.0, 50.0, count).astype(np.float32),
            rng.uniform(-5.0, 5.0, count).astype(np.float32),
            rng.randint(0, 256, count).astype(np.uint8),
            rng.randint(0, 256, count).astype(np.uint8),
            rng.randint(0, 4, count).astype(np.uint8),
        )
        timebase = 1796742742440000000
        reference = self._reference_bytes(
            make_header(1, 1796742742, 440000000, "mid360_frame"),
            timebase, arrays)
        fast = conv.build_payload(
            make_header(1, 1796742742, 440000000, "mid360_frame"),
            timebase, count, conv.points_to_bytes(*arrays))
        self.assertEqual(fast, reference)

    def test_payload_deserializes_to_the_same_fields(self):
        arrays = sample_arrays()
        header = make_header(3, 12, 34, "livox_frame")
        timebase = 1000000000
        payload = conv.build_payload(header, timebase, arrays[0].shape[0],
                                     conv.points_to_bytes(*arrays))
        decoded = CustomMsg()
        decoded.deserialize(payload)
        self.assertEqual(decoded.header.seq, 3)
        self.assertEqual(decoded.header.stamp.secs, 12)
        self.assertEqual(decoded.header.stamp.nsecs, 34)
        self.assertEqual(decoded.header.frame_id, "livox_frame")
        self.assertEqual(decoded.timebase, timebase)
        self.assertEqual(decoded.point_num, arrays[0].shape[0])
        self.assertEqual(len(decoded.points), arrays[0].shape[0])
        for index, point in enumerate(decoded.points):
            self.assertEqual(point.offset_time, int(arrays[0][index]))
            self.assertAlmostEqual(point.x, float(arrays[1][index]), places=6)
            self.assertAlmostEqual(point.y, float(arrays[2][index]), places=6)
            self.assertAlmostEqual(point.z, float(arrays[3][index]), places=6)
            self.assertEqual(point.reflectivity, int(arrays[4][index]))
            self.assertEqual(point.tag, int(arrays[5][index]))
            self.assertEqual(point.line, int(arrays[6][index]))

    def test_anymsg_handoff_is_accepted_by_rospy(self):
        import rospy
        from rospy.msg import args_kwds_to_message
        message = rospy.AnyMsg()
        message._buff = conv.build_payload(
            make_header(1, 1, 1, "f"), 1, 1, conv.points_to_bytes(
                *sample_arrays(count=1)))
        resolved = args_kwds_to_message(CustomMsg, (message,), {})
        self.assertIs(resolved, message)
        buffer = io.BytesIO()
        resolved.serialize(buffer)
        self.assertEqual(buffer.getvalue(), message._buff)


if __name__ == "__main__":
    unittest.main()
