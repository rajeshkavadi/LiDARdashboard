#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Convert Livox sensor_msgs/PointCloud2 to a Livox CustomMsg.

FAST-LIO2's Livox path expects CustomMsg with a per-point ``offset_time``.
The bag produced by the existing driver publishes PointCloud2 with x/y/z,
intensity, tag, line and an absolute per-point ``timestamp`` (float64, ns).
This node uses those real timestamps; it refuses to publish if the field is
missing rather than inventing motion-compensation timing.

Upstream FAST_LIO compiles against ``livox_ros_driver/CustomMsg`` while some
builds (including the Jetson Nano's) are patched for
``livox_ros_driver2/CustomMsg``. The message classes are not interchangeable,
so ``~custom_msg_pkg`` selects the package the running FAST-LIO2 binary uses.

Run under ROS Melodic (Python 2.7). It is a read-only adapter: the original
topic, driver and RViz configuration are untouched.

Parameters (private):
    ~input_topic    default /livox/lidar
    ~output_topic   default /livox/lidar_custom
    ~custom_msg_pkg default livox_ros_driver (or livox_ros_driver2)
    ~frame_override default "" (keep the input frame)
"""

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2

REQUIRED = ("x", "y", "z", "timestamp")


class LivoxPc2ToCustom(object):
    def __init__(self):
        self.input_topic = rospy.get_param("~input_topic", "/livox/lidar")
        self.output_topic = rospy.get_param("~output_topic", "/livox/lidar_custom")
        self.msg_pkg = rospy.get_param("~custom_msg_pkg", "livox_ros_driver")
        self.frame_override = rospy.get_param("~frame_override", "")
        self.frame_count = 0
        self.warned = False
        self._dtype_cache = {}

        self.CustomMsg, self.CustomPoint = self._load_messages(self.msg_pkg)

        self.publisher = rospy.Publisher(
            self.output_topic, self.CustomMsg, queue_size=2)
        self.subscriber = rospy.Subscriber(
            self.input_topic, PointCloud2, self._on_cloud,
            queue_size=2, buff_size=2 ** 24)
        rospy.loginfo("[livox_pc2_to_custom] %s -> %s (%s.msg)" %
                      (self.input_topic, self.output_topic, self.msg_pkg))

    @staticmethod
    def _load_messages(pkg):
        try:
            if pkg == "livox_ros_driver2":
                from livox_ros_driver2.msg import CustomMsg, CustomPoint
            elif pkg == "livox_ros_driver":
                from livox_ros_driver.msg import CustomMsg, CustomPoint
            else:
                raise ValueError("unsupported ~custom_msg_pkg: %s" % pkg)
        except ImportError as exc:
            raise SystemExit(
                "[livox_pc2_to_custom] cannot import %s.msg (%s). Source the "
                "workspace that built that message package, or set "
                "~custom_msg_pkg to the package FAST-LIO2 was compiled "
                "against." % (pkg, exc))
        return CustomMsg, CustomPoint

    def _on_cloud(self, msg):
        fields = dict((f.name, f) for f in msg.fields)
        missing = [name for name in REQUIRED if name not in fields]
        if missing:
            rospy.logerr_throttle(
                5.0,
                "[livox_pc2_to_custom] refusing to publish: missing %s. "
                "FAST-LIO2 needs real per-point timestamps; record with the "
                "Livox driver's CustomMsg or a PointCloud2 that carries them."
                % ", ".join(missing))
            return

        count = msg.width * msg.height
        if count <= 0:
            return

        names = [n for n in ("x", "y", "z", "intensity", "tag", "line",
                             "timestamp") if n in fields]
        cache_key = (tuple(names),
                     tuple(fields[n].offset for n in names),
                     tuple(fields[n].datatype for n in names),
                     int(msg.point_step))
        dtype = self._dtype_cache.get(cache_key)
        if dtype is None:
            formats = []
            for name in names:
                if name == "timestamp":
                    formats.append("<f8" if fields[name].datatype == 8
                                   else "<f4")
                elif name in ("tag", "line"):
                    formats.append("<u1")
                else:
                    formats.append("<f4")
            dtype = np.dtype({
                "names": names,
                "formats": formats,
                "offsets": [fields[n].offset for n in names],
                "itemsize": msg.point_step,
            })
            self._dtype_cache = {cache_key: dtype}
        cloud = np.frombuffer(msg.data, dtype=dtype, count=count)

        header_ns = int(round(msg.header.stamp.to_sec() * 1e9))
        if header_ns <= 0:
            rospy.logerr_throttle(
                5.0, "[livox_pc2_to_custom] header stamp is zero; refusing "
                     "to fabricate a timebase")
            return
        stamps = np.asarray(cloud["timestamp"], dtype=np.float64)
        offsets = np.rint(stamps - header_ns).astype(np.int64)
        offsets = np.clip(offsets, 0, 2 ** 32 - 1)
        span_ns = int(offsets.max()) if count else 0
        if span_ns > 500000000:
            rospy.logwarn_throttle(
                5.0, "[livox_pc2_to_custom] point time span is %.1f ms; "
                     "check whether the timestamp field is absolute ns"
                     % (span_ns / 1e6))

        out = self.CustomMsg()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = (self.frame_override or msg.header.frame_id)
        out.timebase = np.uint64(header_ns)
        out.point_num = np.uint32(count)
        out.lidar_id = np.uint8(0)
        out.rsvd = [0, 0, 0]

        # Vectorised field preparation: only the per-point message objects have
        # to be built in Python (ROS 1 has no typed array of message structs).
        # numpy scalar indexing/int()/min()/max() per point was the dominant
        # cost (~90 ms per 20k-point scan); list conversion moves it into C.
        if "intensity" in names:
            raw = np.nan_to_num(np.asarray(cloud["intensity"],
                                           dtype=np.float32))
            reflectivity = np.clip(np.trunc(raw), 0, 255).astype(np.uint8)
        else:
            reflectivity = np.zeros(count, dtype=np.uint8)
        tags = (np.asarray(cloud["tag"], dtype=np.uint8) if "tag" in names
                else np.zeros(count, dtype=np.uint8))
        lines = (np.asarray(cloud["line"], dtype=np.uint8) if "line" in names
                 else np.zeros(count, dtype=np.uint8))

        xs = cloud["x"].tolist()
        ys = cloud["y"].tolist()
        zs = cloud["z"].tolist()
        offsets = offsets.tolist()
        reflectivity = reflectivity.tolist()
        tags = tags.tolist()
        lines = lines.tolist()

        Point = self.CustomPoint
        points = [None] * count
        for i in xrange(count):
            point = Point()
            point.offset_time = offsets[i]
            point.x = xs[i]
            point.y = ys[i]
            point.z = zs[i]
            point.reflectivity = reflectivity[i]
            point.tag = tags[i]
            point.line = lines[i]
            points[i] = point
        out.points = points
        self.publisher.publish(out)

        self.frame_count += 1
        if self.frame_count % 50 == 0:
            rospy.loginfo(
                "[livox_pc2_to_custom] %d frames, %d points, %.1f ms span" %
                (self.frame_count, count, span_ns / 1e6))


def main():
    rospy.init_node("livox_pc2_to_custom", anonymous=False)
    LivoxPc2ToCustom()
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
