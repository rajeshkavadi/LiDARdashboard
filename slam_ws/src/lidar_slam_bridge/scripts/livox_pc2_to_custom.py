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

Serialization (2026-12-09)
--------------------------
ROS 1 has no typed array of message structs, so building one ``CustomPoint``
object per point costs ~30 ms for a 20k-point scan and genpy then packs every
point separately.  The fast path here builds the *exact same wire bytes* with
numpy: one 19-byte packed record per point
(``uint32 offset_time, float32 x, float32 y, float32 z, uint8 reflectivity,
uint8 tag, uint8 line``), then publishes the pre-serialized body through
``rospy.AnyMsg`` -- the documented way to publish an already-serialized ROS 1
message.  The advertised type/md5sum remain the real CustomMsg, so subscribers
(FAST-LIO2, rosbag, rostopic) cannot tell the difference.

The layout is validated against the imported message class at start-up
(``_slot_types`` and the CustomPoint field sizes); if a build has a different
definition the node falls back to the reference per-point path instead of
emitting a wrong wire format.  ``tests/test_converter.py`` compares the two
paths byte for byte.

Run under ROS Melodic (Python 2.7). It is a read-only adapter: the original
topic, driver and RViz configuration are untouched.

Parameters (private):
    ~input_topic    default /livox/lidar
    ~output_topic   default /livox/lidar_custom
    ~custom_msg_pkg default livox_ros_driver (or livox_ros_driver2)
    ~frame_override default "" (keep the input frame)
    ~fast_serialize default true (false = reference per-point path)
"""

import io
import struct

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

REQUIRED = ("x", "y", "z", "timestamp")

# One CustomPoint on the wire: 4 + 4 + 4 + 4 + 1 + 1 + 1 = 19 bytes, packed by
# genpy's "<I3f3B" struct.  numpy packs this dtype with no padding either.
POINT_DTYPE = np.dtype([
    ("offset_time", "<u4"),
    ("x", "<f4"),
    ("y", "<f4"),
    ("z", "<f4"),
    ("reflectivity", "u1"),
    ("tag", "u1"),
    ("line", "u1"),
])
POINT_BYTES = POINT_DTYPE.itemsize
assert POINT_BYTES == 19, "CustomPoint wire size changed: %d" % POINT_BYTES

CUSTOMPOINT_TYPES = ["uint32", "float32", "float32", "float32",
                     "uint8", "uint8", "uint8"]
CUSTOMMSG_TYPES = ["std_msgs/Header", "uint64", "uint32", "uint8", "uint8[3]",
                   "@POINTS@"]


def fast_layout_supported(msg_class, point_class):
    """True when the imported classes match the layout this node serializes.

    Anything else (a patched message definition) falls back to the reference
    per-point path so an unexpected definition can never be written wrong.
    """
    if list(getattr(point_class, "_slot_types", [])) != CUSTOMPOINT_TYPES:
        return False
    types = list(getattr(msg_class, "_slot_types", []))
    if len(types) != len(CUSTOMMSG_TYPES):
        return False
    for actual, expected in zip(types, CUSTOMMSG_TYPES):
        if expected == "@POINTS@":
            if not actual.endswith("/CustomPoint[]"):
                return False
        elif actual != expected:
            return False
    return True


def points_to_bytes(offset_time, x, y, z, reflectivity, tag, line):
    """Pack one CustomPoint array into the 19-byte-per-point wire blob."""
    count = x.shape[0]
    record = np.empty(count, dtype=POINT_DTYPE)
    record["offset_time"] = offset_time
    record["x"] = x
    record["y"] = y
    record["z"] = z
    record["reflectivity"] = reflectivity
    record["tag"] = tag
    record["line"] = line
    return record.tobytes()


def build_payload(header, timebase, count, point_bytes):
    """Serialize a CustomMsg body: header, scalars, points (no length prefix).

    ``header`` must be a std_msgs/Header with seq/stamp/frame_id already set;
    its generated serializer is used so that part can never drift from the
    message definition.
    """
    buffer = io.BytesIO()
    header.serialize(buffer)
    buffer.write(struct.pack("<QIB", int(timebase), int(count), 0))
    buffer.write(struct.pack("<3B", 0, 0, 0))          # rsvd
    buffer.write(struct.pack("<I", int(count)))
    buffer.write(point_bytes)
    return buffer.getvalue()


class LivoxPc2ToCustom(object):
    def __init__(self):
        self.input_topic = rospy.get_param("~input_topic", "/livox/lidar")
        self.output_topic = rospy.get_param("~output_topic", "/livox/lidar_custom")
        self.msg_pkg = rospy.get_param("~custom_msg_pkg", "livox_ros_driver")
        self.frame_override = rospy.get_param("~frame_override", "")
        self.frame_count = 0
        self.seq = 0
        self._dtype_cache = {}

        self.CustomMsg, self.CustomPoint = self._load_messages(self.msg_pkg)
        self.fast = bool(rospy.get_param("~fast_serialize", True)) and \
            fast_layout_supported(self.CustomMsg, self.CustomPoint)

        self.publisher = rospy.Publisher(
            self.output_topic, self.CustomMsg, queue_size=2)
        self.subscriber = rospy.Subscriber(
            self.input_topic, PointCloud2, self._on_cloud,
            queue_size=2, buff_size=2 ** 24)
        rospy.loginfo(
            "[livox_pc2_to_custom] %s -> %s (%s.msg, %s serialization)" %
            (self.input_topic, self.output_topic, self.msg_pkg,
             "fast numpy" if self.fast else "reference per-point"))
        if not self.fast:
            rospy.logwarn(
                "[livox_pc2_to_custom] message definition does not match the "
                "known CustomMsg layout; using the slower per-point path")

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

    def _make_header(self, msg):
        header = Header()
        header.seq = self.seq
        header.stamp = msg.header.stamp
        header.frame_id = (self.frame_override or msg.header.frame_id)
        return header

    # -- reference path (one Python CustomPoint object per point) ---------
    def _build_message(self, header, timebase, count, point_bytes_arrays):
        (offset_time, x, y, z, reflectivity, tag, line) = point_bytes_arrays
        out = self.CustomMsg()
        out.header = header
        out.timebase = np.uint64(timebase)
        out.point_num = np.uint32(count)
        out.lidar_id = np.uint8(0)
        out.rsvd = [0, 0, 0]
        xs = x.tolist()
        ys = y.tolist()
        zs = z.tolist()
        offsets = offset_time.tolist()
        refl = reflectivity.tolist()
        tags = tag.tolist()
        lines = line.tolist()
        Point = self.CustomPoint
        points = [None] * count
        for i in xrange(count):
            point = Point()
            point.offset_time = offsets[i]
            point.x = xs[i]
            point.y = ys[i]
            point.z = zs[i]
            point.reflectivity = refl[i]
            point.tag = tags[i]
            point.line = lines[i]
            points[i] = point
        out.points = points
        return out

    # -- fast path --------------------------------------------------------
    def _build_raw(self, header, timebase, count, point_bytes_arrays):
        blob = points_to_bytes(*point_bytes_arrays)
        payload = build_payload(header, timebase, count, blob)
        message = rospy.AnyMsg()
        message._buff = payload
        return message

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

        x = np.asarray(cloud["x"], dtype=np.float32)
        y = np.asarray(cloud["y"], dtype=np.float32)
        z = np.asarray(cloud["z"], dtype=np.float32)
        offset_u32 = offsets.astype(np.uint32)

        self.seq += 1
        header = self._make_header(msg)
        arrays = (offset_u32, x, y, z, reflectivity, tags, lines)
        if self.fast:
            out = self._build_raw(header, header_ns, count, arrays)
        else:
            out = self._build_message(header, header_ns, count, arrays)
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
