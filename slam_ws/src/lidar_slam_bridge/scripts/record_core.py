#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""ROS-free core of the standalone LiDAR recording session.

This module has no ROS import so it can be unit-tested with Python 3
(``tests/test_record_session.py``) and still run under the ROS Melodic Python 2
interpreter.  ``record_session.py`` is the small rospy wrapper around it.

What it provides
----------------
``PcdStreamWriter``       streaming binary PCD writer (x, y, z, intensity as
                          float32).  The header is written with a reserved,
                          fixed width and rewritten with the real point count
                          when the chunk is closed, then the file is renamed
                          from ``<name>.tmp`` to ``<name>.pcd`` atomically.
``CsvWriter``             small CSV writer with an explicit header.
``RecordingSession``      routes clouds / IMU / odometry / input-scan counts
                          into timestamp-based chunks and appends ``index.csv``
                          and ``health.csv`` rows.
``MultiStreamQueue``      independent bounded FIFO per stream (cloud, imu,
                          odom) with per-stream overflow counters, high-water
                          marks and fair round-robin dequeue, used between the
                          ROS callbacks and the single writer thread.
``LagTracker``            same-clock-domain FAST-LIO2 lag
                          (latest raw input LiDAR stamp - latest registered
                          cloud stamp), with reset / discontinuity handling.
``header_stamp_from_serialized``
                          parses ``std_msgs/Header`` directly from a raw
                          ``rospy.AnyMsg`` buffer (no deserialization), used to
                          count the raw LiDAR input cheaply.
``HealthSampler``         /proc and /sys based CPU / memory / temperature /
                          frequency sampling (no psutil dependency).
``pointcloud2_to_bytes``  PointCloud2 -> packed float32 x,y,z,intensity.

Units and conventions are documented in the module constants below and in the
``session.json`` the recorder writes.
"""

from __future__ import division

import errno
import json
import math
import os
import struct
import threading
import time
from collections import deque

try:
    import numpy as np
except ImportError:  # pragma: no cover - ROS hosts always have numpy
    np = None


# ---------------------------------------------------------------------------
# Format definitions.  These are the published contract of the recording
# format; do not reorder columns without bumping the session schema.
# ---------------------------------------------------------------------------

SCHEMA = "lidar_record_session/2"

PCD_FIELDS = ("x", "y", "z", "intensity")

#: FAST-LIO2 / cloud_registered intensity comes from the Livox reflectivity and
#: is copied through unchanged by the driver and by FAST-LIO2.
PCD_INTENSITY_NOTE = (
    "float32 per-point intensity copied from the Livox reflectivity code via "
    "FAST-LIO2; sensor-defined, not calibrated surface reflectance"
)

#: IMU columns.  The Livox driver publishes linear acceleration in g and
#: angular velocity in rad/s (LivoxLidarImuRawPoint / lidar_imu_data_queue.h:
#: "Unit:g" and "Unit:rad/s").  The recorder does NOT convert units.
IMU_COLUMNS = (
    "stamp_ros_s",
    "host_stamp_s",
    "acc_x_g",
    "acc_y_g",
    "acc_z_g",
    "gyro_x_rad_s",
    "gyro_y_rad_s",
    "gyro_z_rad_s",
)

ODOM_COLUMNS = (
    "stamp_ros_s",
    "host_stamp_s",
    "x_m",
    "y_m",
    "z_m",
    "qx",
    "qy",
    "qz",
    "qw",
    "twist_linear_x_m_s",
    "twist_linear_y_m_s",
    "twist_linear_z_m_s",
    "twist_angular_x_rad_s",
    "twist_angular_y_rad_s",
    "twist_angular_z_rad_s",
)

#: index.csv: one row per closed chunk.
#:
#: Measurement semantics (read this before using the numbers):
#:   ``input_scans``       raw LiDAR input messages whose *header stamp* falls
#:                         in this chunk's interval.  Measured on the wire with
#:                         ``rospy.AnyMsg`` (no deserialization).
#:   ``registered_scans``  /cloud_registered messages actually written to this
#:                         chunk.  Measured.
#:   ``registered_pct``    100 * registered_scans / input_scans for this chunk.
#:                         This is an observed output/input ratio, NOT a proof
#:                         that FAST-LIO2 dropped the difference: the two
#:                         counters live in slightly different windows (the
#:                         registered cloud is stamped at scan END, the input at
#:                         scan START) and startup/shutdown boundaries truncate
#:                         both.  A scan straddling a boundary can be counted on
#:                         the input side in chunk k and on the cloud side in
#:                         chunk k+1.
#:   ``scans_processed`` / ``dropped_scans``
#:                         "n/a": FAST-LIO2 exposes no reliable per-scan
#:                         processed/dropped counter.  ``No point, skip this
#:                         scan`` and ``lidar buffer full`` are only log lines;
#:                         their event counts are reported at session level in
#:                         ``session.json`` (``fastlio.events``), never invented
#:                         per chunk.
#:   ``late_imu`` / ``late_odom``
#:                         rows that arrived after their chunk had already been
#:                         closed (beyond the reorder window) and were therefore
#:                         written to the oldest open chunk.  They are counted,
#:                         never dropped silently.
INDEX_COLUMNS = (
    "chunk",
    "chunk_start_s",
    "chunk_end_s",
    "lidar_start_s",
    "lidar_end_s",
    "host_start_s",
    "host_end_s",
    "points",
    "registered_scans",
    "input_scans",
    "registered_pct",
    "scans_processed",
    "dropped_scans",
    "imu_samples",
    "odom_samples",
    "late_imu",
    "late_odom",
    "status",
    "reason",
)

HEALTH_COLUMNS = (
    "host_stamp_s",
    "iso_time",
    "cpu_pct",
    "mem_used_mb",
    "mem_total_mb",
    "mem_used_pct",
    "cpu_temp_c",
    "cpu_freq_mhz",
    "disk_free_gb",
    "queue_len",
    "queue_len_cloud",
    "queue_len_imu",
    "queue_len_odom",
    "queue_max_cloud",
    "queue_max_imu",
    "queue_max_odom",
    "queue_overflow_total",
    "dropped_cloud",
    "dropped_imu",
    "dropped_odom",
    "input_scans_total",
    "registered_scans_total",
    "registered_pct",
    "fastlio_lag_s",
    "lag_valid",
    "lag_resets",
    "input_hz",
    "cloud_hz",
    "imu_hz",
    "odom_hz",
    "fastlio_skip_events",
    "fastlio_buffer_drops",
    "recording_active",
)

#: PCD datatype id (sensor_msgs/PointField.datatype) -> numpy dtype string.
_POINTFIELD_DTYPES = {
    1: "<i1",   # INT8
    2: "<u1",   # UINT8
    3: "<i2",   # INT16
    4: "<u2",   # UINT16
    5: "<i4",   # INT32
    6: "<u4",   # UINT32
    7: "<f4",   # FLOAT32
    8: "<f8",   # FLOAT64
}

_UMASK = 0o777


# ---------------------------------------------------------------------------
# small helpers
# ---------------------------------------------------------------------------

def ensure_dir(path, mode=0o777):
    """Create *path* (and parents) and give the leaf directory ``mode``."""
    path = os.path.abspath(path)
    if os.path.isdir(path):
        return path
    parent = os.path.dirname(path)
    if parent and parent != path and not os.path.isdir(parent):
        ensure_dir(parent, mode)
    try:
        os.makedirs(path)
    except OSError as exc:
        if exc.errno != errno.EEXIST:
            raise
    try:
        os.chmod(path, mode)
    except OSError:
        pass
    return path


def chmod_loose(path, mode=0o666):
    try:
        os.chmod(path, mode)
    except OSError:
        pass


def free_bytes(path):
    """Bytes available to an unprivileged user on the filesystem of *path*."""
    st = os.statvfs(path)
    return st.f_bavail * st.f_frsize


def fmt_float(value, digits=9):
    if value is None:
        return ""
    try:
        return ("%." + str(digits) + "f") % float(value)
    except (TypeError, ValueError):
        return ""


def write_json_atomic(path, obj):
    """Write JSON through a temporary file, then rename (never a torn file)."""
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(obj, fh, indent=2, sort_keys=True)
        fh.write("\n")
        fh.flush()
        os.fsync(fh.fileno())
    chmod_loose(tmp, 0o666)
    os.rename(tmp, path)
    chmod_loose(path, 0o666)


def read_json(path, default=None):
    try:
        with open(path, "r") as fh:
            return json.load(fh)
    except (IOError, OSError, ValueError):
        return default


def _field_attr(field, name):
    """PointField or plain dict -> attribute value."""
    if isinstance(field, dict):
        return field.get(name)
    return getattr(field, name)


# ---------------------------------------------------------------------------
# raw message header (rospy.AnyMsg) -> LiDAR stamp, without deserializing
# ---------------------------------------------------------------------------

def header_stamp_from_serialized(buf):
    """Return the ``std_msgs/Header`` stamp of a serialized ROS message.

    Every ROS 1 message that starts with a ``std_msgs/Header`` (both
    ``sensor_msgs/PointCloud2`` and Livox ``CustomMsg``) begins with::

        uint32 seq | uint32 stamp.secs | uint32 stamp.nsecs | <string frame_id>

    so the first 12 bytes are enough.  ``rospy.AnyMsg._buff`` is exactly the
    message body (no 4-byte length prefix), which is what this parser expects.

    Returns ``None`` when the buffer is too short, the nanoseconds field is
    invalid, or the stamp is zero (an uninitialized header is not a usable
    timestamp).  A parse failure is counted by the caller; nothing is guessed.
    """
    if not buf or len(buf) < 12:
        return None
    try:
        _seq, secs, nsecs = struct.unpack("<III", buf[:12])
    except struct.error:
        return None
    if nsecs >= 1000000000:
        return None
    if secs == 0 and nsecs == 0:
        return None
    return secs + nsecs / 1000000000.0


# ---------------------------------------------------------------------------
# PointCloud2 -> packed x, y, z, intensity
# ---------------------------------------------------------------------------

def pointcloud2_to_bytes(data, fields, point_step, width, height):
    """Convert a PointCloud2 payload to packed little-endian float32 rows.

    Returns ``(packed_bytes, count, missing_intensity)``.  ``x``/``y``/``z`` are
    required; ``intensity`` is optional and filled with zeros when absent (the
    FAST-LIO2 cloud always has it).  ``point_step`` may contain padding and the
    normal/curvature fields PCL adds, so fields are read at their declared
    offsets instead of assuming a contiguous layout.
    """
    count = int(width) * int(height)
    if count <= 0 or not data:
        return b"", 0, False

    by_name = {}
    for field in fields:
        by_name[_field_attr(field, "name")] = field

    for required in ("x", "y", "z"):
        if required not in by_name:
            raise ValueError("PointCloud2 has no '%s' field (fields: %s)"
                             % (required, sorted(by_name)))

    point_step = int(point_step)
    if point_step <= 0:
        raise ValueError("PointCloud2 point_step is %r" % (point_step,))

    if np is None:  # pragma: no cover - numpy is a hard dependency on ROS hosts
        return _pointcloud2_to_bytes_struct(data, by_name, point_step, count)

    out = np.empty(count, dtype=[("x", "<f4"), ("y", "<f4"),
                                 ("z", "<f4"), ("i", "<f4")])
    for name in ("x", "y", "z"):
        out[name] = _read_field_column(data, by_name[name], point_step, count)

    intensity = by_name.get("intensity")
    missing = intensity is None
    if missing:
        out["i"] = 0.0
    else:
        out["i"] = _read_field_column(data, intensity, point_step, count)

    return out.tobytes(), count, missing


def _read_field_column(data, field, point_step, count):
    datatype = int(_field_attr(field, "datatype"))
    offset = int(_field_attr(field, "offset"))
    dtype = _POINTFIELD_DTYPES.get(datatype)
    if dtype is None:
        raise ValueError("unsupported PointField datatype %r for '%s'"
                         % (datatype, _field_attr(field, "name")))
    itemsize = int(np.dtype(dtype).itemsize)
    # A message carrying ``count`` points must contain ``count * point_step``
    # bytes; the field ends at ``offset + (count - 1) * point_step + itemsize``
    # and that is always <= count * point_step for a sane offset.  Checking the
    # whole point avoids accepting a payload whose last point is truncated.
    need = max(offset + (count - 1) * point_step + itemsize, count * point_step)
    if len(data) < need:
        raise ValueError(
            "PointCloud2 payload is %d bytes but %d points x %d bytes need %d"
            % (len(data), count, point_step, need))
    column = np.ndarray(shape=(count,), dtype=dtype, buffer=data,
                        offset=offset, strides=(point_step,))
    if datatype == 7:
        return column
    return column.astype(np.float32)


def _pointcloud2_to_bytes_struct(data, by_name, point_step, count):
    """Fallback used only when numpy is missing (kept for completeness)."""
    def unpack(name):
        field = by_name[name]
        datatype = int(_field_attr(field, "datatype"))
        offset = int(_field_attr(field, "offset"))
        code = {1: "b", 2: "B", 3: "h", 4: "H", 5: "i", 6: "I",
                7: "f", 8: "d"}[datatype]
        fmt = "<" + code
        return struct.Struct(fmt), offset

    x, ox = unpack("x")
    y, oy = unpack("y")
    z, oz = unpack("z")
    missing = "intensity" not in by_name
    if missing:
        i = ox
        ifmt = None
    else:
        ifmt, i = unpack("intensity")

    out = bytearray()
    for n in range(count):
        base = n * point_step
        row = [x.unpack_from(data, base + ox)[0],
               y.unpack_from(data, base + oy)[0],
               z.unpack_from(data, base + oz)[0],
               ifmt.unpack_from(data, base + i)[0] if ifmt else 0.0]
        out += struct.pack("<4f", *row)
    return bytes(out), count, missing


# ---------------------------------------------------------------------------
# writers
# ---------------------------------------------------------------------------

def pcd_header(width, points):
    """Binary PCD header with fixed-width numeric fields.

    Fixed widths matter: the header is written once at open time and rewritten
    in place when the chunk closes, so every header must have the same length.
    """
    return (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        "WIDTH %-20d\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS %-20d\n"
        "DATA binary\n" % (int(width), int(points))
    )


class PcdStreamWriter(object):
    """Streaming binary PCD writer; the data never accumulates in RAM."""

    def __init__(self, path, file_mode=0o666):
        self.path = os.path.abspath(path)
        self.tmp_path = self.path + ".tmp"
        self.file_mode = file_mode
        self.points = 0
        self._closed = False
        self._f = open(self.tmp_path, "wb")
        chmod_loose(self.tmp_path, file_mode)
        header = pcd_header(0, 0)
        # The file is opened in binary mode under both Python 2 and 3, so the
        # ASCII header must be encoded explicitly.
        self._header_len = len(header.encode("ascii"))
        self._f.write(header.encode("ascii"))

    def write(self, packed, count):
        if self._closed:
            raise ValueError("PCD writer already closed")
        count = int(count)
        if count <= 0 or not packed:
            return
        expected = count * 16
        if len(packed) != expected:
            raise ValueError("packed point payload is %d bytes, expected %d "
                             "(%d points x 16)" % (len(packed), expected, count))
        self._f.write(packed)
        self.points += count

    def finalize(self):
        """Rewrite the header with the real count and rename .tmp -> .pcd."""
        if self._closed:
            return self.path, self.points
        header = pcd_header(self.points, self.points).encode("ascii")
        if len(header) != self._header_len:
            raise ValueError("PCD header length changed (%d -> %d)"
                             % (self._header_len, len(header)))
        self._f.flush()
        os.fsync(self._f.fileno())
        self._f.seek(0)
        self._f.write(header)
        self._f.flush()
        os.fsync(self._f.fileno())
        self._f.close()
        self._closed = True
        os.rename(self.tmp_path, self.path)
        chmod_loose(self.path, self.file_mode)
        return self.path, self.points

    def abort(self):
        """Close and delete the temporary file (used when writing failed)."""
        if self._closed:
            return
        try:
            self._f.close()
        except Exception:
            pass
        self._closed = True
        try:
            os.unlink(self.tmp_path)
        except OSError:
            pass


class CsvWriter(object):
    """CSV file with a fixed header, flushed on close."""

    def __init__(self, path, columns, file_mode=0o666):
        self.path = os.path.abspath(path)
        self._f = open(self.path, "w")
        chmod_loose(self.path, file_mode)
        self._f.write(",".join(columns) + "\n")
        self.rows = 0

    def row(self, values):
        self._f.write(",".join(_csv_cell(v) for v in values) + "\n")
        self.rows += 1

    def flush(self):
        self._f.flush()

    def close(self):
        try:
            self._f.flush()
            os.fsync(self._f.fileno())
        finally:
            self._f.close()
        chmod_loose(self.path, 0o666)


def _csv_cell(value):
    if value is None:
        return ""
    if isinstance(value, float):
        return repr(value)
    return str(value)


# ---------------------------------------------------------------------------
# bounded queues
# ---------------------------------------------------------------------------

class BoundedEventQueue(object):
    """Bounded single FIFO between ROS callbacks and the writer thread.

    Kept for compatibility with earlier tests.  ``record_session.py`` uses
    :class:`MultiStreamQueue` instead, so a 200 Hz IMU stream can never fill
    the queue that a point cloud needs.

    When the queue is full the *incoming* message is dropped and counted, so
    already queued data keeps its order.  ``received``/``dropped`` are per
    stream; nothing is dropped without a counter and a log line.
    """

    def __init__(self, maxlen=40):
        self.maxlen = max(1, int(maxlen))
        self._q = deque()
        self._cv = threading.Condition()
        self._closed = False
        self.received = {}
        self.dropped = {}
        self.total_received = 0
        self.total_dropped = 0

    def put(self, kind, item):
        with self._cv:
            self.received[kind] = self.received.get(kind, 0) + 1
            self.total_received += 1
            if len(self._q) >= self.maxlen:
                self.dropped[kind] = self.dropped.get(kind, 0) + 1
                self.total_dropped += 1
                return False
            self._q.append((kind, item))
            self._cv.notify()
            return True

    def get(self, timeout=0.5):
        deadline = time.time() + timeout
        with self._cv:
            while not self._q:
                if self._closed:
                    return None
                remaining = deadline - time.time()
                if remaining <= 0:
                    return None
                self._cv.wait(remaining)
            return self._q.popleft()

    def close(self):
        with self._cv:
            self._closed = True
            self._cv.notify_all()

    def size(self):
        with self._cv:
            return len(self._q)

    def snapshot(self):
        with self._cv:
            return {
                "maxlen": self.maxlen,
                "length": len(self._q),
                "received": dict(self.received),
                "dropped": dict(self.dropped),
                "total_received": self.total_received,
                "total_dropped": self.total_dropped,
            }


class MultiStreamQueue(object):
    """Independent bounded FIFO per stream with fair dequeue.

    Why per-stream capacities: the three inputs have very different rates and
    sizes.  A shared queue lets a 200 Hz IMU stream (8 numbers per message)
    occupy every slot a 10 Hz registered cloud (about 380 KB per message) needs,
    so the cloud is dropped for no reason.  Here each stream has its own
    capacity and its own overflow counter.

    Dequeue is round-robin (``cloud``, ``imu``, ``odom``, rotating cursor), so
    no stream can starve another even when one of them is continuously busy.
    When a queue is full the *incoming* message is dropped and counted, so the
    messages already accepted keep their order and the memory bound holds.

    ``high_water[kind]`` is the maximum occupancy ever reached; comparing it
    with ``capacity[kind]`` tells whether a stream ever came close to
    overflowing.  Everything is reported in ``health.csv`` and
    ``session.json``.
    """

    DEFAULT_ORDER = ("cloud", "imu", "odom")

    def __init__(self, capacities, order=None):
        self.order = tuple(order or self.DEFAULT_ORDER)
        self.capacity = {}
        self._q = {}
        self._stats = {}
        for kind in self.order:
            cap = int(capacities.get(kind, 1))
            self.capacity[kind] = max(1, cap)
            self._q[kind] = deque()
            self._stats[kind] = {"received": 0, "dropped": 0, "high_water": 0}
        self._cv = threading.Condition()
        self._cursor = 0
        self._closed = False
        self._total_received = 0
        self._total_dropped = 0

    def _check(self, kind):
        if kind not in self._q:
            raise ValueError("unknown stream %r (known: %s)"
                             % (kind, ", ".join(self.order)))

    def put(self, kind, item):
        """Append one message.  False means it was dropped (and counted)."""
        self._check(kind)
        with self._cv:
            stats = self._stats[kind]
            stats["received"] += 1
            self._total_received += 1
            queue = self._q[kind]
            if len(queue) >= self.capacity[kind]:
                stats["dropped"] += 1
                self._total_dropped += 1
                return False
            queue.append(item)
            if len(queue) > stats["high_water"]:
                stats["high_water"] = len(queue)
            self._cv.notify()
            return True

    def get(self, timeout=0.5):
        """Return ``(kind, item)`` or ``None`` on timeout / a closed empty queue."""
        deadline = time.time() + timeout
        with self._cv:
            while True:
                count = len(self.order)
                for offset in range(count):
                    kind = self.order[(self._cursor + offset) % count]
                    if self._q[kind]:
                        self._cursor = (self._cursor + offset + 1) % count
                        return kind, self._q[kind].popleft()
                if self._closed:
                    return None
                remaining = deadline - time.time()
                if remaining <= 0:
                    return None
                self._cv.wait(remaining)

    def close(self):
        with self._cv:
            self._closed = True
            self._cv.notify_all()

    def size(self, kind=None):
        with self._cv:
            if kind is not None:
                self._check(kind)
                return len(self._q[kind])
            return sum(len(q) for q in self._q.values())

    def lengths(self):
        with self._cv:
            return dict((k, len(q)) for k, q in self._q.items())

    def snapshot(self):
        with self._cv:
            lengths = dict((k, len(q)) for k, q in self._q.items())
            return {
                "order": list(self.order),
                "capacity": dict(self.capacity),
                "length": sum(lengths.values()),
                "lengths": lengths,
                "high_water": dict((k, s["high_water"])
                                   for k, s in self._stats.items()),
                "received": dict((k, s["received"])
                                 for k, s in self._stats.items()),
                "dropped": dict((k, s["dropped"])
                                for k, s in self._stats.items()),
                "total_received": self._total_received,
                "total_dropped": self._total_dropped,
            }


# ---------------------------------------------------------------------------
# same-clock-domain lag
# ---------------------------------------------------------------------------

class LagTracker(object):
    """FAST-LIO2 lag measured inside the LiDAR clock domain.

    ``lag = latest raw input LiDAR header stamp
            - latest registered /cloud_registered header stamp``

    Both numbers come from the sensor-side ROS clock (the bag clock in replay
    mode), so a LiDAR whose UTC is not synced with the host cannot corrupt the
    value: the host clock is never involved.

    At steady state the value is slightly negative (about one scan period),
    because FAST-LIO2 stamps the registered cloud with the scan END while the
    raw input header is the scan START.  It grows positive when timing degrades
    or when FAST-LIO2 falls behind (input advances, output does not).

    Reset handling:
      * an input sample that jumps backwards by more than ``reset_jump``
        seconds, or forward by more than ``max_jump`` seconds, is treated as a
        discontinuity.  The pairing is dropped and the next registered cloud
        re-establishes it; the event is counted in ``resets``.
      * a registered stamp that jumps backwards by more than ``reset_jump`` is
        also a reset (loop closure rebuild, node restart).
      * if ``|lag|`` exceeds ``max_lag`` the two topics are not comparable
        (different epochs, one topic carrying zero/wall time, or a huge stall);
        the sample is reported as invalid rather than as a multi-hour number.
    """

    def __init__(self, reset_jump=2.0, max_jump=600.0, max_lag=600.0):
        self.reset_jump = float(reset_jump)
        self.max_jump = float(max_jump)
        self.max_lag = float(max_lag)
        self.last_input = None
        self.last_registered = None
        self.resets = 0
        self.incomparable = 0

    def note_input(self, stamp):
        stamp = float(stamp)
        if self.last_input is not None:
            delta = stamp - self.last_input
            if delta < -self.reset_jump or delta > self.max_jump:
                self.resets += 1
                self.last_registered = None
        self.last_input = stamp

    def note_registered(self, stamp):
        stamp = float(stamp)
        if (self.last_registered is not None
                and stamp < self.last_registered - self.reset_jump):
            # A backward jump on the output side means the output epoch changed
            # (node restart, loop-closure rebuild).  Drop BOTH sides: the old
            # input stamp belongs to the previous epoch, so keeping it would
            # produce a number from two different clocks.
            self.resets += 1
            self.last_registered = None
            self.last_input = None
        self.last_registered = stamp

    def value(self):
        """Return the lag in seconds, or ``None`` until it is meaningful."""
        if self.last_input is None or self.last_registered is None:
            return None
        lag = self.last_input - self.last_registered
        if abs(lag) > self.max_lag:
            self.incomparable += 1
            return None
        return lag


# ---------------------------------------------------------------------------
# chunked session
# ---------------------------------------------------------------------------

class _Chunk(object):
    def __init__(self, session_dir, index, file_mode=0o666):
        self.index = index
        self.pcd_path = os.path.join(session_dir, "chunk_%04d.pcd" % index)
        self.pcd = PcdStreamWriter(self.pcd_path, file_mode=file_mode)
        self.imu = CsvWriter(os.path.join(session_dir,
                                          "chunk_%04d_imu.csv" % index),
                             IMU_COLUMNS, file_mode=file_mode)
        self.odom = CsvWriter(os.path.join(session_dir,
                                           "chunk_%04d_odom.csv" % index),
                              ODOM_COLUMNS, file_mode=file_mode)
        self.window_start = None      # nominal [start, end) from the LiDAR clock
        self.window_end = None
        self.lidar_start = None       # actual first/last registered scan stamp
        self.lidar_end = None
        self.host_start = None
        self.host_end = None
        self.cloud_scans = 0
        self.input_scans = 0
        self.imu_samples = 0
        self.odom_samples = 0
        self.late_imu = 0
        self.late_odom = 0


class RecordingSession(object):
    """Writes chunk_NNNN.{pcd,_imu.csv,_odom.csv} + index.csv + health.csv.

    Chunking is driven by the LiDAR timestamp, never by callback arrival time:

    * ``origin`` is the first registered scan stamp.
    * chunk ``k`` covers ``[origin + k*chunk_seconds, origin + (k+1)*chunk_seconds)``.
    * a message is written to the chunk that contains *its own* header stamp,
      so IMU/odometry cannot leak into the next file just because it was
      delivered late.
    * a chunk is kept open until the cloud watermark has passed its end by
      ``reorder_seconds`` (default 5 s).  Inside that window a delayed message
      still reaches its correct chunk.  A message older than that (its chunk is
      already closed) is appended to the oldest open chunk and counted in
      ``late_imu`` / ``late_odom``; it is never dropped silently.
    * at most ``max_open_chunks`` (default 4) chunk files exist at once, so a
      stalled cloud stream cannot make the IMU stream open thousands of files.
    * messages seen before the first registered scan are buffered (bounded)
      and flushed into chunk 0 as soon as the origin is known.
    """

    #: How many pre-origin / pending messages are held at most.  At 200 Hz this
    #: is 250 s of IMU, far more than the seconds it normally takes for the
    #: first registered scan to appear.
    PENDING_LIMIT = 50000

    def __init__(self, session_dir, chunk_seconds=60.0, min_free_bytes=0,
                 reorder_seconds=5.0, max_open_chunks=4,
                 index_filename="index.csv", health_filename="health.csv"):
        self.session_dir = ensure_dir(session_dir)
        self.chunk_seconds = float(chunk_seconds)
        if self.chunk_seconds <= 0:
            raise ValueError("chunk_seconds must be > 0")
        self.min_free_bytes = int(min_free_bytes)
        self.reorder_seconds = max(0.0, float(reorder_seconds))
        self.max_open_chunks = max(1, int(max_open_chunks))
        self.index_path = os.path.join(self.session_dir, index_filename)
        self.health_path = os.path.join(self.session_dir, health_filename)
        self._index = CsvWriter(self.index_path, INDEX_COLUMNS)
        self._health = CsvWriter(self.health_path, HEALTH_COLUMNS)
        self._chunks = {}          # open chunk index -> _Chunk
        self._origin = None
        self._next_index = 0       # next chunk index that has never been opened
        self._closed_upto = -1
        self._watermark = None     # latest registered cloud stamp
        self._pending_imu = deque()
        self._pending_odom = deque()
        self._pending_input = deque()
        self._closed = False
        self.health_samples = 0
        self.errors = []
        self.chunks_closed = 0
        self.chunks_skipped = 0
        self.input_unattributed = 0
        self.pending_overflow = 0
        self.totals = {"points": 0, "clouds": 0, "input": 0, "imu": 0,
                       "odom": 0, "late_imu": 0, "late_odom": 0}
        self.action = None  # optional callback(action, payload) for logging

    # -- disk -------------------------------------------------------------
    def free_bytes(self):
        return free_bytes(self.session_dir)

    def disk_ok(self):
        if self.min_free_bytes <= 0:
            return True
        return self.free_bytes() >= self.min_free_bytes

    # -- chunk lifecycle ---------------------------------------------------
    @property
    def chunk_index(self):
        """Index of the newest open chunk (or None when none is open)."""
        if not self._chunks:
            return None
        return max(self._chunks)

    def chunk_elapsed(self, stamp):
        """Seconds since the session origin (0.0 while it is unknown)."""
        if self._origin is None:
            return 0.0
        return float(stamp) - self._origin

    def _timeline_index(self, stamp):
        if self._origin is None:
            return None
        index = int(math.floor((float(stamp) - self._origin)
                               / self.chunk_seconds))
        return index if index > 0 else 0

    def _open_chunk(self, index):
        if index in self._chunks:
            return self._chunks[index]
        chunk = _Chunk(self.session_dir, index)
        start = self._origin + index * self.chunk_seconds
        chunk.window_start = start
        chunk.window_end = start + self.chunk_seconds
        self._chunks[index] = chunk
        if index > self._next_index:
            # A genuine gap in the LiDAR timeline (a stall longer than one
            # chunk).  The missing intervals have no data, so their files are
            # simply absent; the numbering is reported, not hidden.
            self.chunks_skipped += index - self._next_index
            self._note("chunk_gap", {"skipped": index - self._next_index,
                                     "next": index})
        if index >= self._next_index:
            self._next_index = index + 1
        self._note("chunk_opened",
                   {"chunk": chunk.index, "pcd": chunk.pcd_path,
                    "start": chunk.window_start, "end": chunk.window_end})
        return chunk

    def _enforce_open_limit(self):
        while len(self._chunks) > self.max_open_chunks:
            oldest = min(self._chunks)
            self._close_chunk(oldest, status="complete",
                              reason="open chunk limit reached")

    def _chunk_for(self, stamp):
        """Return ``(chunk, late)`` for a message stamped *stamp*."""
        index = self._timeline_index(stamp)
        if index is None:
            return None, False
        if index in self._chunks:
            return self._chunks[index], False
        if index < self._next_index:
            # Its interval has already been closed (or skipped): keep the data
            # in the oldest open chunk and let the caller count it as late.
            if self._chunks:
                return self._chunks[min(self._chunks)], True
            return self._open_chunk(self._next_index), True
        chunk = self._open_chunk(index)
        self._enforce_open_limit()
        return chunk, False

    def _close_ready(self):
        """Close chunks whose window ended more than ``reorder_seconds`` ago."""
        if self._origin is None or self._watermark is None:
            return
        safe = self._watermark - self.reorder_seconds
        for index in sorted(self._chunks):
            chunk = self._chunks[index]
            if chunk.window_end is not None and chunk.window_end <= safe:
                self._close_chunk(index, status="complete",
                                  reason="watermark")
            else:
                break

    def _touch_host(self, chunk, host_stamp):
        if host_stamp is None:
            return
        if chunk.host_start is None:
            chunk.host_start = host_stamp
        chunk.host_end = host_stamp

    def _close_chunk(self, index, status="complete", reason="interval"):
        chunk = self._chunks.pop(index, None)
        if chunk is None:
            return
        points = chunk.pcd.points
        pcd_ok = False
        try:
            path, points = chunk.pcd.finalize()
            pcd_ok = True
        except Exception as exc:
            self.errors.append("chunk %04d PCD finalize failed: %s"
                               % (chunk.index, exc))
            chunk.pcd.abort()
            path = chunk.pcd_path
            status = "partial"
            reason = "pcd finalize failed: %s" % (exc,)
        for name, writer in (("imu", chunk.imu), ("odom", chunk.odom)):
            try:
                writer.close()
            except Exception as exc:
                self.errors.append("chunk %04d %s close failed: %s"
                                   % (chunk.index, name, exc))
                status = "partial"
        if chunk.input_scans > 0:
            pct = fmt_float(100.0 * chunk.cloud_scans / chunk.input_scans, 1)
        else:
            pct = ""
        row = (
            chunk.index,
            fmt_float(chunk.window_start),
            fmt_float(chunk.window_end),
            fmt_float(chunk.lidar_start),
            fmt_float(chunk.lidar_end),
            fmt_float(chunk.host_start),
            fmt_float(chunk.host_end),
            int(points),
            chunk.cloud_scans,
            chunk.input_scans,
            pct,
            "n/a",   # scans_processed: not exposed by FAST-LIO2
            "n/a",   # dropped_scans:   not exposed by FAST-LIO2
            chunk.imu_samples,
            chunk.odom_samples,
            chunk.late_imu,
            chunk.late_odom,
            status,
            reason,
        )
        self._index.row(row)
        self._index.flush()
        self.totals["points"] += points
        self.totals["imu"] += chunk.imu_samples
        self.totals["odom"] += chunk.odom_samples
        self.totals["late_imu"] += chunk.late_imu
        self.totals["late_odom"] += chunk.late_odom
        self.chunks_closed += 1
        self._closed_upto = max(self._closed_upto, index)
        self._note("chunk_closed",
                   {"chunk": chunk.index, "path": path, "points": points,
                    "scans": chunk.cloud_scans, "input": chunk.input_scans,
                    "imu": chunk.imu_samples, "odom": chunk.odom_samples,
                    "late_imu": chunk.late_imu, "late_odom": chunk.late_odom,
                    "status": status, "reason": reason, "pcd_ok": pcd_ok})

    def _note(self, action, payload):
        if self.action is not None:
            try:
                self.action(action, payload)
            except Exception:
                pass

    # -- origin / pending ---------------------------------------------------
    def _set_origin(self, stamp):
        self._origin = float(stamp)
        self._note("origin", {"origin": self._origin})

        while self._pending_input:
            self._append_input(self._pending_input.popleft())
        while self._pending_imu:
            item = self._pending_imu.popleft()
            self._append_imu(*item)
        while self._pending_odom:
            item = self._pending_odom.popleft()
            self._append_odom(*item)
        self._enforce_open_limit()

    def _pending_drop(self, queue, what):
        queue.popleft()
        self.pending_overflow += 1
        self.errors.append("pre-origin %s buffer overflow: %d message(s) "
                           "dropped before the first registered scan"
                           % (what, 1))

    # -- data --------------------------------------------------------------
    def add_cloud(self, stamp, host_stamp, data, fields, point_step,
                  width, height):
        """Append one registered scan.  Returns the packed point count."""
        if self._closed:
            raise ValueError("session already closed")
        stamp = float(stamp)
        packed, count, missing = pointcloud2_to_bytes(
            data, fields, point_step, width, height)
        if self._origin is None:
            self._set_origin(stamp)
        chunk, late = self._chunk_for(stamp)
        if chunk is None:
            raise ValueError("cannot place cloud at %r" % (stamp,))
        if late:
            # A registered cloud older than the reorder window is still real
            # data; it is appended to the oldest open chunk and recorded there.
            self._note("late_cloud", {"stamp": stamp, "chunk": chunk.index})
        if chunk.lidar_start is None or stamp < chunk.lidar_start:
            chunk.lidar_start = stamp
        if chunk.lidar_end is None or stamp > chunk.lidar_end:
            chunk.lidar_end = stamp
        chunk.pcd.write(packed, count)
        chunk.cloud_scans += 1
        # Counted when written, not when the chunk closes, so health.csv shows
        # the live registered/input ratio instead of only finished chunks.
        self.totals["clouds"] += 1
        self._touch_host(chunk, host_stamp)
        if missing:
            self._note("missing_intensity", {"chunk": chunk.index})
        if self._watermark is None or stamp > self._watermark:
            self._watermark = stamp
            self._close_ready()
        return count

    def add_imu(self, stamp, host_stamp, values):
        if self._closed:
            raise ValueError("session already closed")
        item = (float(stamp), host_stamp, tuple(values))
        if self._origin is None:
            if len(self._pending_imu) >= self.PENDING_LIMIT:
                self._pending_drop(self._pending_imu, "IMU")
            self._pending_imu.append(item)
            return
        self._append_imu(*item)

    def _append_imu(self, stamp, host_stamp, values):
        chunk, late = self._chunk_for(stamp)
        if chunk is None:
            return 0
        chunk.imu.row((fmt_float(stamp), fmt_float(host_stamp))
                      + tuple(values))
        chunk.imu_samples += 1
        if late:
            chunk.late_imu += 1
        self._touch_host(chunk, host_stamp)
        return 1

    def add_odom(self, stamp, host_stamp, values):
        if self._closed:
            raise ValueError("session already closed")
        item = (float(stamp), host_stamp, tuple(values))
        if self._origin is None:
            if len(self._pending_odom) >= self.PENDING_LIMIT:
                self._pending_drop(self._pending_odom, "odometry")
            self._pending_odom.append(item)
            return
        self._append_odom(*item)

    def _append_odom(self, stamp, host_stamp, values):
        chunk, late = self._chunk_for(stamp)
        if chunk is None:
            return 0
        chunk.odom.row((fmt_float(stamp), fmt_float(host_stamp))
                       + tuple(values))
        chunk.odom_samples += 1
        if late:
            chunk.late_odom += 1
        self._touch_host(chunk, host_stamp)
        return 1

    def note_input_scan(self, stamp):
        """Count one raw LiDAR input message (measured on the wire)."""
        if self._closed:
            return
        self.totals["input"] += 1
        stamp = float(stamp)
        if self._origin is None:
            if len(self._pending_input) >= self.PENDING_LIMIT:
                self._pending_drop(self._pending_input, "input-count")
            self._pending_input.append(stamp)
            return
        self._append_input(stamp)

    def _append_input(self, stamp):
        index = self._timeline_index(stamp)
        if index is None:
            return
        if index in self._chunks:
            self._chunks[index].input_scans += 1
        elif index < self._next_index:
            # Its chunk is gone; keep the total, do not invent a per-chunk row.
            self.input_unattributed += 1
        else:
            chunk = self._open_chunk(index)
            self._enforce_open_limit()
            chunk.input_scans += 1

    def add_health(self, values):
        if self._closed:
            return
        self._health.row(values)
        self.health_samples += 1
        self._health.flush()

    # -- shutdown ----------------------------------------------------------
    def close(self, status="complete", reason="recorder shutdown"):
        """Finalize open chunks and close index/health (idempotent)."""
        if self._closed:
            return self.summary()
        if self._origin is None and (self._pending_input
                                     or self._pending_imu
                                     or self._pending_odom):
            # No registered scan ever arrived: anchor the timeline on the first
            # data we do have so the buffered rows are still written to chunk 0.
            first = None
            for queue in (self._pending_input, self._pending_imu,
                          self._pending_odom):
                if queue:
                    candidate = queue[0]
                    if isinstance(candidate, tuple):
                        candidate = candidate[0]
                    if first is None or candidate < first:
                        first = candidate
            self._set_origin(first)
        for index in sorted(self._chunks):
            self._close_chunk(index, status=status, reason=reason)
        self._index.close()
        self._health.close()
        self._closed = True
        return self.summary()

    def summary(self):
        registered = self.totals["clouds"]
        received = self.totals["input"]
        pct = None
        if received > 0:
            pct = 100.0 * registered / received
        return {
            "session_dir": self.session_dir,
            "chunks": self.chunks_closed,
            "chunks_skipped": self.chunks_skipped,
            "points": self.totals["points"],
            "registered_scans": registered,
            "input_scans": received,
            "registered_pct": pct,
            "input_unattributed": self.input_unattributed,
            "imu_samples": self.totals["imu"],
            "odom_samples": self.totals["odom"],
            "late_imu": self.totals["late_imu"],
            "late_odom": self.totals["late_odom"],
            "pending_overflow": self.pending_overflow,
            "reorder_seconds": self.reorder_seconds,
            "health_samples": self.health_samples,
            "errors": list(self.errors),
        }


# ---------------------------------------------------------------------------
# health sampling
# ---------------------------------------------------------------------------

def _read_cpu_ticks():
    with open("/proc/stat", "r") as fh:
        parts = fh.readline().split()
    values = [int(v) for v in parts[1:]]
    total = sum(values)
    idle = values[3] + (values[4] if len(values) > 4 else 0)
    return total, idle


def _read_meminfo():
    info = {}
    with open("/proc/meminfo", "r") as fh:
        for line in fh:
            key, _, rest = line.partition(":")
            if not rest:
                continue
            info[key] = rest.strip()
    total_kb = _kb(info.get("MemTotal"))
    avail_kb = _kb(info.get("MemAvailable"))
    if avail_kb is None:
        avail_kb = _kb(info.get("MemFree"))
    return total_kb, avail_kb


def _kb(text):
    if not text:
        return None
    return int(text.split()[0])


def _read_cpu_temp():
    temps = []
    try:
        zones = sorted(os.listdir("/sys/class/thermal"))
    except OSError:
        return None
    for zone in zones:
        if not zone.startswith("thermal_zone"):
            continue
        path = os.path.join("/sys/class/thermal", zone, "temp")
        try:
            with open(path, "r") as fh:
                value = int(fh.read().strip())
        except (IOError, OSError, ValueError):
            continue
        if value > 1000:  # millidegrees
            value = value / 1000.0
        temps.append(value)
    if not temps:
        return None
    return max(temps)


def _read_cpu_freq():
    freqs = []
    try:
        with open("/proc/cpuinfo", "r") as fh:
            for line in fh:
                if line.startswith("cpu MHz"):
                    freqs.append(float(line.split(":")[1]))
    except (IOError, OSError, ValueError):
        return None
    if freqs:
        return sum(freqs) / len(freqs)
    return None


class HealthSampler(object):
    """Lightweight 1 Hz sampler: /proc and /sys only, no subprocesses."""

    def __init__(self, session_dir):
        self.session_dir = session_dir
        self._last_cpu = _read_cpu_ticks()

    def sample(self):
        total, idle = _read_cpu_ticks()
        dtotal = total - self._last_cpu[0]
        didle = idle - self._last_cpu[1]
        self._last_cpu = (total, idle)
        cpu = 100.0 * (dtotal - didle) / dtotal if dtotal > 0 else 0.0
        if cpu < 0:
            cpu = 0.0

        total_kb, avail_kb = _read_meminfo()
        if total_kb is not None and avail_kb is not None:
            used_mb = (total_kb - avail_kb) / 1024.0
            total_mb = total_kb / 1024.0
            used_pct = 100.0 * (total_kb - avail_kb) / total_kb
        else:
            used_mb = total_mb = used_pct = None

        return {
            "cpu_pct": cpu,
            "mem_used_mb": used_mb,
            "mem_total_mb": total_mb,
            "mem_used_pct": used_pct,
            "cpu_temp_c": _read_cpu_temp(),
            "cpu_freq_mhz": _read_cpu_freq(),
            "disk_free_gb": free_bytes(self.session_dir) / float(1 << 30),
        }
