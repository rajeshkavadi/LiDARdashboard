#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""ROS-free core of the standalone LiDAR recording session.

This module has no ROS import so it can be unit-tested with Python 3
(``tests/test_record_session.py``) and still run under the ROS Melodic Python 2
interpreter.  ``record_session.py`` is the small rospy wrapper around it.

What it provides
----------------
``PcdStreamWriter``      streaming binary PCD writer (x, y, z, intensity as
                         float32).  The header is written with a reserved,
                         fixed width and rewritten with the real point count
                         when the chunk is closed, then the file is renamed from
                         ``<name>.tmp`` to ``<name>.pcd`` atomically.
``CsvWriter``            small CSV writer with an explicit header.
``RecordingSession``     one per chunk directory: routes clouds / IMU / odometry
                         into ``chunk_NNNN.pcd``, ``chunk_NNNN_imu.csv``,
                         ``chunk_NNNN_odom.csv``, and appends ``index.csv`` and
                         ``health.csv`` rows.
``BoundedEventQueue``    bounded producer/consumer queue used between the ROS
                         callbacks and the single writer thread.  Every drop is
                         counted per stream; nothing is discarded silently.
``HealthSampler``        /proc and /sys based CPU / memory / temperature /
                         frequency sampling (no psutil dependency).
``pointcloud2_to_bytes`` PointCloud2 -> packed float32 x,y,z,intensity.

Units and conventions are documented in the module constants below and in the
``session.json`` the recorder writes.
"""

from __future__ import division

import errno
import json
import os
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

SCHEMA = "lidar_record_session/1"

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

#: index.csv: one row per closed chunk.  ``scans_processed`` and
#: ``dropped_scans`` are "n/a": FAST-LIO2 exposes no reliable processed/dropped
#: scan counter, and inventing one would be misleading.  ``registered_scans``
#: is the number of /cloud_registered messages actually written, which is a
#: measured value.
INDEX_COLUMNS = (
    "chunk",
    "lidar_start_s",
    "lidar_end_s",
    "host_start_s",
    "host_end_s",
    "points",
    "registered_scans",
    "scans_processed",
    "dropped_scans",
    "imu_samples",
    "odom_samples",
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
    "queue_overflow_total",
    "dropped_cloud",
    "dropped_imu",
    "dropped_odom",
    "fastlio_lag_s",
    "cloud_hz",
    "imu_hz",
    "odom_hz",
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
    import struct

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
# bounded event queue
# ---------------------------------------------------------------------------

class BoundedEventQueue(object):
    """Bounded FIFO between ROS callbacks and the writer thread.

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
        self.reference_stamp = None   # first LiDAR stamp: chunking reference
        self.lidar_start = None
        self.lidar_end = None
        self.host_start = None
        self.host_end = None
        self.cloud_scans = 0
        self.imu_samples = 0
        self.odom_samples = 0


class RecordingSession(object):
    """Writes chunk_NNNN.{pcd,_imu.csv,_odom.csv} + index.csv + health.csv."""

    def __init__(self, session_dir, chunk_seconds=60.0, min_free_bytes=0,
                 index_filename="index.csv", health_filename="health.csv"):
        self.session_dir = ensure_dir(session_dir)
        self.chunk_seconds = float(chunk_seconds)
        self.min_free_bytes = int(min_free_bytes)
        self.index_path = os.path.join(self.session_dir, index_filename)
        self.health_path = os.path.join(self.session_dir, health_filename)
        self._index = CsvWriter(self.index_path, INDEX_COLUMNS)
        self._health = CsvWriter(self.health_path, HEALTH_COLUMNS)
        self._chunk = None
        self._closed = False
        self.health_samples = 0
        self.errors = []
        self.chunks_closed = 0
        self.totals = {"points": 0, "clouds": 0, "imu": 0, "odom": 0}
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
        return self._chunk.index if self._chunk is not None else None

    def chunk_elapsed(self, stamp):
        """Seconds since the current chunk's first LiDAR stamp (None if none)."""
        if self._chunk is None or self._chunk.reference_stamp is None:
            return 0.0
        return float(stamp) - float(self._chunk.reference_stamp)

    def _ensure_chunk(self, stamp, host_stamp):
        if self._chunk is not None:
            return self._chunk
        self._chunk = _Chunk(self.session_dir, self.chunks_closed)
        self._note("chunk_opened",
                   {"chunk": self._chunk.index,
                    "pcd": self._chunk.pcd_path})
        if host_stamp is not None:
            self._chunk.host_start = host_stamp
            self._chunk.host_end = host_stamp
        return self._chunk

    def _touch_host(self, host_stamp):
        if host_stamp is None or self._chunk is None:
            return
        if self._chunk.host_start is None:
            self._chunk.host_start = host_stamp
        self._chunk.host_end = host_stamp

    def _close_chunk(self, status="complete", reason="interval"):
        chunk = self._chunk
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
        row = (
            chunk.index,
            fmt_float(chunk.lidar_start),
            fmt_float(chunk.lidar_end),
            fmt_float(chunk.host_start),
            fmt_float(chunk.host_end),
            int(points),
            chunk.cloud_scans,
            "n/a",
            "n/a",
            chunk.imu_samples,
            chunk.odom_samples,
            status,
            reason,
        )
        self._index.row(row)
        self._index.flush()
        self.totals["points"] += points
        self.totals["clouds"] += chunk.cloud_scans
        self.totals["imu"] += chunk.imu_samples
        self.totals["odom"] += chunk.odom_samples
        self.chunks_closed += 1
        self._chunk = None
        self._note("chunk_closed",
                   {"chunk": chunk.index, "path": path, "points": points,
                    "scans": chunk.cloud_scans, "imu": chunk.imu_samples,
                    "odom": chunk.odom_samples, "status": status,
                    "reason": reason, "pcd_ok": pcd_ok})

    def _note(self, action, payload):
        if self.action is not None:
            try:
                self.action(action, payload)
            except Exception:
                pass

    # -- data --------------------------------------------------------------
    def add_cloud(self, stamp, host_stamp, data, fields, point_step,
                  width, height):
        """Append one registered scan.  Returns the packed point count."""
        if self._closed:
            raise ValueError("session already closed")
        stamp = float(stamp)
        packed, count, missing = pointcloud2_to_bytes(
            data, fields, point_step, width, height)
        # Chunk rollover is decided *before* writing, using the LiDAR stamp as
        # the primary reference, so a scan never straddles two files.
        if (self._chunk is not None
                and self._chunk.reference_stamp is not None
                and stamp - self._chunk.reference_stamp >= self.chunk_seconds):
            self._close_chunk(status="complete", reason="interval")
        chunk = self._ensure_chunk(stamp, host_stamp)
        if chunk.reference_stamp is None:
            chunk.reference_stamp = stamp
        if chunk.lidar_start is None or stamp < chunk.lidar_start:
            chunk.lidar_start = stamp
        if chunk.lidar_end is None or stamp > chunk.lidar_end:
            chunk.lidar_end = stamp
        chunk.pcd.write(packed, count)
        chunk.cloud_scans += 1
        self._touch_host(host_stamp)
        if missing:
            self._note("missing_intensity", {"chunk": chunk.index})
        return count

    def add_imu(self, stamp, host_stamp, values):
        chunk = self._ensure_chunk(float(stamp), host_stamp)
        chunk.imu.row((fmt_float(stamp), fmt_float(host_stamp)) + tuple(values))
        chunk.imu_samples += 1
        self._touch_host(host_stamp)

    def add_odom(self, stamp, host_stamp, values):
        chunk = self._ensure_chunk(float(stamp), host_stamp)
        chunk.odom.row((fmt_float(stamp), fmt_float(host_stamp)) + tuple(values))
        chunk.odom_samples += 1
        self._touch_host(host_stamp)

    def add_health(self, values):
        if self._closed:
            return
        self._health.row(values)
        self.health_samples += 1
        self._health.flush()

    # -- shutdown ----------------------------------------------------------
    def close(self, status="complete", reason="recorder shutdown"):
        """Finalize the active chunk and close index/health (idempotent)."""
        if self._closed:
            return self.summary()
        if self._chunk is not None:
            self._close_chunk(status=status, reason=reason)
        self._index.close()
        self._health.close()
        self._closed = True
        return self.summary()

    def summary(self):
        return {
            "session_dir": self.session_dir,
            "chunks": self.chunks_closed,
            "points": self.totals["points"],
            "registered_scans": self.totals["clouds"],
            "imu_samples": self.totals["imu"],
            "odom_samples": self.totals["odom"],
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
