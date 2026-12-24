#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Standalone LiDAR recording node (ROS Melodic / Python 2).

Subscribes to the FAST-LIO2 outputs and streams them to disk as one set of
files per minute::

    /cloud_registered   -> chunk_NNNN.pcd        (binary, x y z intensity)
    /livox/imu          -> chunk_NNNN_imu.csv    (acc in g, gyro in rad/s)
    /Odometry           -> chunk_NNNN_odom.csv   (pose + twist)

It also subscribes to the *raw* LiDAR topic with ``rospy.AnyMsg`` (no
deserialization) to measure the real input scan count without relying on the
driver, and to ``/rosout`` to count FAST-LIO2's own skip / buffer-full log
events as an independent cross-check.

plus ``index.csv`` (one row per chunk), ``health.csv`` (1 Hz system/topic
health) and ``session.json`` (environment + runtime metadata).

Every ROS callback only timestamps the message and appends it to a bounded
per-stream queue (cloud / imu / odom / input-count).  A single writer thread
does the PointCloud2 conversion and the disk I/O, so the callbacks stay cheap,
memory is bounded per stream, and a 200 Hz IMU stream cannot starve the point
clouds.

Usage (normally started by ``scripts/start_record.sh``)::

    python2 record_session.py _session_dir:=/path/to/session \
        _chunk_seconds:=60 _min_free_gb:=1.0 \
        _input_topic:=/livox/lidar \
        _queue_cloud:=20 _queue_imu:=4000 _queue_odom:=400 \
        _reorder_seconds:=5.0

The node never creates a session directory that already contains data; it
expects the caller to have created an empty one.
"""

from __future__ import division

import logging
import os
import sys
import threading
import time
import traceback

import rospy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import Imu, PointCloud2

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import record_core  # noqa: E402


LOG_FORMAT = "%(asctime)s %(levelname)s %(message)s"

#: Dequeue order of the writer queue.  The cursor rotates, so this only fixes
#: the starting point; every stream gets served.
QUEUE_ORDER = ("cloud", "input", "imu", "odom")


def _env(name, default=None):
    value = os.environ.get(name)
    if value is None or value == "":
        return default
    return value


def _env_int(name, default=0):
    try:
        return int(_env(name, default))
    except (TypeError, ValueError):
        return default


def _iso_time(epoch):
    # Python 2.7 returns "+0000" from strftime("%z") even when localtime() is
    # in a non-UTC zone (the Nano is Asia/Kolkata, +0530).  Compute the offset
    # from the C library globals so health.csv/session.json carry the real
    # local offset on both Python 2 and 3.
    lt = time.localtime(epoch)
    if lt.tm_isdst > 0 and time.daylight:
        offset = -time.altzone
    else:
        offset = -time.timezone
    sign = "+" if offset >= 0 else "-"
    offset = abs(int(offset))
    return time.strftime("%Y-%m-%dT%H:%M:%S", lt) + "%s%02d%02d" % (
        sign, offset // 3600, (offset % 3600) // 60)


def _read_os_release():
    path = "/etc/os-release"
    try:
        with open(path, "r") as fh:
            for line in fh:
                if line.startswith("PRETTY_NAME="):
                    return line.split("=", 1)[1].strip().strip('"')
    except (IOError, OSError):
        pass
    return None


def _read_kernel():
    try:
        return os.uname()[2]
    except (AttributeError, IndexError):
        return None


def _read_arch():
    try:
        return os.uname()[4]
    except (AttributeError, IndexError):
        return None


def _as_float(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


class Recorder(object):
    """rospy node that owns a RecordingSession and its writer/health threads."""

    def __init__(self):
        self.session_dir = rospy.get_param("~session_dir", "")
        if not self.session_dir:
            raise ValueError("~session_dir is required")
        self.session_dir = os.path.abspath(os.path.expanduser(self.session_dir))

        self.chunk_seconds = float(rospy.get_param("~chunk_seconds", 60.0))
        self.min_free_gb = float(rospy.get_param("~min_free_gb", 1.0))
        self.cloud_topic = rospy.get_param("~cloud_topic", "/cloud_registered")
        self.imu_topic = rospy.get_param("~imu_topic", "/livox/imu")
        self.odom_topic = rospy.get_param("~odom_topic", "/Odometry")
        self.input_topic = rospy.get_param("~input_topic", "")
        self.input_counter = bool(rospy.get_param("~input_counter", True))
        self.rosout_events = bool(rospy.get_param("~rosout_events", True))
        self.health_interval = float(rospy.get_param("~health_interval", 1.0))
        self.drain_seconds = float(rospy.get_param("~drain_seconds", 15.0))

        # --queue-size is a base scale so N=40 reproduces the documented
        # defaults (imu 4000, odom 400, cloud 20).  An explicit per-stream
        # parameter always wins.
        base = int(rospy.get_param("~queue_size", 40))
        base = max(1, base)
        self.queue_caps = {
            "cloud": max(4, int(rospy.get_param("~queue_cloud",
                                                max(4, base // 2)))),
            "imu": max(1, int(rospy.get_param("~queue_imu", 100 * base))),
            "odom": max(1, int(rospy.get_param("~queue_odom", 10 * base))),
            # Raw input counting is tiny (one float per scan).
            "input": max(50, int(rospy.get_param("~queue_input", 200))),
        }
        self.queue_size = base
        self.reorder_seconds = float(rospy.get_param("~reorder_seconds", 5.0))
        self.max_open_chunks = int(rospy.get_param("~max_open_chunks", 4))
        self.lag_reset_jump = float(rospy.get_param("~lag_reset_jump", 2.0))
        self.lag_max = float(rospy.get_param("~lag_max", 600.0))

        if self.chunk_seconds <= 0:
            raise ValueError("~chunk_seconds must be > 0")
        if self.min_free_gb < 0:
            raise ValueError("~min_free_gb must be >= 0")
        if self.reorder_seconds < 0:
            raise ValueError("~reorder_seconds must be >= 0")

        self.log = logging.getLogger("lidar_record_session")
        self.errors = []
        self._shutdown_reason = None
        self._closing = False
        self._fatal = None
        self._started = False
        self._queue = record_core.MultiStreamQueue(self.queue_caps,
                                                   order=QUEUE_ORDER)
        self._lag = record_core.LagTracker(reset_jump=self.lag_reset_jump,
                                           max_lag=self.lag_max)
        self._sampler = record_core.HealthSampler(self.session_dir)
        self._rates = {"input": _Rate(), "cloud": _Rate(), "imu": _Rate(),
                       "odom": _Rate()}
        self._drop_counts = {"cloud": 0, "imu": 0, "odom": 0, "input": 0}
        self._writer = None
        self._health = None
        self._subs = []

        # Measured (not inferred) counters.
        self.input_received = 0
        self.input_parse_failures = 0
        self.fastlio_events = {"skip_no_point": 0, "buffer_drops": 0,
                               "loop_back": 0, "other_warnings": 0}

        min_free_bytes = int(self.min_free_gb * (1 << 30))
        self.session = record_core.RecordingSession(
            self.session_dir,
            chunk_seconds=self.chunk_seconds,
            min_free_bytes=min_free_bytes,
            reorder_seconds=self.reorder_seconds,
            max_open_chunks=self.max_open_chunks)
        self.session.action = self._on_session_action

        self.session_json_path = os.path.join(self.session_dir,
                                              "session.json")
        self._start_epoch = rospy.get_time()
        self._wall_start = time.time()
        self._metadata = self._build_metadata()
        record_core.write_json_atomic(self.session_json_path, self._metadata)

        self.log.info("session: %s", self.session_dir)
        self.log.info("chunking: %.1f s, reorder %.1f s, max %d open chunks",
                      self.chunk_seconds, self.reorder_seconds,
                      self.max_open_chunks)
        self.log.info("queues: cloud=%d imu=%d odom=%d input=%d (messages)",
                      self.queue_caps["cloud"], self.queue_caps["imu"],
                      self.queue_caps["odom"], self.queue_caps["input"])
        self.log.info("topics: cloud=%s imu=%s odom=%s input=%s",
                      self.cloud_topic, self.imu_topic, self.odom_topic,
                      self.input_topic or "<disabled>")

    # -- metadata ----------------------------------------------------------
    def _build_metadata(self):
        power_mode = _env("RECORD_POWER_MODE", "unknown")
        extrinsics_t = _env("RECORD_EXTRINSICS_T", "unknown")
        extrinsics_r = _env("RECORD_EXTRINSICS_R", "unknown")
        msg_pkg = _env("RECORD_MSG_PKG", "unknown")
        input_format = _env("RECORD_INPUT_FORMAT", "pointcloud2+converter")
        replay_bag = _env("RECORD_REPLAY_BAG", "")
        replay = None
        if replay_bag:
            replay = {
                "bag": replay_bag,
                "seconds": _env_int("RECORD_REPLAY_SECONDS", 0),
                "note": ("VALIDATION MODE: /livox/lidar and /livox/imu were "
                         "replayed from this bag; no Livox driver ran and no "
                         "sensor was connected"),
            }
        if replay_bag:
            driver = ("no driver (validation replay); FAST-LIO2 input: %s"
                      % input_format)
        else:
            driver = ("livox driver; FAST-LIO2 input: %s (message package %s)"
                      % (input_format, msg_pkg))
        return {
            "schema": record_core.SCHEMA,
            "hostname": _env("RECORD_HOSTNAME", os.uname()[1]),
            "platform": {
                "profile": _env("RECORD_PLATFORM", "unknown"),
                "profile_file": _env("RECORD_PROFILE_FILE", None),
                "arch": _read_arch(),
                "selected_by": _env("RECORD_PLATFORM_SOURCE", "unknown"),
            },
            "recording": {
                "session_dir": self.session_dir,
                "root": _env("RECORD_ROOT", None),
                "chunk_seconds": self.chunk_seconds,
                "queue_size": self.queue_size,
                "queues": dict(self.queue_caps),
                "queue_order": list(QUEUE_ORDER),
                "reorder_seconds": self.reorder_seconds,
                "max_open_chunks": self.max_open_chunks,
                "min_free_gb": self.min_free_gb,
                "started_host_time": _iso_time(self._wall_start),
                "started_epoch_s": self._wall_start,
                "invocation": _env("RECORD_INVOCATION", None),
                "run_as_user": _env("RECORD_USER", None),
                "raw_rosbag": _env("RECORD_BAG", "0") == "1",
                "raw_rosbag_path": _env("RECORD_BAG_PATH", None),
                "replay": replay,
            },
            "system": {
                "os": _read_os_release(),
                "kernel": _read_kernel(),
                "ros_distro": _env("RECORD_ROS_DISTRO", _env("ROS_DISTRO")),
                "use_sim_time": bool(rospy.get_param("/use_sim_time", False)),
                "python": sys.version.split()[0],
                "cpu": _env("RECORD_CPU_INFO", None),
            },
            "power": {
                "mode": power_mode,
                "note": ("captured with 'nvpmodel -q' on the Jetson; the "
                         "recording mode never changes the power mode"),
            },
            "slam": {
                "backend": _env("RECORD_BACKEND", "fastlio2"),
                "workspace": _env("RECORD_FASTLIO_WS", None),
                "binary": _env("RECORD_FASTLIO_BIN", None),
                "build_type": _env("RECORD_FASTLIO_BUILD", None),
                "message_package": _env("RECORD_MSG_PKG", None),
                "config_path": _env("RECORD_FASTLIO_CONFIG", None),
                "launch_file": _env("RECORD_LAUNCH_FILE", None),
                "launch_args": _env("RECORD_LAUNCH_ARGS", None),
                "input_format": input_format,
                "input_topic": self.input_topic or None,
                "topics": {
                    "cloud": self.cloud_topic,
                    "imu": self.imu_topic,
                    "odometry": self.odom_topic,
                    "raw_input": self.input_topic or None,
                },
                "message_types": _env("RECORD_MSG_TYPES", None),
                "events": self.fastlio_events,
                "event_note": ("counts of /laserMapping /rosout lines. "
                               "'skip_no_point' is 'No point, skip this scan!', "
                               "'buffer_drops' is 'lidar buffer full' (only "
                               "logged by builds with the lidar_buffer_size "
                               "cap), 'loop_back' is 'lidar loop back'. These "
                               "are event counts, not per-scan counters."),
            },
            "sensor": {
                "driver": driver,
                "config_template": _env("RECORD_SENSOR_CONFIG_TEMPLATE", None),
                "config_runtime": _env("RECORD_SENSOR_CONFIG_RUNTIME", None),
                "extrinsics_T_lidar_in_imu_m": extrinsics_t,
                "extrinsics_R": extrinsics_r,
            },
            "git": {
                "root": _env("RECORD_REPO_ROOT", None),
                "commit": _env("RECORD_GIT_COMMIT", None),
                "branch": _env("RECORD_GIT_BRANCH", None),
                "dirty": _env("RECORD_GIT_DIRTY", None),
            },
            "pcd": {
                "format": "binary",
                "fields": list(record_core.PCD_FIELDS),
                "types": ["float32", "float32", "float32", "float32"],
                "bytes_per_point": 16,
                "frame_id": "camera_init (FAST-LIO2 registered cloud)",
                "note": ("one file per chunk; every chunk contains the "
                         "/cloud_registered scans whose LiDAR stamps fall in "
                         "that chunk, no downsampling, no filtering"),
                "intensity": record_core.PCD_INTENSITY_NOTE,
            },
            "timestamp_conventions": {
                "lidar_ros_s": ("msg.header.stamp in seconds. FAST-LIO2 sets "
                                "it to the scan end time; primary chunking "
                                "reference."),
                "host_s": ("rospy.Time.now() when the recorder callback "
                           "received the message (wall clock unless "
                           "/use_sim_time is set)."),
                "chunking": (
                    "chunk k covers [origin + k*chunk_seconds, origin + "
                    "(k+1)*chunk_seconds) on the LiDAR clock, origin = first "
                    "registered scan stamp. IMU/odometry rows are assigned by "
                    "their own header stamp, not by arrival order. A chunk "
                    "stays open until the cloud watermark has passed its end "
                    "by reorder_seconds; later rows go to the oldest open "
                    "chunk and are counted as late_imu/late_odom."),
                "imu_csv": list(record_core.IMU_COLUMNS),
                "odom_csv": list(record_core.ODOM_COLUMNS),
                "index_csv": list(record_core.INDEX_COLUMNS),
                "health_csv": list(record_core.HEALTH_COLUMNS),
            },
            "lag": {
                "definition": ("fastlio_lag_s = latest raw LiDAR input header "
                               "stamp - latest registered /cloud_registered "
                               "header stamp, both in the sensor/bag clock "
                               "domain. The host clock is never used."),
                "steady_state": ("slightly negative (about one scan period): "
                                 "FAST-LIO2 stamps /cloud_registered with the "
                                 "scan END, the raw input header is the scan "
                                 "START. Positive values mean FAST-LIO2 is "
                                 "falling behind the input."),
                "reset_handling": (
                    "a backwards jump > %.1f s or a forward jump > %.1f s on "
                    "either topic drops the pairing and counts a reset; "
                    "|lag| > %.1f s is reported as invalid (incomparable "
                    "clocks or a huge stall) instead of a bogus number."
                    % (self.lag_reset_jump, self.lag_max, self.lag_max)),
            },
            "input_counter": {
                "topic": self.input_topic or None,
                "method": ("rospy.AnyMsg; only bytes 0-11 (seq + stamp) are "
                           "parsed, the payload is never deserialized"),
                "measured": "raw input message count on that topic",
                "parse_failures": 0,
            },
            "units": {
                "pcd_xyz": "metres",
                "pcd_intensity": "Livox reflectivity code as float32 (raw)",
                "imu_linear_acceleration": (
                    "g. The Livox driver publishes LivoxLidarImuRawPoint "
                    "acc_* in g (lidar_imu_data_queue.h: 'Unit:g') and copies "
                    "them unchanged into sensor_msgs/Imu. The recorder does "
                    "NOT convert to m/s^2."),
                "imu_angular_velocity": "rad/s",
                "odom_position": "metres (camera_init frame)",
                "odom_orientation": "unit quaternion (x, y, z, w)",
                "odom_velocity": (
                    "m/s and rad/s as published; FAST-LIO2 does not populate "
                    "nav_msgs/Odometry.twist, so these columns are normally "
                    "zero and must not be used as measured velocity"),
            },
            "status": "running",
            "recorder": {
                "started_host_time": _iso_time(self._wall_start),
                "chunk_seconds": self.chunk_seconds,
                "queue_size": self.queue_size,
                "queues": dict(self.queue_caps),
                "reorder_seconds": self.reorder_seconds,
                "min_free_gb": self.min_free_gb,
            },
            "errors": [],
        }

    # -- lifecycle ---------------------------------------------------------
    def start(self):
        self._writer = threading.Thread(target=self._writer_loop,
                                        name="record-writer")
        self._writer.daemon = False
        self._writer.start()
        self._health = threading.Thread(target=self._health_loop,
                                        name="record-health")
        self._health.daemon = True
        self._health.start()

        # buff_size only affects PointCloud2 (rospy otherwise caps the receive
        # buffer at 64 KB and large scans are read in many small chunks).
        self._subs = [
            rospy.Subscriber(self.cloud_topic, PointCloud2, self._on_cloud,
                             queue_size=3, buff_size=2 ** 24),
            rospy.Subscriber(self.imu_topic, Imu, self._on_imu,
                             queue_size=2000, buff_size=2 ** 20),
            rospy.Subscriber(self.odom_topic, Odometry, self._on_odom,
                             queue_size=200, buff_size=2 ** 20),
        ]
        if self.input_counter and self.input_topic:
            # AnyMsg: no deserialization, just the raw buffer for the header.
            self._subs.append(
                rospy.Subscriber(self.input_topic, rospy.AnyMsg,
                                 self._on_input, queue_size=200,
                                 buff_size=2 ** 22))
        if self.rosout_events:
            self._subs.append(
                rospy.Subscriber("/rosout", Log, self._on_rosout,
                                 queue_size=200))
        self.log.info("subscribed; waiting for data")
        rospy.on_shutdown(self._on_ros_shutdown)

    def _on_ros_shutdown(self, reason=""):
        self._shutdown_reason = reason or "rospy shutdown"

    # -- callbacks (cheap: timestamp + enqueue) ----------------------------
    def _enqueue(self, kind, item, label):
        if self._queue.put(kind, item):
            return
        self._drop_counts[kind] += 1
        total = self._drop_counts[kind]
        if total == 1 or total % 100 == 0:
            self.log.warning("recorder %s queue full: dropped a %s message "
                             "(%d dropped so far, capacity %d)",
                             kind, label, total, self.queue_caps[kind])

    def _on_cloud(self, msg):
        if self._closing:
            return
        host = rospy.get_time()
        self._rates["cloud"].tick()
        stamp = msg.header.stamp.to_sec()
        self._lag.note_registered(stamp)
        self._enqueue("cloud", (stamp, host, msg), "/cloud_registered")

    def _on_imu(self, msg):
        if self._closing:
            return
        self._rates["imu"].tick()
        item = (msg.header.stamp.to_sec(), rospy.get_time(),
                msg.linear_acceleration.x, msg.linear_acceleration.y,
                msg.linear_acceleration.z, msg.angular_velocity.x,
                msg.angular_velocity.y, msg.angular_velocity.z)
        self._enqueue("imu", item, "IMU")

    def _on_odom(self, msg):
        if self._closing:
            return
        self._rates["odom"].tick()
        pose = msg.pose.pose
        twist = msg.twist.twist
        item = (msg.header.stamp.to_sec(), rospy.get_time(),
                pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y, pose.orientation.z,
                pose.orientation.w,
                twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z)
        self._enqueue("odom", item, "Odometry")

    def _on_input(self, msg):
        """Count the raw LiDAR input without deserializing it."""
        if self._closing:
            return
        self._rates["input"].tick()
        self.input_received += 1
        stamp = record_core.header_stamp_from_serialized(
            getattr(msg, "_buff", None))
        if stamp is None:
            self.input_parse_failures += 1
            if self.input_parse_failures == 1 or self.input_parse_failures % 100 == 0:
                self.log.warning("%s: could not parse the header stamp from %d "
                                 "raw message(s); they are not counted per "
                                 "chunk (type %s?)", self.input_topic,
                                 self.input_parse_failures,
                                 self._connection_type(msg))
            return
        self._lag.note_input(stamp)
        self._enqueue("input", stamp, "raw LiDAR input")

    def _connection_type(self, msg):
        header = getattr(msg, "_connection_header", None) or {}
        return header.get("type", "unknown")

    def _on_rosout(self, msg):
        """Count FAST-LIO2's own skip / buffer-full events."""
        if not self.rosout_events:
            return
        name = (msg.name or "").lstrip("/")
        if not name.startswith("laserMapping"):
            return
        text = msg.msg or ""
        if "No point, skip this scan" in text:
            self.fastlio_events["skip_no_point"] += 1
        elif "lidar buffer full" in text:
            self.fastlio_events["buffer_drops"] += 1
        elif "lidar loop back" in text:
            self.fastlio_events["loop_back"] += 1
        elif msg.level >= 4:  # rosgraph_msgs/Log.WARN
            self.fastlio_events["other_warnings"] += 1

    # -- writer thread -----------------------------------------------------
    def _writer_loop(self):
        while True:
            item = self._queue.get(timeout=0.5)
            if item is None:
                if self._closing and self._queue.size() == 0:
                    break
                continue
            kind, payload = item
            try:
                if kind == "cloud":
                    self._write_cloud(payload)
                elif kind == "input":
                    self.session.note_input_scan(payload)
                elif kind == "imu":
                    self.session.add_imu(payload[0], payload[1], payload[2:])
                else:
                    self.session.add_odom(payload[0], payload[1], payload[2:])
            except Exception:
                detail = traceback.format_exc()
                self._record_error("writer: %s" % detail)
                self._fatal = "writer error"
                self.log.error("writer failed: %s", detail)
                try:
                    rospy.signal_shutdown("recorder writer error")
                except Exception:
                    pass
                break

    def _write_cloud(self, payload):
        stamp, host, msg = payload
        if not self.session.disk_ok():
            free = self.session.free_bytes() / float(1 << 30)
            self._record_error(
                "disk free %.2f GB is below the %.2f GB safety threshold"
                % (free, self.min_free_gb))
            self._fatal = "disk space below threshold"
            rospy.signal_shutdown("disk space below threshold")
            return
        self.session.add_cloud(stamp, host, msg.data, msg.fields,
                               msg.point_step, msg.width, msg.height)
        if not self._started:
            self._started = True
            self.log.info("recording started (first registered scan %.6f)",
                          stamp)

    # -- health thread -----------------------------------------------------
    def _health_loop(self):
        while not rospy.is_shutdown() and not self._closing:
            try:
                sample = self._sampler.sample()
                now = rospy.get_time()
                lag = self._lag.value()
                queue = self._queue.snapshot()
                lengths = queue["lengths"]
                high_water = queue["high_water"]
                dropped = queue["dropped"]
                totals = self.session.totals
                input_total = totals["input"]
                registered_total = totals["clouds"]
                if input_total > 0:
                    pct = "%.1f" % (100.0 * registered_total / input_total)
                else:
                    pct = ""
                row = (
                    record_core.fmt_float(now),
                    _iso_time(time.time()),
                    _num(sample["cpu_pct"]),
                    _num(sample["mem_used_mb"]),
                    _num(sample["mem_total_mb"]),
                    _num(sample["mem_used_pct"]),
                    _num(sample["cpu_temp_c"], 2),
                    _num(sample["cpu_freq_mhz"], 1),
                    _num(sample["disk_free_gb"], 3),
                    queue["length"],
                    lengths.get("cloud", 0),
                    lengths.get("imu", 0),
                    lengths.get("odom", 0),
                    high_water.get("cloud", 0),
                    high_water.get("imu", 0),
                    high_water.get("odom", 0),
                    queue["total_dropped"],
                    dropped.get("cloud", 0),
                    dropped.get("imu", 0),
                    dropped.get("odom", 0),
                    input_total,
                    registered_total,
                    pct,
                    record_core.fmt_float(lag, 3),
                    1 if lag is not None else 0,
                    self._lag.resets,
                    self._rates["input"].take(),
                    self._rates["cloud"].take(),
                    self._rates["imu"].take(),
                    self._rates["odom"].take(),
                    self.fastlio_events["skip_no_point"],
                    self.fastlio_events["buffer_drops"],
                    1 if self._started else 0,
                )
                self.session.add_health(row)
                if not self.session.disk_ok():
                    free = self.session.free_bytes() / float(1 << 30)
                    self._record_error(
                        "disk free %.2f GB fell below the %.2f GB threshold"
                        % (free, self.min_free_gb))
                    self._fatal = "disk space below threshold"
                    self.log.error("stopping: disk free %.2f GB < %.2f GB",
                                   free, self.min_free_gb)
                    rospy.signal_shutdown("disk space below threshold")
                    break
            except Exception:
                self.log.error("health sample failed: %s",
                               traceback.format_exc())
            time.sleep(self.health_interval)

    # -- bookkeeping -------------------------------------------------------
    def _record_error(self, message):
        self.errors.append(message)
        self.session.errors.append(message)

    def _on_session_action(self, action, payload):
        if action == "chunk_opened":
            self.log.info("chunk %04d opened: %s", payload["chunk"],
                          os.path.basename(payload["pcd"]))
        elif action == "chunk_closed":
            self.log.info("chunk %04d closed: %d points, %d registered / %d "
                          "input scans, %d imu, %d odom, late %d/%d (%s/%s)",
                          payload["chunk"], payload["points"],
                          payload["scans"], payload["input"],
                          payload["imu"], payload["odom"],
                          payload["late_imu"], payload["late_odom"],
                          payload["status"], payload["reason"])
            if not payload.get("pcd_ok", True):
                self.log.error("chunk %04d: PCD could not be finalized; the "
                               "data is in %s.tmp", payload["chunk"],
                               payload["path"])
        elif action == "chunk_gap":
            self.log.warning("%d chunk interval(s) had no data before chunk %d",
                             payload["skipped"], payload["next"])
        elif action == "late_cloud":
            self.log.warning("registered scan %.3f arrived after its chunk "
                             "closed; appended to chunk %04d",
                             payload["stamp"], payload["chunk"])
        elif action == "missing_intensity":
            self.log.warning("chunk %04d: /cloud_registered has no intensity "
                             "field; writing zeros", payload["chunk"])

    def shutdown(self):
        if self._closing:
            return
        self._closing = True
        self.log.info("shutting down: %s",
                      self._shutdown_reason or self._fatal or "requested")
        self._queue.close()
        if self._writer is not None:
            self._writer.join(self.drain_seconds)
            if self._writer.is_alive():
                pending = self._queue.size()
                self._record_error(
                    "writer did not drain within %ss; %d queued messages were "
                    "not written" % (self.drain_seconds, pending))
                self.log.error("writer still busy after %ss; %d messages left",
                               self.drain_seconds, pending)

        fatal = self._fatal
        status = "aborted" if fatal else "complete"
        reason = fatal or self._shutdown_reason or "recorder shutdown"
        summary = self.session.close(status=status, reason=reason)

        snap = self._queue.snapshot()
        if snap["total_dropped"]:
            self._record_error("recorder queue overflow: %d messages dropped "
                               "(%s)" % (snap["total_dropped"],
                                         snap["dropped"]))
        if self.input_parse_failures:
            self._record_error("raw input header parse failed for %d message(s)"
                               % self.input_parse_failures)

        metadata = self._metadata
        metadata["status"] = status
        metadata["input_counter"].update({
            "received": self.input_received,
            "counted_per_chunk": summary["input_scans"],
            "parse_failures": self.input_parse_failures,
        })
        metadata["slam"]["events"] = dict(self.fastlio_events)
        metadata["lag"].update({
            "samples_valid": summary["health_samples"],
            "resets": self._lag.resets,
            "incomparable_samples": self._lag.incomparable,
        })
        metadata["recorder"].update({
            "finished_host_time": _iso_time(time.time()),
            "duration_s": time.time() - self._wall_start,
            "shutdown_reason": reason,
            "chunks_written": summary["chunks"],
            "chunks_skipped": summary["chunks_skipped"],
            "points_written": summary["points"],
            "registered_scans_written": summary["registered_scans"],
            "input_scans_received": summary["input_scans"],
            "registered_pct": summary["registered_pct"],
            "input_unattributed": summary["input_unattributed"],
            "imu_samples_written": summary["imu_samples"],
            "odom_samples_written": summary["odom_samples"],
            "late_imu": summary["late_imu"],
            "late_odom": summary["late_odom"],
            "pending_overflow": summary["pending_overflow"],
            "health_samples": summary["health_samples"],
            "queue": snap,
            "errors": list(self.errors),
        })
        metadata["errors"] = list(self.errors)
        record_core.write_json_atomic(self.session_json_path, metadata)

        pct = summary["registered_pct"]
        self.log.info("session %s: %d chunk(s), %d points, %d registered / %d "
                      "input scans (%s), %d imu, %d odom, late %d/%d, "
                      "%d queue drops, status=%s",
                      self.session_dir, summary["chunks"], summary["points"],
                      summary["registered_scans"], summary["input_scans"],
                      "n/a" if pct is None else "%.1f%%" % pct,
                      summary["imu_samples"], summary["odom_samples"],
                      summary["late_imu"], summary["late_odom"],
                      snap["total_dropped"], status)

        if status != "complete":
            # Make a failed session visible to the shell, which reports it and
            # marks the run as failed instead of "successful recording".
            sys.stderr.write("[record_session] FAILED: %s\n" % reason)
            sys.stderr.flush()


class _Rate(object):
    def __init__(self):
        self._n = 0

    def tick(self):
        self._n += 1

    def take(self):
        n = self._n
        self._n = 0
        return n


def _num(value, digits=1):
    if value is None:
        return ""
    return ("%." + str(digits) + "f") % value


def _configure_logging(session_dir):
    logger = logging.getLogger("lidar_record_session")
    logger.setLevel(logging.INFO)
    fmt = logging.Formatter(LOG_FORMAT)
    try:
        handler = logging.FileHandler(os.path.join(session_dir,
                                                   "recording.log"))
        handler.setFormatter(fmt)
        logger.addHandler(handler)
        try:
            os.chmod(handler.baseFilename, 0o666)
        except OSError:
            pass
    except (IOError, OSError):
        pass
    stream = logging.StreamHandler()
    stream.setFormatter(fmt)
    logger.addHandler(stream)
    return logger


def main():
    rospy.init_node("lidar_record_session")
    session_dir = rospy.get_param("~session_dir", "")
    session_dir = os.path.abspath(os.path.expanduser(session_dir))
    if not os.path.isdir(session_dir):
        raise SystemExit("record_session: session directory does not exist: %s"
                         % session_dir)
    _configure_logging(session_dir)
    log = logging.getLogger("lidar_record_session")
    rec = Recorder()
    rec.start()
    try:
        rospy.spin()
    except KeyboardInterrupt:
        pass
    except Exception:
        log.error("fatal: %s", traceback.format_exc())
        rec._record_error(traceback.format_exc())
        rec._fatal = rec._fatal or "unhandled exception"
    finally:
        rec.shutdown()
    # A non-zero status keeps a failed recording from looking successful to
    # scripts/start_record.sh (which reports and exits non-zero as well).
    return 1 if rec._fatal else 0


if __name__ == "__main__":
    sys.exit(main())
