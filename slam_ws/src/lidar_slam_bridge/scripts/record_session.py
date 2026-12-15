#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Standalone LiDAR recording node (ROS Melodic / Python 2).

Subscribes to the FAST-LIO2 outputs and streams them to disk as one set of
files per minute::

    /cloud_registered   -> chunk_NNNN.pcd        (binary, x y z intensity)
    /livox/imu          -> chunk_NNNN_imu.csv    (acc in g, gyro in rad/s)
    /Odometry           -> chunk_NNNN_odom.csv   (pose + twist)

plus ``index.csv`` (one row per chunk), ``health.csv`` (1 Hz system/topic
health) and ``session.json`` (environment + runtime metadata).

Every ROS callback only timestamps the message and appends it to a bounded
queue.  A single writer thread does the PointCloud2 conversion and the disk
I/O, so the callbacks stay cheap and memory is bounded by the queue depth.

Usage (normally started by ``scripts/start_record.sh``)::

    python2 record_session.py _session_dir:=/path/to/session \
        _chunk_seconds:=60 _queue_size:=40 _min_free_gb:=1.0

The node never creates a session directory that already contains data; it
expects the caller to have created an empty one.
"""

from __future__ import division

import json
import logging
import os
import sys
import threading
import time
import traceback

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import record_core  # noqa: E402


LOG_FORMAT = "%(asctime)s %(levelname)s %(message)s"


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
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(epoch)) + \
        time.strftime("%z", time.localtime(epoch))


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
        self.queue_size = int(rospy.get_param("~queue_size", 40))
        self.min_free_gb = float(rospy.get_param("~min_free_gb", 1.0))
        self.cloud_topic = rospy.get_param("~cloud_topic", "/cloud_registered")
        self.imu_topic = rospy.get_param("~imu_topic", "/livox/imu")
        self.odom_topic = rospy.get_param("~odom_topic", "/Odometry")
        self.health_interval = float(rospy.get_param("~health_interval", 1.0))
        self.drain_seconds = float(rospy.get_param("~drain_seconds", 10.0))

        if self.chunk_seconds <= 0:
            raise ValueError("~chunk_seconds must be > 0")
        if self.min_free_gb < 0:
            raise ValueError("~min_free_gb must be >= 0")

        self.log = logging.getLogger("lidar_record_session")
        self.errors = []
        self._shutdown_reason = None
        self._closing = False
        self._fatal = None
        self._started = False
        self._last_cloud_stamp = None
        self._queue = record_core.BoundedEventQueue(self.queue_size)
        self._sampler = record_core.HealthSampler(self.session_dir)
        self._rates = {"cloud": _Rate(), "imu": _Rate(), "odom": _Rate()}
        self._writer = None
        self._health = None

        min_free_bytes = int(self.min_free_gb * (1 << 30))
        self.session = record_core.RecordingSession(
            self.session_dir,
            chunk_seconds=self.chunk_seconds,
            min_free_bytes=min_free_bytes)
        self.session.action = self._on_session_action

        self.session_json_path = os.path.join(self.session_dir,
                                              "session.json")
        self._start_epoch = rospy.get_time()
        self._wall_start = time.time()
        self._metadata = self._build_metadata()
        record_core.write_json_atomic(self.session_json_path, self._metadata)

        self.log.info("session: %s", self.session_dir)
        self.log.info("chunking: %.1f s, queue %d messages, min free %.2f GB",
                      self.chunk_seconds, self.queue_size, self.min_free_gb)
        self.log.info("topics: cloud=%s imu=%s odom=%s", self.cloud_topic,
                      self.imu_topic, self.odom_topic)

    # -- metadata ----------------------------------------------------------
    def _build_metadata(self):
        power_mode = _env("RECORD_POWER_MODE", "unknown")
        extrinsics_t = _env("RECORD_EXTRINSICS_T", "unknown")
        extrinsics_r = _env("RECORD_EXTRINSICS_R", "unknown")
        msg_pkg = _env("RECORD_MSG_PKG", "unknown")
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
            driver = "no driver (validation replay, xfer_format=0 PointCloud2 input)"
        else:
            driver = ("livox driver with xfer_format=0 (PointCloud2); "
                      "FAST-LIO2 converter package: %s" % msg_pkg)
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
                "topics": {
                    "cloud": self.cloud_topic,
                    "imu": self.imu_topic,
                    "odometry": self.odom_topic,
                },
                "message_types": _env("RECORD_MSG_TYPES", None),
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
                "imu_csv": list(record_core.IMU_COLUMNS),
                "odom_csv": list(record_core.ODOM_COLUMNS),
                "index_csv": list(record_core.INDEX_COLUMNS),
                "health_csv": list(record_core.HEALTH_COLUMNS),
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
        self.log.info("subscribed; waiting for data")
        rospy.on_shutdown(self._on_ros_shutdown)

    def _on_ros_shutdown(self, reason=""):
        self._shutdown_reason = reason or "rospy shutdown"

    # -- callbacks (cheap: timestamp + enqueue) ----------------------------
    def _on_cloud(self, msg):
        if self._closing:
            return
        host = rospy.get_time()
        self._rates["cloud"].tick()
        self._last_cloud_stamp = msg.header.stamp.to_sec()
        if not self._queue.put("cloud", (self._last_cloud_stamp, host, msg)):
            self.log.warning("recorder queue full: dropped a /cloud_registered "
                             "message (total dropped %d)",
                             self._queue.total_dropped)

    def _on_imu(self, msg):
        if self._closing:
            return
        self._rates["imu"].tick()
        item = (msg.header.stamp.to_sec(), rospy.get_time(),
                msg.linear_acceleration.x, msg.linear_acceleration.y,
                msg.linear_acceleration.z, msg.angular_velocity.x,
                msg.angular_velocity.y, msg.angular_velocity.z)
        if not self._queue.put("imu", item):
            self.log.warning("recorder queue full: dropped an IMU message "
                             "(total dropped %d)",
                             self._queue.total_dropped)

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
        if not self._queue.put("odom", item):
            self.log.warning("recorder queue full: dropped an Odometry message "
                             "(total dropped %d)",
                             self._queue.total_dropped)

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
                lag = None
                if self._last_cloud_stamp is not None:
                    lag = now - self._last_cloud_stamp
                    # A LiDAR stamp that is not on the host clock (bag time, or a
                    # sensor without a synced timebase) would produce a
                    # meaningless multi-hour latency; report nothing instead.
                    if abs(lag) > 3600.0:
                        lag = None
                queue = self._queue.snapshot()
                dropped = queue["dropped"]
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
                    queue["total_dropped"],
                    dropped.get("cloud", 0),
                    dropped.get("imu", 0),
                    dropped.get("odom", 0),
                    record_core.fmt_float(lag, 3),
                    self._rates["cloud"].take(),
                    self._rates["imu"].take(),
                    self._rates["odom"].take(),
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
            self.log.info("chunk %04d opened: %s",
                          payload["chunk"], os.path.basename(payload["pcd"]))
        elif action == "chunk_closed":
            self.log.info("chunk %04d closed: %d points, %d scans, %d imu, "
                          "%d odom (%s/%s)",
                          payload["chunk"], payload["points"],
                          payload["scans"], payload["imu"], payload["odom"],
                          payload["status"], payload["reason"])
            if not payload.get("pcd_ok", True):
                self.log.error("chunk %04d: PCD could not be finalized; the "
                               "data is in %s.tmp", payload["chunk"],
                               payload["path"])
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

        metadata = self._metadata
        metadata["status"] = status
        metadata["recorder"].update({
            "finished_host_time": _iso_time(time.time()),
            "duration_s": time.time() - self._wall_start,
            "shutdown_reason": reason,
            "chunks_written": summary["chunks"],
            "points_written": summary["points"],
            "registered_scans_written": summary["registered_scans"],
            "imu_samples_written": summary["imu_samples"],
            "odom_samples_written": summary["odom_samples"],
            "health_samples": summary["health_samples"],
            "queue": snap,
            "errors": list(self.errors),
        })
        metadata["errors"] = list(self.errors)
        record_core.write_json_atomic(self.session_json_path, metadata)

        self.log.info("session %s: %d chunk(s), %d points, %d scans, "
                      "%d imu, %d odom, %d dropped, status=%s",
                      self.session_dir, summary["chunks"], summary["points"],
                      summary["registered_scans"], summary["imu_samples"],
                      summary["odom_samples"], snap["total_dropped"], status)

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
