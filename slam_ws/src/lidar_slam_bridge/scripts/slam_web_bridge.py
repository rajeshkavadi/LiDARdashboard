#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Stream a SLAM backend's global map, pose and trajectory to the dashboard.

Subscribes (read-only) to the registered scan and odometry published by *any*
SLAM backend -- the built-in ``lidar_odometry.py``, FAST-LIO2, Point-LIO,
LIO-SAM, DLIO, ... -- because they all publish the same contract:
``nav_msgs/Odometry`` plus a registered ``sensor_msgs/PointCloud2``.  Empty
topic parameters are auto-detected, so switching backend needs no edits here.

Incoming points are voxel-downsampled per spatial tile and only *new* points
are sent to the loopback map ingest (default 127.0.0.1:8766), so the web
backend and Three.js never receive the whole map per frame.

This is not SLAM itself: poses and the registered cloud come from the backend.
No raw sensor-relative accumulation is performed.

Parameters (private):
    ~backend_name      label shown in the dashboard (default "generic")
    ~odom_topic        default: auto-detect /Odometry
    ~cloud_topic       default: auto-detect /cloud_registered
    ~topic_wait_s      seconds to wait for those topics to appear (default 120)
    ~server_host       default 127.0.0.1
    ~server_port       default 8766
    ~tile_size         default 20.0 m
    ~voxel_size        default 0.15 m
    ~max_voxels        default 4000000 (sorted int64 keys: 8 bytes each)
    ~max_tiles         default 20000
    ~trajectory_min_step default 0.01 m
"""

import json
import math
import os
import Queue
import socket
import struct
import sys
import threading
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

# Share the exact protocol constants/functions with the Python 3 backend.
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__),
                                    "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "webapp"))
import protocol  # noqa: E402
import slam_voxel  # noqa: E402

HELLO_MAGIC = b"LVS1"


def log_info(message):
    rospy.loginfo("[slam_web_bridge] " + message)


# Hints only: any nav_msgs/Odometry and any registered PointCloud2 topic is
# accepted, so an unfamiliar backend still works without configuration.
ODOM_CANDIDATES = ("/Odometry", "/odometry", "/odom", "/Odometry_high_rate",
                   "/lio_sam/mapping/odometry", "/lio_sam/mapping/odometry_incremental",
                   "/aft_mapped_to_init", "/point_lio/odometry",
                   "/dlio/odom_node/odom", "/fast_lio/odometry",
                   "/slam/odometry", "/odometry/filtered")
CLOUD_CANDIDATES = ("/cloud_registered", "/cloud_registered_body",
                    "/lio_sam/mapping/cloud_registered",
                    "/lio_sam/mapping/cloud_registered_body",
                    "/point_lio/cloud_registered", "/dlio/odom_node/pointcloud",
                    "/fast_lio/cloud_registered", "/registered_scan",
                    "/slam/cloud_registered")
SELF_TOPICS = ("/points",)  # never feed raw input back as the registered map


def _published_topics():
    try:
        return dict(rospy.get_published_topics())
    except Exception:  # noqa: BLE001 - mastership race at startup
        return {}


def _autodetect(preferred, candidates, kind, exclude=()):
    if preferred:
        return preferred
    available = _published_topics()
    for name in candidates:
        if name in available and kind in available[name]:
            return name
    for name in sorted(available):
        if name not in exclude and kind in available[name]:
            return name
    return None


class SlamWebBridge(object):
    def __init__(self):
        self.backend_name = rospy.get_param("~backend_name", "generic")
        self.topic_wait_s = float(rospy.get_param("~topic_wait_s", 120.0))
        if not self._resolve_topics():
            rospy.logerr("[slam_web_bridge] no SLAM topics found after %.0f s. "
                         "Expected an Odometry topic and a registered "
                         "PointCloud2 topic. Published: %s"
                         % (self.topic_wait_s,
                            ", ".join(sorted(_published_topics().keys()))))
            raise SystemExit(1)
        self.server_host = rospy.get_param("~server_host", "127.0.0.1")
        self.server_port = int(rospy.get_param("~server_port", 8766))
        self.tile_size = float(rospy.get_param("~tile_size", 20.0))
        self.voxel_size = float(rospy.get_param("~voxel_size", 0.15))
        self.max_voxels = int(rospy.get_param(
            "~max_voxels", slam_voxel.DEFAULT_MAX_VOXELS))
        self.max_tiles = int(rospy.get_param("~max_tiles", 20000))
        self.min_step = float(rospy.get_param("~trajectory_min_step", 0.01))
        # A dead/blocked backend must not stall the ROS callbacks: bound each
        # send at the socket level (SO_SNDTIMEO) instead of settimeout(), which
        # would also apply to the reader's blocking recv().  One socket lock
        # makes the sender the only writer and keeps the reader from clearing
        # the handle in the middle of a sendall().
        self.send_timeout_s = float(rospy.get_param("~send_timeout_s", 5.0))
        self.sock_lock = threading.Lock()

        # Optional loop-closure / pose-graph back end (see loop_closure.py).
        # FAST-LIO2 itself is untouched; this only corrects the exported map.
        self.loop_closure = None
        self.current_raw_pose = None
        self.last_lc_generation = 0
        if rospy.get_param("~loop_closure", False):
            try:
                from loop_closure import (LoopClosure, transform_from_pose,
                                          pose_from_matrix)
                self._transform_from_pose = transform_from_pose
                self._pose_from_matrix = pose_from_matrix
                self.loop_closure = LoopClosure(
                    keyframe_distance=float(
                        rospy.get_param("~lc_keyframe_distance", 0.8)),
                    keyframe_angle=float(
                        rospy.get_param("~lc_keyframe_angle", 0.35)),
                    search_radius=float(
                        rospy.get_param("~lc_search_radius", 4.0)),
                    min_gap=int(rospy.get_param("~lc_min_gap", 8)),
                    voxel=float(rospy.get_param("~lc_voxel", 0.2)),
                    icp_max_corr=float(
                        rospy.get_param("~lc_icp_max_corr", 0.9)),
                    max_keyframes=int(
                        rospy.get_param("~lc_max_keyframes", 1500)))
                log_info("loop closure enabled (keyframe %.2f m, search %.1f m)"
                         % (self.loop_closure.keyframe_distance,
                            self.loop_closure.search_radius))
            except Exception as exc:  # noqa: BLE001 - optional feature
                rospy.logerr("[slam_web_bridge] loop closure disabled: %s" % exc)
                self.loop_closure = None

        # Per-tile sorted int64 voxel keys (see slam_voxel.VoxelIndex).
        self.tiles = slam_voxel.VoxelIndex(self.max_voxels, self.max_tiles)
        self.voxel_count = 0
        self.dropped = 0
        self.capacity_warned = False
        self.traj_count = 0
        self.last_traj_xyz = None
        self.lock = threading.Lock()
        self.queue = Queue.Queue(maxsize=4096)
        self.stop = threading.Event()
        self.sock = None

        self.sender = threading.Thread(target=self._sender_loop,
                                       name="slam-web-sender")
        self.sender.daemon = True
        self.sender.start()

        self.odom_sub = rospy.Subscriber(
            self.odom_topic, Odometry, self._on_odom, queue_size=20)
        self.cloud_sub = rospy.Subscriber(
            self.cloud_topic, PointCloud2, self._on_cloud,
            queue_size=2, buff_size=2 ** 24)
        log_info("odometry: %s   cloud: %s" % (self.odom_topic, self.cloud_topic))
        log_info("sending to tcp://%s:%d (tile %.1f m, voxel %.2f m)" %
                 (self.server_host, self.server_port,
                  self.tile_size, self.voxel_size))

        self.stats_timer = rospy.Timer(
            rospy.Duration(10.0), self._log_stats)

    def _resolve_topics(self):
        """Auto-detect the SLAM contract, waiting for the backend to start.

        The SLAM node is launched just before this one (and an external
        backend may take seconds to initialise), so a single look at the
        topic list would often miss it and kill the exporter.
        """
        odom_param = rospy.get_param("~odom_topic", "")
        cloud_param = rospy.get_param("~cloud_topic", "")
        deadline = time.time() + max(0.0, self.topic_wait_s)
        waiting_logged = False
        while True:
            self.odom_topic = _autodetect(odom_param, ODOM_CANDIDATES,
                                          "nav_msgs/Odometry")
            self.cloud_topic = _autodetect(cloud_param, CLOUD_CANDIDATES,
                                           "sensor_msgs/PointCloud2",
                                           SELF_TOPICS)
            if self.odom_topic and self.cloud_topic:
                return True
            if rospy.is_shutdown() or time.time() >= deadline:
                return False
            if not waiting_logged:
                log_info("waiting for the SLAM topics (odometry + registered "
                         "cloud) to be published...")
                waiting_logged = True
            time.sleep(0.5)

    # -- outbound queue -------------------------------------------------
    def _enqueue(self, message):
        try:
            self.queue.put_nowait(message)
        except Queue.Full:
            self.dropped += 1

    def _hello_bytes(self):
        hello = {
            "role": "slam-exporter",
            "backend": self.backend_name,
            "odom_topic": self.odom_topic,
            "cloud_topic": self.cloud_topic,
            "tile_size_m": self.tile_size,
            "voxel_size_m": self.voxel_size,
            "max_voxels": self.max_voxels,
            "pid": os.getpid(),
            "stamp": time.time(),
        }
        payload = json.dumps(hello).encode("utf-8")
        return (HELLO_MAGIC + struct.pack("<I", len(payload)) + payload)

    def _set_send_timeout(self, sock):
        """Apply a send-only timeout so a wedged peer cannot block forever."""
        if self.send_timeout_s <= 0:
            return
        seconds = int(self.send_timeout_s)
        micros = int((self.send_timeout_s - seconds) * 1e6)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO,
                            struct.pack("ll", seconds, micros))
        except (socket.error, OSError, struct.error, AttributeError):
            # Not fatal: the connection simply keeps the OS default timeout.
            pass

    def _drop_socket(self, sock, reason):
        """Close ``sock`` and forget it if it is still the active connection."""
        with self.sock_lock:
            if self.sock is sock:
                self.sock = None
        try:
            sock.close()
        except (socket.error, OSError, AttributeError):
            pass
        if reason:
            rospy.logwarn("[slam_web_bridge] %s" % reason)

    def _sender_loop(self):
        while not self.stop.is_set() and not rospy.is_shutdown():
            with self.sock_lock:
                current = self.sock
            if current is None:
                try:
                    sock = socket.create_connection(
                        (self.server_host, self.server_port), timeout=5.0)
                    sock.settimeout(None)
                    self._set_send_timeout(sock)
                    # The backend clears its map for a new session, so the
                    # exporter must forget what it already sent and replay.
                    self._reset()
                    sock.sendall(self._hello_bytes())
                    with self.sock_lock:
                        self.sock = sock
                    log_info("connected to web map ingest")
                    reader = threading.Thread(
                        target=self._reader_loop, args=(sock,),
                        name="slam-web-reader")
                    reader.daemon = True
                    reader.start()
                except (socket.error, socket.timeout) as exc:
                    rospy.logwarn_throttle(
                        15.0, "[slam_web_bridge] web ingest unreachable (%s)"
                        % exc)
                    self.stop.wait(1.0)
                    continue
            try:
                message = self.queue.get(timeout=0.5)
            except Queue.Empty:
                continue
            # Hold the lock across sendall(): the reader thread may otherwise
            # clear self.sock between a check and the send, which produced
            # `AttributeError: 'NoneType' object has no attribute 'sendall'`
            # and killed this thread permanently.  The local reference below
            # also keeps the socket alive even if the reader detaches it.
            with self.sock_lock:
                sock = self.sock
                if sock is None:
                    # Connection was dropped while the message was queued.  The
                    # reconnect path resets and replays the map, so this tile
                    # is not lost from the rebuilt map.
                    continue
                try:
                    sock.sendall(message)
                except (socket.error, OSError) as exc:
                    self.sock = None
                    failed = True
                    error = exc
                else:
                    failed = False
            if failed:
                try:
                    sock.close()
                except (socket.error, OSError):
                    pass
                rospy.logwarn("[slam_web_bridge] send failed (%s)" % error)

    def _reader_loop(self, sock):
        """Receive RESET from the backend (the only inbound command)."""
        try:
            while not self.stop.is_set():
                head = self._recv_exact(sock, 8)
                if head is None:
                    break
                if head[:4] != protocol.MAP_MAGIC:
                    break
                msg_type = (head[4] if isinstance(head[4], int)
                            else ord(head[4]))
                if msg_type == protocol.MAP_RESET:
                    self._reset()
        except (socket.error, OSError):
            pass
        finally:
            # EOF/error from the backend: forget and close this connection so
            # the sender reconnects (which also resets and replays the map).
            self._drop_socket(sock, None)

    @staticmethod
    def _recv_exact(sock, size):
        chunks = []
        remaining = size
        while remaining > 0:
            try:
                chunk = sock.recv(remaining)
            except socket.error:
                return None
            if not chunk:
                return None
            chunks.append(chunk)
            remaining -= len(chunk)
        return b"".join(chunks)

    def _reset(self):
        with self.lock:
            self.tiles = slam_voxel.VoxelIndex(self.max_voxels,
                                              self.max_tiles)
            self.voxel_count = 0
            self.capacity_warned = False
            self.traj_count = 0
            self.last_traj_xyz = None
        while True:
            try:
                self.queue.get_nowait()
            except Queue.Empty:
                break
        log_info("map reset received; cleared local voxel/trajectory state")

    # -- SLAM backend input ----------------------------------------------
    def _on_odom(self, msg):
        stamp = msg.header.stamp.to_sec()
        if self.loop_closure is not None:
            raw = self._transform_from_pose(msg.pose.pose.position,
                                            msg.pose.pose.orientation)
            self.current_raw_pose = raw
            corrected = self.loop_closure.update_odometry(raw, stamp)
            x, y, z, qx, qy, qz, qw = self._pose_from_matrix(corrected)
        else:
            position = msg.pose.pose.position
            orientation = msg.pose.pose.orientation
            x, y, z = position.x, position.y, position.z
            qx, qy, qz, qw = (orientation.x, orientation.y,
                              orientation.z, orientation.w)
        pose = protocol.map_pose(stamp, x, y, z, qx, qy, qz, qw)
        self._enqueue(pose)

        # The first pose always seeds the trajectory, otherwise the very first
        # message would return early and the path would never start.
        distance = float("inf")
        if self.last_traj_xyz is not None:
            dx = x - self.last_traj_xyz[0]
            dy = y - self.last_traj_xyz[1]
            dz = z - self.last_traj_xyz[2]
            distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        if distance < self.min_step:
            return
        with self.lock:
            start = self.traj_count
            self.traj_count += 1
            self.last_traj_xyz = (x, y, z)
        xyz = struct.pack("<3d", x, y, z)
        self._enqueue(protocol.map_trajectory(start, xyz))

    def _on_cloud(self, msg):
        fields = dict((f.name, f) for f in msg.fields)
        if not all(name in fields for name in ("x", "y", "z")):
            rospy.logwarn_throttle(
                5.0, "[slam_web_bridge] registered cloud has no x/y/z")
            return
        names = [n for n in ("x", "y", "z", "intensity") if n in fields]
        formats = ["<f4" for _ in names]
        dtype = np.dtype({
            "names": names,
            "formats": formats,
            "offsets": [fields[n].offset for n in names],
            "itemsize": msg.point_step,
        })
        count = msg.width * msg.height
        if count <= 0:
            return
        cloud = np.frombuffer(msg.data, dtype=dtype, count=count)

        xs = cloud["x"]
        ys = cloud["y"]
        zs = cloud["z"]
        intensity = (cloud["intensity"] if "intensity" in names
                     else np.zeros(count, dtype=np.float32))

        if self.loop_closure is not None and self.current_raw_pose is not None:
            world = np.column_stack((xs, ys, zs)).astype(float)
            local = self.loop_closure.world_to_local(
                world, self.current_raw_pose)
            if self.loop_closure.add_frame(
                    local, msg.header.stamp.to_sec()):
                self._rebuild_corrected_map()
                return
            corrected = self.loop_closure.corrected_current_pose()
            world = local.dot(corrected[:3, :3].T) + corrected[:3, 3]
            xs, ys, zs = world[:, 0], world[:, 1], world[:, 2]

        self._tile_cloud(xs, ys, zs, intensity, count)

    def _tile_cloud(self, xs, ys, zs, intensity, count):
        """Voxel-deduplicate one scan and enqueue the new points per tile.

        The per-point Python loop moved into ``slam_voxel`` (vectorised index
        maths + one set-membership test per unique voxel), which is the only
        part of this exporter that used to scale badly with cloud size.
        """
        limit = 1048575  # 21 bits per axis
        with self.lock:
            result = slam_voxel.pack_new_voxels(
                xs, ys, zs, intensity, self.voxel_size, self.tile_size,
                limit, self.max_tiles, self.max_voxels, self.tiles)
            self.voxel_count += result.new_voxels
            self.dropped += result.dropped
            warn = result.capacity_hit and not self.capacity_warned
            if warn:
                self.capacity_warned = True
        if warn:
            rospy.logwarn(
                "[slam_web_bridge] voxel capacity reached (~max_voxels=%d, "
                "%.1f MB of keys): new voxels are being dropped, so the "
                "global map and the DSM stop growing here. Restart with a "
                "larger ~max_voxels (8 bytes per voxel) if RAM allows."
                % (self.max_voxels,
                   self.tiles.memory_bytes() / 1048576.0))
        for key3, packed in result.tiles:
            self._enqueue(protocol.map_tile(
                key3[0], key3[1], key3[2], packed))

    def _rebuild_corrected_map(self):
        """Replace the already-sent map with the pose-graph-corrected one."""
        world = self.loop_closure.build_map()
        trajectory = self.loop_closure.corrected_trajectory()
        with self.lock:
            self.tiles = slam_voxel.VoxelIndex(self.max_voxels,
                                              self.max_tiles)
            self.voxel_count = 0
            self.capacity_warned = False
            self.traj_count = 0
            self.last_traj_xyz = None
        while True:
            try:
                self.queue.get_nowait()
            except Queue.Empty:
                break
        # The web side must drop the old (drifted) tiles before the replay.
        self._enqueue(protocol.map_reset())
        if len(world):
            count = len(world)
            self._tile_cloud(world[:, 0], world[:, 1], world[:, 2],
                             np.zeros(count, dtype=np.float32), count)
        for x, y, z in trajectory:
            with self.lock:
                start = self.traj_count
                self.traj_count += 1
                self.last_traj_xyz = (x, y, z)
            self._enqueue(protocol.map_trajectory(
                start, struct.pack("<3d", x, y, z)))
        stats = self.loop_closure.stats()
        log_info("loop closure applied: keyframes=%d loops=%d; map rebuilt"
                 % (stats["keyframes"], stats["loops"]))

    def _log_stats(self, _event):
        with self.lock:
            tiles = len(self.tiles)
            voxels = self.voxel_count
            traj = self.traj_count
            key_bytes = self.tiles.memory_bytes()
            capacity = self.tiles.capacity_hit
        extra = ""
        if self.loop_closure is not None:
            stats = self.loop_closure.stats()
            extra = " keyframes=%d loops=%d" % (
                stats["keyframes"], stats["loops"])
        log_info("voxels=%d tiles=%d trajectory=%d dropped=%d queue=%d "
                 "keys=%.1fMB capacity=%s%s" %
                 (voxels, tiles, traj, self.dropped, self.queue.qsize(),
                  key_bytes / 1048576.0,
                  "reached" if capacity else "ok", extra))


def main():
    rospy.init_node("slam_web_bridge", anonymous=False)
    bridge = SlamWebBridge()
    rospy.on_shutdown(bridge.stop.set)
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
