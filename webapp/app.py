#!/usr/bin/env python3
"""LiDAR web dashboard backend.

Serves the dashboard, a 1 Hz status API, the original binary live-cloud
WebSocket, plus incremental global-map and DEM streams.  LiDAR data is received
from the ROS bridge over loopback and never leaves the machine except to the
browser that is viewing it.

Cloudflare Quick Tunnel is started automatically and proxies only this Flask
port.  ROS/SLAM/DEM services are independent processes and are never exposed.
"""

import argparse
import json
import math
import os
import sys
import time

from flask import (Flask, Response, jsonify, render_template, request,
                   send_file, stream_with_context)
from flask_sock import Sock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from frame_hub import FrameHub, FrameIngestServer  # noqa: E402
import dem_hub as dem_hub_module  # noqa: E402
import map_hub as map_hub_module  # noqa: E402
from map_ingest import MapIngestServer  # noqa: E402
from tunnel import CloudflareTunnel  # noqa: E402

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DEM_DIR = os.environ.get("LIDAR_DEM_DIR", "/tmp/lidar_dem")

# Estimator lag: how far the newest SLAM odometry stamp is behind the newest
# LiDAR scan stamp, both taken from ROS header stamps (same time base).  Wall
# clock arrival times are deliberately not used: the bag can be played at
# 0.6x, so arrival times would report a fake lag.
LAG_WARN_S = float(os.environ.get("LIDAR_LAG_WARN_S", "1.0"))
# A difference larger than this is a timestamp reset (bag loop, ROS clock jump),
# not a real lag.  Reporting it as lag would be a misleading warning.
LAG_MAX_ABS_S = float(os.environ.get("LIDAR_LAG_MAX_ABS_S", "600.0"))

app = Flask(__name__, template_folder=os.path.join(BASE_DIR, "templates"),
            static_folder=os.path.join(BASE_DIR, "static"))
app.config["SEND_FILE_MAX_AGE_DEFAULT"] = 300
sock = Sock(app)
hub = FrameHub()
map_hub = map_hub_module.MapHub(
    max_points=int(os.environ.get("LIDAR_MAP_MAX_POINTS", "6000000")),
    max_tiles=int(os.environ.get("LIDAR_MAP_MAX_TILES", "20000")))
dem_hub = dem_hub_module.DemHub(
    max_cells=int(os.environ.get("LIDAR_DEM_MAX_CELLS", "4194304")))
ingest = None
map_ingest = None
tunnel = None
LIVE_ONLY = False
# Live DSM preview written by tools/incremental_dsm.py during a recording.
# It is an LVD1 DEM_FULL snapshot, so the browser reuses the existing
# DemViewer; there is no DemService in recording mode.
LIVE_DSM_PATH = None
_live_dsm_meta_cache = {"key": None, "data": None}


def _local_request():
    return request.remote_addr in ("127.0.0.1", "::1", None)


def _live_dsm_meta_path():
    if not LIVE_DSM_PATH:
        return None
    return os.path.splitext(LIVE_DSM_PATH)[0] + ".json"


def _live_dsm_status():
    """Small JSON sidecar from the incremental worker (cached by mtime)."""
    path = _live_dsm_meta_path()
    if not path:
        return None
    try:
        st = os.stat(path)
    except OSError:
        return {"available": False}
    key = (st.st_mtime_ns, st.st_size)
    if _live_dsm_meta_cache["key"] == key:
        data = _live_dsm_meta_cache["data"]
    else:
        try:
            with open(path, "r") as handle:
                data = json.load(handle)
        except (OSError, ValueError):
            return {"available": False}
        data = dict(data)
        data["available"] = True
        _live_dsm_meta_cache["key"] = key
        _live_dsm_meta_cache["data"] = data
    return data


def compute_lag(lidar_stamp, odom_stamp, warn_s=LAG_WARN_S,
                max_abs_s=LAG_MAX_ABS_S):
    """Return the estimator lag from two ROS header stamps (seconds).

    ``lag_s = lidar_header_stamp - odometry_header_stamp``: positive means the
    estimator is still processing data older than the newest scan.  Both
    stamps come from the same ROS time domain, so the difference is not
    affected by bag playback speed.

    Missing/zero/non-finite stamps, and differences larger than ``max_abs_s``
    (a bag loop or a ROS clock reset), return ``state == "unknown"`` instead
    of a number.  That keeps a timestamp reset from being reported as a
    multi-minute warning.
    """
    result = {"lag_s": None, "state": "unknown", "warning": False,
              "reason": None}
    try:
        lidar = float(lidar_stamp)
        odom = float(odom_stamp)
    except (TypeError, ValueError):
        result["reason"] = "missing_timestamp"
        return result
    if (not math.isfinite(lidar) or not math.isfinite(odom)
            or lidar <= 0.0 or odom <= 0.0):
        result["reason"] = "missing_timestamp"
        return result
    lag = lidar - odom
    if abs(lag) > max_abs_s:
        result["reason"] = "timestamp_reset"
        return result
    result["lag_s"] = round(lag, 3)
    if lag > warn_s:
        result["state"] = "behind"
        result["warning"] = True
    else:
        result["state"] = "ok"
    return result


@app.after_request
def no_store_api(response):
    if request.path.startswith("/api/"):
        response.headers["Cache-Control"] = "no-store"
    return response


@app.route("/")
def index():
    return render_template("index.html", live_only=LIVE_ONLY,
                           live_dsm=bool(LIVE_DSM_PATH))


@app.route("/api/dsm/live")
def api_dsm_live():
    """Latest live DSM preview snapshot (LVD1 DEM_FULL bytes).

    Recording mode has no DemService; tools/incremental_dsm.py publishes this
    file after each closed chunk.  ETag/If-None-Match keeps the 1 Hz browser
    poll to a 304 when nothing changed.
    """
    path = LIVE_DSM_PATH
    if not path:
        return Response("live DSM preview not configured\n", status=404,
                        mimetype="text/plain")
    try:
        st = os.stat(path)
    except OSError:
        return Response(status=404)
    etag = '"%d-%d"' % (int(st.st_mtime_ns), st.st_size)
    if request.headers.get("If-None-Match") == etag:
        return Response(status=304)
    try:
        with open(path, "rb") as handle:
            payload = handle.read()
    except OSError:
        return Response(status=404)
    response = Response(payload, mimetype="application/octet-stream")
    response.headers["ETag"] = etag
    return response


@app.route("/api/status")
def api_status():
    data = hub.snapshot()
    map_stats = map_hub.stats()
    data["map"] = map_stats
    pose = map_stats["pose"] or {}
    lag = compute_lag(data["cloud"].get("stamp"), pose.get("stamp"))
    data["slam"] = {
        "connected": map_stats["slam_connected"],
        "peer": map_stats["slam_peer"],
        "pose": map_stats["pose"],
        "pose_age_s": map_stats["pose_age_s"],
        # lidar header stamp - odometry header stamp (ROS time).  pose_age_s
        # above stays wall-clock age of the last pose and is not replaced.
        "lag_s": lag["lag_s"],
        "lag_state": lag["state"],          # ok | behind | unknown
        "lag_warning": lag["warning"],
        "lag_reason": lag["reason"],
        "lag_warn_threshold_s": LAG_WARN_S,
        "status": ("mapping" if map_stats["pose_age_s"] is not None and
                   map_stats["pose_age_s"] < 2.5 else
                   ("connected" if map_stats["slam_connected"] else "offline")),
        "meta": map_stats["slam_meta"],
    }
    data["dem"] = dem_hub.stats()
    data["dem_live"] = _live_dsm_status()
    data["tunnel"] = tunnel.status() if tunnel is not None else data.get("tunnel")
    return jsonify(data)


# --------------------------------------------------------------------------
# Live point cloud (original protocol, unchanged)
# --------------------------------------------------------------------------
@sock.route("/ws/points")
def points_socket(ws):
    """Stream the newest point-cloud frame as a binary WebSocket message.

    Each client only ever receives the latest frame.  A slow client therefore
    skips frames instead of building a backlog, and cannot slow down ingest.
    """
    hub.client_connected()
    last_seq = 0
    try:
        while True:
            frame, seq = hub.wait_for_frame(last_seq, timeout=1.0)
            if frame is None:
                continue
            last_seq = seq
            ws.send(frame)
            hub.add_bytes_sent(len(frame))
    except Exception as exc:  # noqa: BLE001 - any socket error means the client left
        app.logger.debug("websocket client closed: %r", exc)
    finally:
        hub.client_disconnected()


# --------------------------------------------------------------------------
# Global map / trajectory / pose
# --------------------------------------------------------------------------
@sock.route("/ws/map")
def map_socket(ws):
    """Send a full snapshot, then only incremental tile/pose updates."""
    try:
        messages, last_seq = map_hub.snapshot()
        for message in messages:
            ws.send(message)
        while True:
            messages, new_seq, resync = map_hub.wait_for_updates(
                last_seq, timeout=1.0)
            if resync:
                messages, new_seq = map_hub.snapshot()
            for message in messages:
                ws.send(message)
            last_seq = new_seq
    except Exception as exc:  # noqa: BLE001
        app.logger.debug("map websocket closed: %r", exc)


# --------------------------------------------------------------------------
# DEM raster
# --------------------------------------------------------------------------
@sock.route("/ws/dem")
def dem_socket(ws):
    try:
        messages, last_seq = dem_hub.snapshot()
        for message in messages:
            ws.send(message)
        while True:
            messages, new_seq, resync = dem_hub.wait_for_updates(
                last_seq, timeout=1.0)
            if resync:
                messages, new_seq = dem_hub.snapshot()
            for message in messages:
                ws.send(message)
            last_seq = new_seq
    except Exception as exc:  # noqa: BLE001
        app.logger.debug("dem websocket closed: %r", exc)


@app.route("/internal/map/stream")
def internal_map_stream():
    """Loopback raw LVM1 stream for the DEM service (snapshot + deltas).

    Same data the browser receives on /ws/map, but as a plain byte stream so
    the DEM worker needs no WebSocket client library.
    """
    if not _local_request():
        return jsonify({"error": "loopback only"}), 403

    def generate():
        messages, last_seq = map_hub.snapshot()
        for message in messages:
            yield message
        while True:
            messages, new_seq, resync = map_hub.wait_for_updates(
                last_seq, timeout=5.0)
            if resync:
                messages, new_seq = map_hub.snapshot()
            for message in messages:
                yield message
            last_seq = new_seq
            if not messages:
                yield b"\x00"  # keepalive; decoder ignores it

    return Response(
        stream_with_context(generate()),
        mimetype="application/octet-stream",
        headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})


@app.route("/internal/dem/patch", methods=["POST"])
def internal_dem_patch():
    if not _local_request():
        return jsonify({"error": "loopback only"}), 403
    data = request.get_data(cache=False)
    ok = dem_hub.apply_message(data)
    if ok:
        return jsonify({"ok": True}), 200
    # 409 tells the DEM service it must resend a full grid (e.g. the backend
    # restarted, or the grid shape changed while it was computing).
    return jsonify({"ok": False, "need_full": True}), 409


@app.route("/internal/dem/status", methods=["POST"])
def internal_dem_status():
    if not _local_request():
        return jsonify({"error": "loopback only"}), 403
    try:
        dem_hub.update_status(request.get_json(force=True) or {})
    except (ValueError, TypeError) as exc:
        return jsonify({"error": str(exc)}), 400
    return jsonify({"ok": True})


# --------------------------------------------------------------------------
# Exports and reset
# --------------------------------------------------------------------------
@app.route("/api/map/export.pcd")
def api_map_export_pcd():
    stats = map_hub.stats()
    total = stats["points"]

    def generate():
        header = (
            "# .PCD v0.7 - generated by lidar web dashboard\n"
            "VERSION 0.7\n"
            "FIELDS x y z intensity\n"
            "SIZE 4 4 4 4\n"
            "TYPE F F F F\n"
            "COUNT 1 1 1 1\n"
            "WIDTH %d\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            "POINTS %d\n"
            "DATA binary\n" % (total, total)
        ).encode("ascii")
        yield header
        for chunk in map_hub.iter_tile_point_bytes():
            yield chunk

    return Response(
        stream_with_context(generate()),
        mimetype="application/octet-stream",
        headers={"Content-Disposition": 'attachment; filename="global_map.pcd"'})


@app.route("/api/map/export.trajectory")
def api_map_export_trajectory():
    """CSV of the accumulated SLAM trajectory (x,y,z in metres).

    Used by ``tools/eval_dsm.py`` for the trajectory-based DSM validation and
    by ``tools/export_run.py`` to snapshot a finished replay.
    """
    def generate():
        yield "x,y,z\n"
        for x, y, z in map_hub.iter_trajectory_xyz():
            yield "%.4f,%.4f,%.4f\n" % (x, y, z)

    return Response(
        stream_with_context(generate()),
        mimetype="text/csv",
        headers={"Content-Disposition":
                 'attachment; filename="trajectory.csv"'})


@app.route("/api/map/reset", methods=["POST"])
def api_map_reset():
    payload = request.get_json(silent=True) or {}
    if payload.get("confirm") != "reset":
        return jsonify({"error": "explicit confirmation required",
                        "hint": 'POST {"confirm": "reset"}'}), 400
    map_hub.reset()
    dem_hub.reset(broadcast=True)
    if map_ingest is not None:
        map_ingest.send_reset()
    return jsonify({"ok": True, "map": map_hub.stats(),
                    "dem": dem_hub.stats()})


@app.route("/api/dem/export.tif")
def api_dem_export_tif():
    path = os.path.join(DEM_DIR, "current.tif")
    if not os.path.isfile(path):
        return jsonify({"error": "DEM GeoTIFF not generated yet",
                        "path": path}), 404
    return send_file(path, mimetype="image/tiff", as_attachment=True,
                     download_name="dem_local.tif")


@app.route("/api/dem/export.json")
def api_dem_export_json():
    path = os.path.join(DEM_DIR, "dem_meta.json")
    if not os.path.isfile(path):
        return jsonify({"error": "DEM metadata not generated yet",
                        "path": path}), 404
    return send_file(path, mimetype="application/json", as_attachment=True,
                     download_name="dem_metadata.json")


# --------------------------------------------------------------------------
# Startup
# --------------------------------------------------------------------------
def _lan_ip():
    """Best-effort LAN address; the socket is never connected to."""
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except Exception:
        try:
            return socket.gethostbyname(socket.gethostname())
        except Exception:
            return None
    finally:
        s.close()


def print_banner(port, host, tunnel_manager):
    local = "http://127.0.0.1:%d" % port
    lan_ip = _lan_ip()
    network = "http://%s:%d" % (lan_ip, port) if lan_ip else "unavailable"
    status = tunnel_manager.status() if tunnel_manager is not None else {}
    if not status.get("enabled"):
        remote = "disabled"
        state = "DISABLED"
    elif status.get("installed") is False:
        remote = "unavailable (cloudflared not installed)"
        state = "CLOUDFLARED NOT INSTALLED"
    else:
        remote = status.get("url") or "starting..."
        state = (status.get("state") or "unknown").upper()
    print("")
    print("========================================")
    print("       LIDAR WEB DASHBOARD")
    print("========================================")
    print("")
    print("LOCAL ACCESS:")
    print(local)
    print("")
    print("NETWORK ACCESS (same LAN):" if host == "0.0.0.0" else "NETWORK ACCESS:")
    print(network if host == "0.0.0.0" else "(loopback only; use --host 0.0.0.0)")
    print("")
    print("REMOTE ACCESS:")
    print(remote)
    print("")
    print("CLOUDFLARE STATUS: %s" % state)
    print("")
    print("========================================")
    print("")


def main():
    global ingest, map_ingest, tunnel, LIVE_ONLY, LIVE_DSM_PATH
    parser = argparse.ArgumentParser(description="LiDAR web dashboard")
    parser.add_argument("--host", default=os.environ.get("LIDAR_WEB_HOST", "0.0.0.0"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("LIDAR_WEB_PORT", "5000")))
    parser.add_argument("--ingest-host", default="127.0.0.1")
    parser.add_argument("--ingest-port", type=int,
                        default=int(os.environ.get("LIDAR_INGEST_PORT", "8765")))
    parser.add_argument("--map-port", type=int,
                        default=int(os.environ.get("LIDAR_MAP_PORT", "8766")))
    parser.add_argument("--no-tunnel", action="store_true",
                        help="do not start Cloudflare Quick Tunnel")
    parser.add_argument("--live-only", action="store_true",
                        help="serve only the live point-cloud view; no global map")
    parser.add_argument("--live-dsm", default=os.environ.get("LIDAR_LIVE_DSM") or None,
                        help="live DSM preview snapshot written by "
                             "tools/incremental_dsm.py (recording mode); "
                             "served at /api/dsm/live")
    args = parser.parse_args()
    LIVE_ONLY = bool(args.live_only)
    LIVE_DSM_PATH = (os.path.abspath(os.path.expanduser(args.live_dsm))
                     if args.live_dsm else None)

    ingest = FrameIngestServer(hub, args.ingest_host, args.ingest_port)
    ingest.start()
    if not LIVE_ONLY:
        map_ingest = MapIngestServer(map_hub, args.ingest_host, args.map_port,
                                     on_new_session=lambda _meta: dem_hub.reset())
        map_ingest.start()

    tunnel = CloudflareTunnel(port=args.port, disabled=args.no_tunnel,
                              on_ready=lambda _status: print_banner(args.port, args.host, tunnel))
    tunnel.start()

    lan_ip = _lan_ip()
    print("[lidar-web] dashboard:  http://127.0.0.1:%d (local)" % args.port)
    if args.host == "0.0.0.0" and lan_ip:
        print("[lidar-web] dashboard:  http://%s:%d (network; devices on the same LAN)"
              % (lan_ip, args.port))
    else:
        print("[lidar-web] dashboard:  bound to %s:%d" % (args.host, args.port))
    print("[lidar-web] live ingest: tcp://%s:%d (ROS bridge)" %
          (args.ingest_host, args.ingest_port))
    if LIVE_ONLY:
        print("[lidar-web] mode:       live view only (global map disabled)")
        print("[lidar-web] live DSM:   %s" %
              (LIVE_DSM_PATH if LIVE_DSM_PATH else "disabled (no --live-dsm)"))
        print("[lidar-web] websocket:  /ws/points")
    else:
        print("[lidar-web] map ingest:  tcp://%s:%d (SLAM exporter, loopback only)" %
              (args.ingest_host, args.map_port))
        print("[lidar-web] websocket:  /ws/points, /ws/map, /ws/dem")
    print_banner(args.port, args.host, tunnel)
    try:
        app.run(host=args.host, port=args.port, threaded=True, use_reloader=False)
    finally:
        if tunnel is not None:
            tunnel.stop()
        if map_ingest is not None:
            map_ingest.stop()
        if ingest is not None:
            ingest.stop()


def _ascii_safe_stdout():
    """Never let a non-ASCII glyph kill the backend.

    Python 3.6 has no sys.stdout.reconfigure(), and a POSIX/C locale (root
    shells, systemd units, cron) decodes stdout as ASCII -- printing one
    non-ASCII character then raises UnicodeEncodeError and takes the whole
    dashboard down.  Re-wrap the stream as UTF-8 and never fail on encode.
    """
    stream = getattr(sys.stdout, "buffer", None)
    if stream is None:
        return
    try:
        import io
        sys.stdout = io.TextIOWrapper(stream, encoding="utf-8",
                                      errors="replace", line_buffering=True)
        if getattr(sys.stderr, "buffer", None) is not None:
            sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding="utf-8",
                                          errors="replace", line_buffering=True)
    except (ValueError, OSError):
        pass


if __name__ == "__main__":
    _ascii_safe_stdout()
    try:
        main()
    except KeyboardInterrupt:
        time.sleep(0.1)
