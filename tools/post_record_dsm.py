#!/usr/bin/env python3
"""Create a georeferenced DSM from a finished standalone recording session.

The recorder (scripts/start_record.sh) writes one chunked map per session:

    chunk_NNNN.pcd          registered /cloud_registered points (SLAM frame)
    chunk_NNNN_odom.csv     /Odometry poses (SLAM trajectory)
    gps.csv, gps_raw.nmea   whole-session GPS fixes / raw NMEA

This tool reads those files after the recording has stopped and writes,
next to the dataset in the same session directory:

    dsm_geo.tif             Float32 GeoTIFF, WGS84 / UTM (EPSG:326xx or 327xx),
                            0.5 m pixels by default, heights in metres above
                            mean sea level, nodata -9999
    dsm_geo.json            CRS, georeferencing fit, counts and caveats
    dsm_geo_top.png         north-up top-view preview of the DSM (with EPSG /
                            bounds / georef mode embedded as PNG text metadata)
    dsm_geo_iso.png         isometric 3-D preview of the DSM (same metadata)

Pipeline (NumPy only; no PDAL, no SMRF, no ground classification):

    1. trajectory corridor around the SLAM poses (30 m default)
    2. global 0.3 m voxel neighbourhood noise filter (>= 3 occupied neighbours)
    3. robust cell elevation: 3rd-highest point per 0.5 m cell, globally
    4. georeference the SLAM map with GPS:
         - preferred: rigid 2-D fit (rotation + translation) from time-matched
           SLAM poses to UTM GPS fixes, with outlier rejection;
         - fallback: if the SLAM trajectory barely moved (static map), anchor
           the map at the median GPS fix.  Map +X then points east and +Y north;
           the true heading cannot be recovered from GPS without motion and is
           reported as assumed (georeferencing quality "approximate").
         - manual heading: --deg <degrees> states the compass heading of the
           LiDAR forward direction, clockwise from true north
           (0=N, 90=E, 180=S, 270=W).  In the SLAM map frame +Y is the LiDAR
           forward direction and +X is 90 deg clockwise from forward (validated
           on the stationary 11-35-40 session: facing west, --deg=270 gives
           the same raster as the earlier map +X = north result).  Used for
           stationary sessions where the sensor cannot be moved; overrides the
           trajectory fit and anchor-only default.  The map stays anchored at
           the median GPS fix.
         - calibrated default heading: when --deg is omitted or 0 and the
           GPS/SLAM trajectory fit cannot recover the heading (static map),
           use CALIBRATED_DEFAULT_HEADING_DEG (90 deg) instead of assuming the
           SLAM +Y axis is north.  This matches the field procedure of pointing
           the same physical reference face of the LiDAR to true north.
           Moving sessions still use the GPS/SLAM trajectory fit.
    5. rotate/resample the cell grid onto a north-up UTM raster and write the
       GeoTIFF with standard ModelPixelScale / ModelTiepoint / GeoKey tags.

Usage:
    python3 tools/post_record_dsm.py <session_dir> [options]

No third-party package beyond numpy and tifffile (already required by the
dashboard) is used.  The script never modifies the recording files.
"""

from __future__ import print_function

import argparse
import calendar
import csv
import datetime
import glob
import json
import math
import os
import re
import struct
import sys
import time
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "webapp"))
import dem_service  # noqa: E402

NODATA = dem_service.NODATA
SCHEMA = "post_record_geodsm/1"

# Operator calibration for the standard field setup: a fixed reference face of
# the LiDAR is pointed at true north at session start.  In the SLAM map frame
# +Y is the tool's "LiDAR forward" axis; for that reference face +Y points
# 90 deg clockwise from north when the reference face points north.  Hence no
# --deg (or --deg=0) means heading 90 deg for stationary sessions, not literal
# SLAM +Y = north.  Validated on session 2026-12-21/12-07-09: default H=0
# showed true north to the west; H=90 (+90 deg) produces the operator-confirmed
# orientation (equivalent to their 270 deg counter-clockwise post-rotation of
# the default raster).
CALIBRATED_DEFAULT_HEADING_DEG = 90.0

# 21-bit signed-safe axis packing, same layout as webapp/dem_service.py.
_AXIS_BITS = 21
_AXIS_MASK = (1 << _AXIS_BITS) - 1
_BIAS = 1 << (_AXIS_BITS - 1)

PCD_TYPES = {"F": "f", "I": "i", "U": "u"}

# WGS-84 ellipsoid / UTM constants.
_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)
_UTM_K0 = 0.9996


_LOG_HANDLE = None


def log(msg):
    line = "[post_dsm] %s" % msg
    print(line)
    sys.stdout.flush()
    if _LOG_HANDLE is not None:
        try:
            _LOG_HANDLE.write(line + "\n")
            _LOG_HANDLE.flush()
        except Exception:
            pass


def _pack3(a, b, c):
    return ((np.asarray(a, dtype=np.int64) << (_AXIS_BITS * 2)) |
            (np.asarray(b, dtype=np.int64) << _AXIS_BITS) |
            np.asarray(c, dtype=np.int64))


def _packed_index(points, size):
    """Packed int64 index of each point at the given grid size (metres)."""
    idx = np.floor(np.asarray(points[:, :3], dtype=np.float64) /
                   float(size)).astype(np.int64)
    if idx.size:
        lo = int(idx.min())
        hi = int(idx.max())
        if lo < -_BIAS or hi > (_BIAS - 2):
            raise RuntimeError(
                "coordinate range too large for 21-bit grid at %.3f m "
                "(index %d..%d)" % (size, lo, hi))
    return _pack3(idx[:, 0] + _BIAS, idx[:, 1] + _BIAS,
                  idx[:, 2] + _BIAS)


def _neighbour_counts(occupied):
    """Number of occupied voxels in each voxel's 3x3x3 neighbourhood."""
    count = occupied.shape[0]
    if count == 0:
        return np.zeros(0, dtype=np.uint8)
    a = occupied >> (_AXIS_BITS * 2)
    b = (occupied >> _AXIS_BITS) & _AXIS_MASK
    c = occupied & _AXIS_MASK
    counts = np.zeros(count, dtype=np.uint8)
    for da in (-1, 0, 1):
        pa = a + da
        for db in (-1, 0, 1):
            pb = b + db
            for dc in (-1, 0, 1):
                pc = c + dc
                query = _pack3(pa, pb, pc)
                pos = np.searchsorted(occupied, query)
                valid = pos < count
                pos = np.clip(pos, 0, count - 1)
                counts += (occupied[pos] == query) & valid
    return counts


# ---------------------------------------------------------------------------
# Input readers
# ---------------------------------------------------------------------------
def read_pcd_xyz(path):
    """Read x,y,z from a PCD (binary or ascii) as an (N,3) float64 array."""
    with open(path, "rb") as handle:
        header = {}
        while True:
            line = handle.readline()
            if not line:
                raise RuntimeError("unexpected EOF in PCD header: %s" % path)
            text = line.decode("ascii", "replace").strip()
            if not text or text.startswith("#"):
                continue
            key, _, value = text.partition(" ")
            header[key.upper()] = value.strip()
            if key.upper() == "DATA":
                break
        fields = header["FIELDS"].split()
        sizes = [int(v) for v in header["SIZE"].split()]
        kinds = header["TYPE"].split()
        counts = [int(v) for v in header.get(
            "COUNT", " ".join(["1"] * len(fields))).split()]
        points = int(header["POINTS"])
        data = header["DATA"].lower()
        names = []
        formats = []
        offsets = []
        offset = 0
        for name, size, kind, cnt in zip(fields, sizes, kinds, counts):
            names.append(name)
            formats.append("%s%d" % (PCD_TYPES[kind], size))
            offsets.append(offset)
            offset += size * cnt
        missing = [n for n in ("x", "y", "z") if n not in names]
        if missing:
            raise RuntimeError("PCD %s has no %s field" % (path, missing))
        start = 0
        if data == "binary":
            dtype = np.dtype({"names": names, "formats": formats,
                              "offsets": offsets, "itemsize": offset})
            raw = handle.read(points * offset)
            if len(raw) < points * offset:
                raise RuntimeError(
                    "PCD %s truncated: got %d bytes, need %d for %d points"
                    % (path, len(raw), points * offset, points))
            cloud = np.frombuffer(raw, dtype=dtype, count=points)
            xyz = np.column_stack((cloud["x"], cloud["y"], cloud["z"]))
        elif data == "ascii":
            # Header already consumed; x/y/z columns are read by index.
            cols = [names.index("x"), names.index("y"), names.index("z")]
            rows = []
            for line in handle:
                parts = line.split()
                if len(parts) >= len(names):
                    try:
                        rows.append([float(parts[cols[0]]),
                                     float(parts[cols[1]]),
                                     float(parts[cols[2]])])
                    except ValueError:
                        continue
            xyz = np.asarray(rows, dtype=np.float64).reshape(-1, 3)
        else:
            raise RuntimeError("unsupported PCD DATA mode: %s" % data)
    return np.ascontiguousarray(xyz, dtype=np.float64)


def load_trajectory(session_dir):
    """Read host_stamp_s, x, y, z from chunk_*_odom.csv files."""
    files = sorted(glob.glob(os.path.join(session_dir,
                                          "chunk_*_odom.csv")))
    rows = []
    for path in files:
        with open(path, "r") as handle:
            for row in csv.DictReader(handle):
                try:
                    t = float(row["host_stamp_s"])
                    x = float(row["x_m"])
                    y = float(row["y_m"])
                    z = float(row["z_m"])
                except (KeyError, TypeError, ValueError):
                    continue
                if not (math.isfinite(t) and math.isfinite(x) and
                        math.isfinite(y) and math.isfinite(z)):
                    continue
                rows.append((t, x, y, z))
    if not rows:
        return (np.zeros(0, dtype=np.float64),
                np.zeros((0, 3), dtype=np.float64), len(files))
    data = np.asarray(rows, dtype=np.float64)
    order = np.argsort(data[:, 0], kind="mergesort")
    data = data[order]
    return data[:, 0], data[:, 1:4], len(files)


def load_gps(session_dir, min_quality=1):
    """Read unique GPS fixes from gps.csv, deduplicated per UTC epoch.

    gpsd / the receiver can publish two GGA sentences for the same UTC second
    (one raw receiver GGA, one translated GGA with SBAS corrections).  Rows
    sharing the same rounded gps_utc_s are combined by median lat/lon/alt.
    """
    path = os.path.join(session_dir, "gps.csv")
    if not os.path.isfile(path):
        raise RuntimeError("no gps.csv in %s" % session_dir)
    groups = {}
    raw_rows = 0
    with open(path, "r") as handle:
        for row in csv.DictReader(handle):
            raw_rows += 1
            try:
                utc = float(row["gps_utc_s"])
                lat = float(row["latitude_deg"])
                lon = float(row["longitude_deg"])
                alt = float(row["altitude_msl_m"])
                quality = int(float(row["fix_quality"] or 0))
            except (KeyError, TypeError, ValueError):
                continue
            if quality < min_quality:
                continue
            if row.get("fix_mode", "").strip().upper() == "1D":
                continue
            if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                continue
            if not (math.isfinite(utc) and math.isfinite(alt)):
                continue
            key = round(utc, 3)
            groups.setdefault(key, []).append((utc, lat, lon, alt, quality))
    fixes = []
    for values in groups.values():
        arr = np.asarray(values, dtype=np.float64)
        fixes.append((float(np.median(arr[:, 0])),
                      float(np.median(arr[:, 1])),
                      float(np.median(arr[:, 2])),
                      float(np.median(arr[:, 3])),
                      int(np.max(arr[:, 4]))))
    fixes.sort(key=lambda r: r[0])
    if not fixes:
        return (raw_rows, dict(utc=np.zeros(0), lat=np.zeros(0),
                               lon=np.zeros(0), alt=np.zeros(0),
                               quality=np.zeros(0)))
    arr = np.asarray(fixes, dtype=np.float64)
    return raw_rows, {
        "utc": arr[:, 0],
        "lat": arr[:, 1],
        "lon": arr[:, 2],
        "alt": arr[:, 3],
        "quality": arr[:, 4],
    }


# ---------------------------------------------------------------------------
# Geodesy and transforms
# ---------------------------------------------------------------------------
def utm_forward(lat_deg, lon_deg, zone=None):
    """WGS-84 geographic -> UTM easting/northing (metres)."""
    lat = np.radians(np.asarray(lat_deg, dtype=np.float64))
    lon = np.radians(np.asarray(lon_deg, dtype=np.float64))
    if zone is None:
        zone = int(math.floor((float(lon_deg) + 180.0) / 6.0)) + 1
        zone = min(max(zone, 1), 60)
    lon0 = math.radians((zone - 1) * 6.0 - 180.0 + 3.0)
    e2 = _WGS84_E2
    ep2 = e2 / (1.0 - e2)
    sin_lat = np.sin(lat)
    cos_lat = np.cos(lat)
    tan_lat = np.tan(lat)
    n = _WGS84_A / np.sqrt(1.0 - e2 * sin_lat * sin_lat)
    t = tan_lat * tan_lat
    c = ep2 * cos_lat * cos_lat
    a = cos_lat * (lon - lon0)
    m = _WGS84_A * (
        (1.0 - e2 / 4.0 - 3.0 * e2 * e2 / 64.0 -
         5.0 * e2 * e2 * e2 / 256.0) * lat -
        (3.0 * e2 / 8.0 + 3.0 * e2 * e2 / 32.0 +
         45.0 * e2 * e2 * e2 / 1024.0) * np.sin(2.0 * lat) +
        (15.0 * e2 * e2 / 256.0 + 45.0 * e2 * e2 * e2 / 1024.0) *
        np.sin(4.0 * lat) -
        (35.0 * e2 * e2 * e2 / 3072.0) * np.sin(6.0 * lat))
    easting = _UTM_K0 * n * (
        a + (1.0 - t + c) * a ** 3 / 6.0 +
        (5.0 - 18.0 * t + t * t + 72.0 * c - 58.0 * ep2) * a ** 5 / 120.0) \
        + 500000.0
    northing = _UTM_K0 * (
        m + n * tan_lat * (
            a * a / 2.0 +
            (5.0 - t + 9.0 * c + 4.0 * c * c) * a ** 4 / 24.0 +
            (61.0 - 58.0 * t + t * t + 600.0 * c - 330.0 * ep2) *
            a ** 6 / 720.0))
    if float(np.mean(lat_deg)) < 0.0:
        northing = northing + 10000000.0
    return easting, northing, int(zone)


def utm_epsg(zone, lat_deg):
    if float(np.mean(lat_deg)) < 0.0:
        return 32700 + int(zone)
    return 32600 + int(zone)


def fit_rigid_2d(src, dst):
    """Rigid 2-D transform dst ~= R @ src + t (column vectors).

    Returns (R 2x2, t 2, similarity_scale_hint, rotation_deg).
    """
    src = np.asarray(src, dtype=np.float64)
    dst = np.asarray(dst, dtype=np.float64)
    mu_s = src.mean(axis=0)
    mu_d = dst.mean(axis=0)
    s = src - mu_s
    d = dst - mu_d
    h = s.T.dot(d)
    u, sing, vt = np.linalg.svd(h)
    r = vt.T.dot(u.T)
    if np.linalg.det(r) < 0.0:
        vt = vt.copy()
        vt[-1, :] *= -1.0
        r = vt.T.dot(u.T)
        sing = sing.copy()
        sing[-1] = -sing[-1]
    t = mu_d - r.dot(mu_s)
    denom = float(np.sum(s * s))
    num = float(np.sum(sing))
    scale_hint = (num / denom) if denom > 1e-12 else 1.0
    angle = math.degrees(math.atan2(r[1, 0], r[0, 0]))
    return r, t, scale_hint, angle


_DEG_ARG_RE = re.compile(
    r"^\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))\s*(?:°|deg(?:ree)?s?)?\s*$",
    re.IGNORECASE)


def parse_deg_value(text):
    """Parse --deg: degrees clockwise from north, optional suffix.

    Accepted forms: 270, 270.0, +270, -90, 270deg, 270degree, 270 degrees, 270°.
    """
    if isinstance(text, (int, float)):
        value = float(text)
    else:
        match = _DEG_ARG_RE.match(str(text))
        if not match:
            raise argparse.ArgumentTypeError(
                "invalid --deg value %r: expected degrees such as 270 or "
                "270degree" % (text,))
        value = float(match.group(1))
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError("--deg must be a finite number")
    return value % 360.0


def manual_heading_matrix(heading_deg):
    """2-D rotation from SLAM (x, y) to UTM (easting, northing).

    heading_deg is the compass heading of the LiDAR forward direction,
    measured clockwise from true north (0=N, 90=E, 180=S, 270=W).
    In the SLAM map frame +Y is the LiDAR forward direction and +X is 90 deg
    clockwise from forward (right side).  So map +Y maps to the compass
    heading and map +X maps to heading + 90 deg; equivalently the matrix is a
    rotation by -heading_deg.
    """
    a = math.radians(float(heading_deg) % 360.0)
    s = math.sin(a)
    c = math.cos(a)
    return np.array([[c, s], [-s, c]], dtype=np.float64)


def _bbox_diag(xy):
    if len(xy) == 0:
        return 0.0
    return float(math.hypot(xy[:, 0].max() - xy[:, 0].min(),
                            xy[:, 1].max() - xy[:, 1].min()))


def robust_rigid_fit(src, dst, max_rms_m=5.0, min_slam_motion=3.0):
    """Fit SLAM xy -> UTM easting/northing and report degeneracy/fit quality."""
    n = len(src)
    info = {
        "mode": "anchor_only",
        "quality": "approximate",
        "rotation_deg": 0.0,
        "scale": 1.0,
        "translation_utm": [0.0, 0.0],
        "rms_m": None,
        "inlier_count": 0,
        "matched_fixes": int(n),
        "slam_motion_m": _bbox_diag(src) if n else 0.0,
        "gps_motion_m": _bbox_diag(dst) if n else 0.0,
        "similarity_scale_hint": None,
        "fallback_reason": None,
        "inlier_mask": np.zeros(n, dtype=bool),
    }
    if n < 5:
        info["fallback_reason"] = "fewer than 5 matched GPS/SLAM poses"
        return np.eye(2), np.zeros(2), info
    if info["slam_motion_m"] < min_slam_motion:
        info["fallback_reason"] = (
            "SLAM trajectory moved %.2f m (< %.2f m): heading cannot be "
            "recovered from GPS" % (info["slam_motion_m"], min_slam_motion))
        return np.eye(2), np.zeros(2), info
    if info["gps_motion_m"] < min_slam_motion:
        info["fallback_reason"] = (
            "GPS motion %.2f m (< %.2f m): not enough displacement"
            % (info["gps_motion_m"], min_slam_motion))
        return np.eye(2), np.zeros(2), info
    mask = np.ones(n, dtype=bool)
    r = np.eye(2)
    t = np.zeros(2)
    scale_hint = 1.0
    resid = np.zeros(n, dtype=np.float64)
    for _ in range(4):
        if int(mask.sum()) < 3:
            break
        r, t, scale_hint, _ = fit_rigid_2d(src[mask], dst[mask])
        pred = src.dot(r.T) + t
        resid = np.hypot(dst[:, 0] - pred[:, 0], dst[:, 1] - pred[:, 1])
        med = float(np.median(resid[mask]))
        mad = float(np.median(np.abs(resid[mask] - med)))
        thresh = max(2.5, med + 3.0 * 1.4826 * mad)
        new_mask = resid <= thresh
        if int(new_mask.sum()) < 3:
            break
        if np.array_equal(new_mask, mask):
            mask = new_mask
            break
        mask = new_mask
    if int(mask.sum()) >= 3:
        r, t, scale_hint, angle = fit_rigid_2d(src[mask], dst[mask])
        pred = src.dot(r.T) + t
        resid = np.hypot(dst[:, 0] - pred[:, 0], dst[:, 1] - pred[:, 1])
        rms = float(math.sqrt(float(np.mean(resid[mask] ** 2))))
    else:
        rms = float("inf")
        angle = 0.0
    inlier_frac = float(mask.sum()) / float(n)
    ok = (int(mask.sum()) >= 5 and inlier_frac >= 0.5 and rms <= max_rms_m)
    info.update({
        "rotation_deg": float(angle),
        "translation_utm": [float(t[0]), float(t[1])],
        "rms_m": float(rms) if math.isfinite(rms) else None,
        "inlier_count": int(mask.sum()),
        "similarity_scale_hint": float(scale_hint),
        "inlier_mask": mask,
    })
    if ok:
        info["mode"] = "trajectory_fit"
        info["quality"] = "good" if rms <= 2.0 else "acceptable"
        info["fallback_reason"] = None
        return r, t, info
    info["fallback_reason"] = (
        "trajectory fit rejected (inliers %d/%d, rms %.2f m, limit %.2f m)"
        % (int(mask.sum()), n, rms, max_rms_m))
    return np.eye(2), np.zeros(2), info


# ---------------------------------------------------------------------------
# DSM core (trajectory corridor -> voxel noise filter -> robust cell height)
# ---------------------------------------------------------------------------
def _chunk_top_values(points, resolution, rank):
    """Per-cell top ``rank`` z values in one chunk.

    Returns (packed cell keys sorted, top (M, rank) float32).  Column 0 is the
    highest value in the chunk for that cell; missing ranks are -inf.
    """
    if len(points) == 0:
        return np.zeros(0, dtype=np.int64), np.zeros((0, rank),
                                                     dtype=np.float32)
    ix = np.floor(points[:, 0] / resolution).astype(np.int64)
    iy = np.floor(points[:, 1] / resolution).astype(np.int64)
    if ix.min() < -_BIAS or ix.max() > (_BIAS - 2) or \
            iy.min() < -_BIAS or iy.max() > (_BIAS - 2):
        raise RuntimeError("point range too large for 21-bit DSM cell grid")
    keys = _pack3(ix + _BIAS, iy + _BIAS, 0)
    z = points[:, 2].astype(np.float32)
    order = np.lexsort((z, keys))
    keys_sorted = keys[order]
    z_sorted = z[order]
    uniq, first, counts = np.unique(keys_sorted, return_index=True,
                                    return_counts=True)
    top = np.full((len(uniq), rank), -np.inf, dtype=np.float32)
    for j in range(1, rank + 1):
        has = counts >= j
        if not has.any():
            break
        pick = first[has] + counts[has] - j
        top[has, j - 1] = z_sorted[pick]
    return uniq, top


def merge_cell_tops(keys_parts, tops_parts, rank):
    """Merge per-chunk top-rank values into a global top-rank table."""
    keys = np.concatenate(keys_parts)
    tops = np.concatenate(tops_parts, axis=0)
    rep = np.repeat(keys, rank)
    flat = tops.reshape(-1)
    order = np.lexsort((-flat, rep))
    rk = rep[order]
    rv = flat[order]
    uniq, first, _counts = np.unique(rk, return_index=True,
                                     return_counts=True)
    top = np.empty((len(uniq), rank), dtype=np.float32)
    for j in range(rank):
        top[:, j] = rv[first + j]
    return uniq, top


def build_cell_surface(session_dir, args):
    """Run corridor + voxel filter + robust cell height over all chunks."""
    chunk_files = sorted(glob.glob(os.path.join(session_dir, "chunk_*.pcd")))
    if not chunk_files:
        raise RuntimeError("no chunk_*.pcd files in %s" % session_dir)

    traj_t, traj_xyz, odom_files = load_trajectory(session_dir)
    corridor = dem_service.TrajectoryCorridor(radius=args.corridor_radius,
                                              cell=args.corridor_cell)
    if len(traj_xyz):
        corridor.add(traj_xyz[:, :2])
    else:
        # No odometry: keep a 30 m neighbourhood of the map origin.
        corridor.add(np.zeros((1, 3), dtype=np.float64))
    log("trajectory: %d odom rows in %d files; corridor %s"
        % (len(traj_xyz), odom_files,
           "enabled (%.1f m)" % args.corridor_radius
           if corridor.enabled else "disabled"))

    # Pass 1: globally occupied voxels inside the corridor.
    occupied_parts = []
    total_points = 0
    corridor_points = 0
    for idx, path in enumerate(chunk_files, 1):
        xyz = read_pcd_xyz(path)
        total_points += len(xyz)
        keep = corridor.contains(xyz[:, 0], xyz[:, 1])
        pts = xyz[keep]
        corridor_points += len(pts)
        if len(pts) and args.voxel > 0.0 and args.min_neighbors > 1:
            occupied_parts.append(np.unique(
                _packed_index(pts, args.voxel)))
        log("pass 1/2 chunk %d/%d %s: %d points, %d in corridor"
            % (idx, len(chunk_files), os.path.basename(path),
               len(xyz), len(pts)))
    if occupied_parts:
        occupied = np.unique(np.concatenate(occupied_parts))
    else:
        occupied = np.zeros(0, dtype=np.int64)
    use_voxel_filter = (args.voxel > 0.0 and args.min_neighbors > 1)
    if use_voxel_filter and len(occupied):
        neighbor_counts = _neighbour_counts(occupied)
    else:
        neighbor_counts = np.zeros(len(occupied), dtype=np.uint8)
    log("voxels: %d occupied at %.2f m%s"
        % (len(occupied), args.voxel,
           "" if use_voxel_filter else " (noise filter disabled)"))

    # Pass 2: noise filter, then per-cell robust elevation.
    keys_parts = []
    tops_parts = []
    noise_kept = 0
    noise_rejected = 0
    for idx, path in enumerate(chunk_files, 1):
        xyz = read_pcd_xyz(path)
        keep = corridor.contains(xyz[:, 0], xyz[:, 1])
        pts = xyz[keep]
        if len(pts) and use_voxel_filter:
            keys = _packed_index(pts, args.voxel)
            pos = np.searchsorted(occupied, keys)
            pos = np.clip(pos, 0, max(len(occupied) - 1, 0))
            found = (len(occupied) > 0) & (occupied[pos] == keys)
            counts = neighbor_counts[pos]
            mask = found & (counts >= args.min_neighbors)
            noise_rejected += int(len(pts) - mask.sum())
            pts = pts[mask]
            noise_kept += len(pts)
        elif len(pts):
            noise_kept += len(pts)
        if len(pts):
            ck, ct = _chunk_top_values(pts, args.resolution,
                                       args.cell_rank)
            if len(ck):
                keys_parts.append(ck)
                tops_parts.append(ct)
        log("pass 2/2 chunk %d/%d %s: %d surface points kept"
            % (idx, len(chunk_files), os.path.basename(path), len(pts)))

    if not keys_parts:
        raise RuntimeError("no surface cells survived the corridor/voxel "
                           "filters")
    cell_keys, cell_top = merge_cell_tops(keys_parts, tops_parts,
                                          args.cell_rank)
    valid = np.isfinite(cell_top[:, args.cell_rank - 1])
    cell_keys = cell_keys[valid]
    cell_z = cell_top[valid, args.cell_rank - 1].astype(np.float64)
    ix = (cell_keys >> (_AXIS_BITS * 2)) - _BIAS
    iy = ((cell_keys >> _AXIS_BITS) & _AXIS_MASK) - _BIAS
    log("DSM cells: %d valid (rank %d of %d per-cell points kept)"
        % (len(cell_z), args.cell_rank, args.cell_rank))
    return {
        "traj_t": traj_t,
        "traj_xyz": traj_xyz,
        "odom_files": odom_files,
        "chunk_files": chunk_files,
        "total_points": total_points,
        "corridor_points": corridor_points,
        "noise_kept": noise_kept,
        "noise_rejected": noise_rejected,
        "occupied_voxels": int(len(occupied)),
        "cell_ix": ix,
        "cell_iy": iy,
        "cell_z": cell_z,
    }


# ---------------------------------------------------------------------------
# Georeferencing and rasterisation
# ---------------------------------------------------------------------------
def georeference(session_dir, surface, args):
    raw_rows, gps = load_gps(session_dir, min_quality=args.gps_min_quality)
    if len(gps["utc"]) == 0:
        raise RuntimeError("gps.csv has no usable fixes (quality >= %d)"
                           % args.gps_min_quality)
    lat0 = float(np.median(gps["lat"]))
    lon0 = float(np.median(gps["lon"]))
    # One UTM zone for the whole session (chosen from the median longitude).
    zone = int(math.floor((lon0 + 180.0) / 6.0)) + 1
    zone = min(max(zone, 1), 60)
    epsg = utm_epsg(zone, lat0)
    easting, northing, _ = utm_forward(gps["lat"], gps["lon"], zone=zone)
    utm = np.column_stack((easting, northing))
    log("GPS: %d rows, %d unique fixes (quality >= %d), zone %d / EPSG:%d"
        % (raw_rows, len(gps["utc"]), args.gps_min_quality, zone, epsg))

    traj_t = surface["traj_t"]
    traj_xyz = surface["traj_xyz"]
    matched = 0
    matched_idx = np.zeros(0, dtype=np.int64)
    if len(traj_t):
        t0 = float(traj_t[0])
        t1 = float(traj_t[-1])
        # Small guard: GPS UTC time and host clock are normally within ~1 s.
        in_window = ((gps["utc"] >= t0 - 1.0) &
                     (gps["utc"] <= t1 + 1.0))
        matched_idx = np.nonzero(in_window)[0]
        matched = int(len(matched_idx))
    if matched >= 1:
        gt = gps["utc"][matched_idx]
        gu = utm[matched_idx]
        gx = np.interp(gt, traj_t, traj_xyz[:, 0])
        gy = np.interp(gt, traj_t, traj_xyz[:, 1])
        gz = np.interp(gt, traj_t, traj_xyz[:, 2])
        slam_xy = np.column_stack((gx, gy))
        gps_alt = gps["alt"][matched_idx]
        slam_z = gz
        match_src = "gps_utc_s inside odom host_stamp_s range (+/-1 s)"
    else:
        # Fall back to time-clamped interpolation at every fix for the anchor.
        gt = gps["utc"]
        gu = utm
        if len(traj_t):
            gx = np.interp(gt, traj_t, traj_xyz[:, 0])
            gy = np.interp(gt, traj_t, traj_xyz[:, 1])
            gz = np.interp(gt, traj_t, traj_xyz[:, 2])
        else:
            gx = np.zeros(len(gt))
            gy = np.zeros(len(gt))
            gz = np.zeros(len(gt))
        slam_xy = np.column_stack((gx, gy))
        gps_alt = gps["alt"]
        slam_z = gz
        match_src = ("no GPS fixes overlap the SLAM time range; "
                     "using clamped interpolation")
        log("WARNING: no GPS fixes overlap the SLAM time range; "
            "using clamped interpolation")

    if matched < 5:
        log("WARNING: only %d GPS fix(es) overlap the SLAM time range"
            % matched)

    r, t, fit = robust_rigid_fit(slam_xy, gu,
                                 max_rms_m=args.max_fit_rms,
                                 min_slam_motion=args.min_slam_motion)
    vertical_offset = float(np.median(gps_alt - slam_z))
    warnings = []
    notes = []
    raw_deg = getattr(args, "deg", None)
    manual_heading = None
    manual_source = None
    if raw_deg is not None:
        raw_heading = float(raw_deg) % 360.0
        if raw_heading != 0.0:
            manual_heading = raw_heading
            manual_source = "manual (--deg)"
        elif fit["mode"] == "anchor_only":
            # --deg=0 means "use the calibrated default heading".
            manual_heading = CALIBRATED_DEFAULT_HEADING_DEG
            manual_source = "calibrated default (--deg=0)"
    elif fit["mode"] == "anchor_only":
        manual_heading = CALIBRATED_DEFAULT_HEADING_DEG
        manual_source = "calibrated default (no --deg)"
    if manual_heading is not None:
        # Explicit user-supplied heading, or the calibrated default heading for
        # static sessions when --deg is omitted/0.  Used for stationary
        # sessions where GPS/SLAM motion cannot recover the map heading.
        heading = float(manual_heading) % 360.0
        r = manual_heading_matrix(heading)
        anchor_lat = float(np.median(gps["lat"][matched_idx])) if matched \
            else float(np.median(gps["lat"]))
        anchor_lon = float(np.median(gps["lon"][matched_idx])) if matched \
            else float(np.median(gps["lon"]))
        ae, an, _ = utm_forward(anchor_lat, anchor_lon, zone=zone)
        anchor_utm = np.array([float(ae), float(an)])
        if len(slam_xy):
            slam_anchor = np.median(slam_xy, axis=0)
        else:
            slam_anchor = np.zeros(2)
        t = anchor_utm - r.dot(slam_anchor)
        angle = math.degrees(math.atan2(r[1, 0], r[0, 0]))
        angle = (angle + 180.0) % 360.0 - 180.0
        if angle <= -180.0:
            angle = 180.0
        fit["trajectory_fit_mode"] = fit.get("mode")
        fit["trajectory_fit_fallback_reason"] = fit.get("fallback_reason")
        is_manual = manual_source.startswith("manual")
        fit["mode"] = "manual_heading" if is_manual \
            else "calibrated_default_heading"
        fit["quality"] = "manual" if is_manual else "calibrated default"
        fit["rotation_deg"] = float(angle)
        fit["translation_utm"] = [float(t[0]), float(t[1])]
        fit["rms_m"] = None
        fit["inlier_count"] = 0
        fit["yaw_assumed_deg"] = None
        fit["heading_deg_from_north"] = float(heading)
        fit["heading_source"] = manual_source
        fit["heading_convention"] = (
            "compass heading of the LiDAR forward direction, degrees clockwise "
            "from true north (0=N, 90=E, 180=S, 270=W); SLAM map +Y is LiDAR "
            "forward and map +X is 90 deg clockwise from forward")
        fit["slam_map_plus_x_heading_deg_from_north"] = (
            (float(heading) + 90.0) % 360.0)
        fit["anchor"] = {
            "method": "median GPS fix over the SLAM time range",
            "lat": anchor_lat,
            "lon": anchor_lon,
            "utm": [float(anchor_utm[0]), float(anchor_utm[1])],
            "slam_xy_mapped_to_anchor": [float(slam_anchor[0]),
                                         float(slam_anchor[1])],
        }
        fit["fallback_reason"] = None
        if is_manual:
            warnings.append(
                "Georeferencing uses a MANUAL heading: LiDAR forward direction "
                "is assumed %.2f deg clockwise from true north (--deg). The map "
                "is anchored at the median GPS fix; the heading is user-supplied "
                "and not verified from GPS/SLAM motion."
                % heading)
            notes.append(
                "Manual heading supplied with --deg (%.2f deg clockwise from "
                "north); this overrides the GPS/SLAM trajectory fit and the "
                "anchor-only default." % heading)
        else:
            warnings.append(
                "Georeferencing uses the CALIBRATED DEFAULT heading: LiDAR "
                "forward direction is assumed %.2f deg clockwise from true "
                "north (%s). The map is anchored at the median GPS fix; the "
                "heading is the calibrated reference-face-north assumption and "
                "not verified from GPS/SLAM motion."
                % (heading, manual_source))
            notes.append(
                "Calibrated default heading %.2f deg clockwise from north "
                "applied because GPS/SLAM motion cannot recover the heading "
                "(%s). Pass an explicit nonzero --deg to override."
                % (heading, manual_source))
    elif fit["mode"] == "anchor_only":
        # Defensive fallback (should not be reached now that anchor_only uses
        # the calibrated default heading above).
        anchor_lat = float(np.median(gps["lat"][matched_idx])) if matched \
            else float(np.median(gps["lat"]))
        anchor_lon = float(np.median(gps["lon"][matched_idx])) if matched \
            else float(np.median(gps["lon"]))
        ae, an, _ = utm_forward(anchor_lat, anchor_lon, zone=zone)
        anchor_utm = np.array([float(ae), float(an)])
        if len(slam_xy):
            slam_anchor = np.median(slam_xy, axis=0)
        else:
            slam_anchor = np.zeros(2)
        r = np.eye(2)
        t = anchor_utm - slam_anchor
        fit["translation_utm"] = [float(t[0]), float(t[1])]
        fit["anchor"] = {
            "method": "median GPS fix over the SLAM time range",
            "lat": anchor_lat,
            "lon": anchor_lon,
            "utm": [float(anchor_utm[0]), float(anchor_utm[1])],
            "slam_xy_mapped_to_anchor": [float(slam_anchor[0]),
                                         float(slam_anchor[1])],
        }
        fit["yaw_assumed_deg"] = 0.0
        fit["rotation_deg"] = 0.0
        warnings.append(
            "Georeferencing is APPROXIMATE: %s. The map is anchored at the "
            "median GPS position with map +X = UTM east and +Y = UTM north; "
            "the true map heading is unverified (assumed 0 deg)."
            % (fit.get("fallback_reason") or "SLAM did not translate"))
        notes.append(
            "Static-viewpoint / degenerate SLAM session: GPS movement cannot "
            "determine the map's heading.")
    else:
        # Store a compact anchor description for the fitted mode too.
        scale_hint = fit.get("similarity_scale_hint")
        if scale_hint is not None and abs(scale_hint - 1.0) > 0.15:
            warnings.append(
                "Similarity scale hint %.3f differs from 1.0 by >15%%; the "
                "rigid fit keeps LiDAR metric scale." % scale_hint)
        fit["yaw_assumed_deg"] = None
        notes.append(
            "Heading and translation come from a robust rigid 2-D fit "
            "between time-matched SLAM poses and UTM GPS fixes (scale fixed "
            "to 1; LiDAR metric scale).")
    fit.pop("inlier_mask", None)
    if fit.get("mode") == "anchor_only":
        fit["inlier_count"] = 0
    fit["vertical_offset_m"] = vertical_offset
    fit["gps_fit_match"] = match_src
    fit["gps_min_quality"] = int(args.gps_min_quality)
    fit["gps_fixes_used"] = int(len(gps["utc"]))
    fit["vertical_datum"] = (
        "NMEA GGA altitude above mean sea level (orthometric, metres); "
        "offset = median(GPS altitude - interpolated SLAM z) over matched "
        "fixes")
    log("georef: mode=%s quality=%s rotation=%.3f deg vertical_offset=%.3f m"
        % (fit["mode"], fit["quality"], fit["rotation_deg"],
           vertical_offset))
    if fit.get("rms_m") is not None:
        log("georef: rms=%.3f m, inliers=%d/%d, slam_motion=%.2f m, "
            "gps_motion=%.2f m"
            % (fit["rms_m"], fit["inlier_count"], fit["matched_fixes"],
               fit["slam_motion_m"], fit["gps_motion_m"]))
    if fit.get("fallback_reason"):
        log("georef: fallback reason: %s" % fit["fallback_reason"])
    for warning in warnings:
        log("WARNING: %s" % warning)
    return {
        "zone": zone,
        "epsg": epsg,
        "utm_origin_lat": lat0,
        "utm_origin_lon": lon0,
        "R": r,
        "t": t,
        "fit": fit,
        "warnings": warnings,
        "notes": notes,
        "gps_rows_raw": raw_rows,
        "gps_fixes": int(len(gps["utc"])),
        "gps_matched": int(matched),
    }


def rasterize_utm(surface, geo, resolution):
    """Transform SLAM cells to a north-up UTM raster (nearest cell centre)."""
    ix = surface["cell_ix"].astype(np.float64)
    iy = surface["cell_iy"].astype(np.float64)
    z = surface["cell_z"]
    r = geo["R"]
    t = geo["t"]
    x0 = ix * resolution
    x1 = (ix + 1.0) * resolution
    y0 = iy * resolution
    y1 = (iy + 1.0) * resolution
    corners_x = np.concatenate([x0, x1, x1, x0])
    corners_y = np.concatenate([y0, y0, y1, y1])
    corners = np.column_stack((corners_x, corners_y))
    transformed = corners.dot(r.T) + t
    min_e = float(transformed[:, 0].min())
    max_e = float(transformed[:, 0].max())
    min_n = float(transformed[:, 1].min())
    max_n = float(transformed[:, 1].max())
    res = float(resolution)
    e0 = math.floor(min_e / res) * res
    n_top = math.ceil(max_n / res) * res
    width = max(1, int(math.ceil((max_e - e0) / res - 1e-9)))
    height = max(1, int(math.ceil((n_top - min_n) / res - 1e-9)))
    cols = e0 + (np.arange(width, dtype=np.float64) + 0.5) * res
    rows = n_top - (np.arange(height, dtype=np.float64) + 0.5) * res
    ee, nn = np.meshgrid(cols, rows)
    pts = np.column_stack((ee.ravel(), nn.ravel())) - t
    # Inverse of dst = R @ src + t (R orthonormal, scale = 1).
    src = pts.dot(r)        # (pts @ R.T)??  careful: row vector form
    # For column vector: dst = R src + t -> src = R^T (dst - t).
    # Rows of src = rows(dst - t) @ R.  pts.dot(R) == pts @ R, whose row
    # components are (R^T (dst - t))^T.  Correct.
    six = np.floor(src[:, 0] / res).astype(np.int64)
    siy = np.floor(src[:, 1] / res).astype(np.int64)
    in_range = ((six >= -_BIAS) & (six <= _BIAS - 2) &
                (siy >= -_BIAS) & (siy <= _BIAS - 2))
    keys = np.full(len(six), -1, dtype=np.int64)
    keys[in_range] = _pack3(six[in_range] + _BIAS, siy[in_range] + _BIAS, 0)
    src_keys = _pack3(ix.astype(np.int64) + _BIAS,
                      iy.astype(np.int64) + _BIAS, 0)
    order = np.argsort(src_keys)
    src_keys = src_keys[order]
    src_z = z[order]
    out = np.full(len(keys), NODATA, dtype=np.float32)
    valid_pix = keys >= 0
    if valid_pix.any():
        k = keys[valid_pix]
        pos = np.searchsorted(src_keys, k)
        np.clip(pos, 0, len(src_keys) - 1, out=pos)
        hit = src_keys[pos] == k
        vals = np.full(len(k), NODATA, dtype=np.float32)
        vals[hit] = (src_z[pos[hit]] + geo["fit"]["vertical_offset_m"]
                     ).astype(np.float32)
        out[valid_pix] = vals
    raster = out.reshape((height, width))
    return raster, e0, n_top, width, height


def write_georeferenced_geotiff(path, raster, origin_easting,
                                origin_northing_top, resolution, epsg,
                                citation, nodata=NODATA):
    """Write a north-up Float32 GeoTIFF with WGS-84 UTM GeoTIFF tags."""
    try:
        import tifffile
    except ImportError as exc:  # pragma: no cover
        raise RuntimeError(
            "tifffile is required for GeoTIFF export (see requirements.txt): "
            "%s" % exc)
    ascii_text = (citation.encode("ascii", "replace") + b"|")
    # GeoKeyDirectory: projected model, PixelIsArea, citation (1026), WGS84
    # geographic type 4326 (2048), projected EPSG (3072), linear units metres
    # 9001 (3076), angular units degrees 9102 (2054).
    geokeys = [
        1, 1, 0, 7,
        1024, 0, 1, 1,
        1025, 0, 1, 1,
        1026, 34737, len(ascii_text), 0,
        2048, 0, 1, 4326,
        2054, 0, 1, 9102,
        3072, 0, 1, int(epsg),
        3076, 0, 1, 9001,
    ]
    nodata_tag = ("%g" % nodata).encode("ascii") + b"\x00"
    metadata = (
        "DSM georeferenced to WGS 84 / UTM EPSG:%d; %s"
        % (int(epsg), citation)).encode("ascii", "replace") + b"\x00"
    extratags = [
        # 33550 ModelPixelScaleTag
        (33550, "d", 3, (float(resolution), float(resolution), 0.0), False),
        # 33922 ModelTiepointTag: raster (0,0,0) -> NW corner of pixel (0,0)
        (33922, "d", 6, (0.0, 0.0, 0.0, float(origin_easting),
                         float(origin_northing_top), 0.0), False),
        # 34735 GeoKeyDirectoryTag, 34737 GeoAsciiParamsTag
        (34735, "H", len(geokeys), tuple(geokeys), False),
        (34737, "s", len(ascii_text), ascii_text, False),
        # 42112 GDAL_METADATA, 42113 GDAL_NODATA
        (42112, "s", len(metadata), metadata, False),
        (42113, "s", len(nodata_tag), nodata_tag, False),
    ]
    raster = np.ascontiguousarray(raster, dtype="<f4")
    tifffile.imsave(path, raster, photometric="minisblack",
                    extratags=extratags)
    return True


def read_geotiff_info(path):
    """Read back key GeoTIFF tags for verification/logging."""
    import tifffile
    with tifffile.TiffFile(path) as tif:
        page = tif.pages[0]
        tags = {}
        for code in (33550, 33922, 34735, 34737, 42112, 42113):
            tag = page.tags.get(code)
            if tag is not None:
                tags[code] = tag.value
        return page.shape, tags


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# PNG previews (top view + isometric view), pure stdlib PNG encoder
# ---------------------------------------------------------------------------
_FONT = {
    " ": "00000/00000/00000/00000/00000/00000/00000",
    "A": "01110/10001/10001/11111/10001/10001/10001",
    "B": "11110/10001/10001/11110/10001/10001/11110",
    "C": "01110/10001/10000/10000/10000/10001/01110",
    "D": "11110/10001/10001/10001/10001/10001/11110",
    "E": "11111/10000/10000/11110/10000/10000/11111",
    "F": "11111/10000/10000/11110/10000/10000/10000",
    "G": "01110/10001/10000/10111/10001/10001/01111",
    "H": "10001/10001/10001/11111/10001/10001/10001",
    "I": "01110/00100/00100/00100/00100/00100/01110",
    "J": "00111/00010/00010/00010/00010/10010/01100",
    "K": "10001/10010/10100/11000/10100/10010/10001",
    "L": "10000/10000/10000/10000/10000/10000/11111",
    "M": "10001/11011/10101/10101/10001/10001/10001",
    "N": "10001/11001/10101/10011/10001/10001/10001",
    "O": "01110/10001/10001/10001/10001/10001/01110",
    "P": "11110/10001/10001/11110/10000/10000/10000",
    "Q": "01110/10001/10001/10001/10101/10010/01101",
    "R": "11110/10001/10001/11110/10100/10010/10001",
    "S": "01111/10000/10000/01110/00001/00001/11110",
    "T": "11111/00100/00100/00100/00100/00100/00100",
    "U": "10001/10001/10001/10001/10001/10001/01110",
    "V": "10001/10001/10001/10001/10001/01010/00100",
    "W": "10001/10001/10001/10101/10101/10101/01010",
    "X": "10001/10001/01010/00100/01010/10001/10001",
    "Y": "10001/10001/01010/00100/00100/00100/00100",
    "Z": "11111/00001/00010/00100/01000/10000/11111",
    "0": "01110/10001/10011/10101/11001/10001/01110",
    "1": "00100/01100/00100/00100/00100/00100/01110",
    "2": "01110/10001/00001/00010/00100/01000/11111",
    "3": "11110/00001/00001/01110/00001/00001/11110",
    "4": "00010/00110/01010/10010/11111/00010/00010",
    "5": "11111/10000/10000/11110/00001/00001/11110",
    "6": "01110/10000/10000/11110/10001/10001/01110",
    "7": "11111/00001/00010/00100/01000/01000/01000",
    "8": "01110/10001/10001/01110/10001/10001/01110",
    "9": "01110/10001/10001/01111/00001/00001/01110",
    ":": "00000/00100/00100/00000/00100/00100/00000",
    ".": "00000/00000/00000/00000/00000/00100/00100",
    ",": "00000/00000/00000/00000/00100/00100/01000",
    "/": "00001/00001/00010/00100/01000/10000/10000",
    "-": "00000/00000/00000/01110/00000/00000/00000",
    "_": "00000/00000/00000/00000/00000/00000/11111",
    "+": "00000/00100/00100/11111/00100/00100/00000",
    "=": "00000/00000/11111/00000/11111/00000/00000",
    "(": "00010/00100/01000/01000/01000/00100/00010",
    ")": "01000/00100/00010/00010/00010/00100/01000",
    "|": "00100/00100/00100/00100/00100/00100/00100",
    "%": "10001/10010/00100/01000/10011/00001/00000",
    "<": "00010/00100/01000/10000/01000/00100/00010",
    ">": "01000/00100/00010/00001/00010/00100/01000",
}

_CMAP = np.array([
    [68, 1, 84], [72, 40, 120], [62, 74, 137], [49, 104, 142],
    [38, 130, 142], [31, 158, 137], [53, 183, 121], [109, 205, 89],
    [180, 222, 44], [253, 231, 37],
], dtype=np.float64)
_CMAP_POS = np.linspace(0.0, 1.0, len(_CMAP))


def _elevation_rgb(values, vmin, vmax):
    vals = np.asarray(values, dtype=np.float64)
    t = np.clip((vals - float(vmin)) /
                max(float(vmax) - float(vmin), 1e-9), 0.0, 1.0)
    out = np.empty(t.shape + (3,), dtype=np.uint8)
    for k in range(3):
        out[..., k] = np.interp(t, _CMAP_POS, _CMAP[:, k]).astype(np.uint8)
    return out


def _png_chunk(tag, data):
    return (struct.pack(">I", len(data)) + tag + data +
            struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF))


def write_png_rgb(path, rgb, metadata=None):
    rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
    height, width, channels = rgb.shape
    if channels != 3:
        raise ValueError("PNG preview must be RGB")
    raw = bytearray()
    for row in range(height):
        raw.append(0)
        raw.extend(rgb[row].tobytes())
    chunks = [_png_chunk(b"IHDR", struct.pack(
        ">IIBBBBB", width, height, 8, 2, 0, 0, 0))]
    for key, value in sorted((metadata or {}).items()):
        kb = key.encode("latin-1", "replace")[:79]
        vb = str(value).encode("latin-1", "replace")
        chunks.append(_png_chunk(b"tEXt", kb + b"\x00" + vb))
    chunks.append(_png_chunk(b"IDAT", zlib.compress(bytes(raw), 6)))
    chunks.append(_png_chunk(b"IEND", b""))
    with open(path, "wb") as handle:
        handle.write(b"\x89PNG\r\n\x1a\n")
        for chunk in chunks:
            handle.write(chunk)


def _draw_text(rgb, x, y, text, scale=2, color=(235, 235, 235)):
    height, width, _ = rgb.shape
    cx = int(x)
    for ch in str(text):
        glyph = _FONT.get(ch.upper(), _FONT[" "]).split("/")
        for ry, row in enumerate(glyph):
            for rx, bit in enumerate(row):
                if bit != "1":
                    continue
                x0 = cx + rx * scale
                y0 = int(y) + ry * scale
                x1 = x0 + scale
                y1 = y0 + scale
                if x1 <= 0 or y1 <= 0 or x0 >= width or y0 >= height:
                    continue
                rgb[max(0, y0):min(height, y1),
                    max(0, x0):min(width, x1)] = color
        cx += 6 * scale
        if cx >= width:
            break


def _draw_wrapped_text(rgb, x, y, text, scale=1, color=(220, 220, 220),
                       max_width=1140, line_gap=4):
    max_chars = max(1, int(max_width) // (6 * scale))
    words = str(text).split()
    lines = []
    line = ""
    for word in words:
        while len(word) > max_chars:
            if line:
                lines.append(line)
                line = ""
            lines.append(word[:max_chars])
            word = word[max_chars:]
        trial = word if not line else line + " " + word
        if len(trial) <= max_chars:
            line = trial
        else:
            if line:
                lines.append(line)
            line = word
    if line:
        lines.append(line)
    cy = int(y)
    for item in lines:
        _draw_text(rgb, x, cy, item, scale=scale, color=color)
        cy += 7 * scale + line_gap
    return cy


def _draw_line(rgb, x0, y0, x1, y1, color=(235, 235, 235), thickness=1):
    height, width, _ = rgb.shape
    x0, y0, x1, y1 = int(x0), int(y0), int(x1), int(y1)
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    radius = max(0, int(thickness) - 1)
    while True:
        if 0 <= x0 < width and 0 <= y0 < height:
            rgb[max(0, y0 - radius):min(height, y0 + radius + 1),
                max(0, x0 - radius):min(width, x0 + radius + 1)] = color
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x0 += sx
        if e2 <= dx:
            err += dx
            y0 += sy


def _nice_length_m(span_m):
    target = max(float(span_m) / 4.0, 1e-9)
    exp = math.floor(math.log10(target))
    base = 10.0 ** exp
    for mult in (5.0, 2.0, 1.0):
        if mult * base <= target:
            return mult * base
    return base


def _georef_headline(geo):
    fit = geo["fit"]
    epsg = int(geo["epsg"])
    zone = int(geo["zone"])
    hem = "N" if epsg < 32700 else "S"
    if fit["mode"] == "trajectory_fit":
        line2 = ("EPSG:%d (WGS84 / UTM %d%s) | %.2f M/PX | %d VALID CELLS"
                 % (epsg, zone, hem, geo.get("resolution", 0.0) or 0.0,
                    geo.get("valid_cells", 0) or 0))
        line3 = ("GEOREF: TRAJECTORY_FIT (%s) | ROT %.2f DEG | RMS %s M"
                 % (str(fit.get("quality", "")).upper(),
                    float(fit.get("rotation_deg", 0.0)),
                    ("%.2f" % fit["rms_m"]) if fit.get("rms_m") is not None
                    else "N/A"))
        tone = (120, 230, 160)
    elif fit["mode"] in ("manual_heading", "calibrated_default_heading"):
        line2 = ("EPSG:%d (WGS84 / UTM %d%s) | %.2f M/PX | %d VALID CELLS"
                 % (epsg, zone, hem, geo.get("resolution", 0.0) or 0.0,
                    geo.get("valid_cells", 0) or 0))
        heading = fit.get("heading_deg_from_north", 0.0)
        heading = float(heading) if heading is not None else 0.0
        if fit["mode"] == "manual_heading":
            label = "MANUAL HEADING"
        else:
            label = "DEFAULT HEADING (CALIBRATED)"
        line3 = ("GEOREF: %s | LIDAR FWD %.2f DEG CW FROM N"
                 % (label, heading))
        tone = (140, 200, 255)
    else:
        line2 = ("EPSG:%d (WGS84 / UTM %d%s) | %.2f M/PX | %d VALID CELLS"
                 % (epsg, zone, hem, geo.get("resolution", 0.0) or 0.0,
                    geo.get("valid_cells", 0) or 0))
        line3 = ("GEOREF: ANCHOR_ONLY (APPROXIMATE) | HEADING ASSUMED 0 DEG")
        tone = (255, 190, 70)
    return line2, line3, tone


def _render_preview_header(rgb, title, geo, extra=""):
    height, width, _ = rgb.shape
    _draw_text(rgb, 30, 14, title, scale=3, color=(255, 255, 255))
    line2, line3, tone = _georef_headline(geo)
    _draw_text(rgb, 30, 48, line2, scale=2, color=(220, 224, 232))
    if extra:
        _draw_text(rgb, 30, 72, line3 + " | " + extra, scale=2, color=tone)
    else:
        _draw_text(rgb, 30, 72, line3, scale=2, color=tone)


def _render_preview_footer(rgb, text, warning_text, y_bar=None):
    height, width, _ = rgb.shape
    if y_bar is not None:
        pass
    y = height - 54
    end_y = _draw_wrapped_text(
        rgb, 30, y, text, scale=1, color=(200, 204, 212),
        max_width=width - 60, line_gap=3)
    warn = str(warning_text or "").strip()
    if warn:
        _draw_wrapped_text(
            rgb, 30, end_y + 2, "WARNING: " + warn, scale=1,
            color=(255, 190, 70), max_width=width - 60, line_gap=3)


def _render_colorbar(rgb, vmin, vmax, median, top=180, bottom=720,
                     x=1070, width=24):
    height = bottom - top
    if height < 2:
        return
    vals = np.linspace(vmax, vmin, height)
    bar = _elevation_rgb(vals, vmin, vmax).reshape(height, 1, 3)
    bar = np.repeat(bar, width, axis=1)
    rgb[top:bottom, x:x + width] = bar
    border = (150, 154, 165)
    _draw_line(rgb, x - 1, top - 1, x + width, top - 1, border, 1)
    _draw_line(rgb, x - 1, bottom, x + width, bottom, border, 1)
    _draw_line(rgb, x - 1, top - 1, x - 1, bottom, border, 1)
    _draw_line(rgb, x + width, top - 1, x + width, bottom, border, 1)
    _draw_text(rgb, 980, 138, "ELEV (M MSL)", scale=2,
               color=(235, 235, 235))
    tx = x + width + 8
    _draw_text(rgb, tx, top - 6, "%.2f" % vmax, scale=2,
               color=(235, 235, 235))
    mid_y = top + height // 2 - 7
    _draw_text(rgb, tx, mid_y, "%.2f" % median, scale=2,
               color=(235, 235, 235))
    _draw_text(rgb, tx, bottom - 8, "%.2f" % vmin, scale=2,
               color=(235, 235, 235))


def _preview_metadata(title, citation, geo, out_tif, out_json,
                      raster_info, e0, n_top, resolution, width, height,
                      bounds):
    fit = geo["fit"]
    payload = {
        "schema": SCHEMA,
        "type": title,
        "crs": {
            "datum": "WGS 84",
            "projection": "UTM",
            "zone": int(geo["zone"]),
            "hemisphere": "N" if int(geo["epsg"]) < 32700 else "S",
            "epsg": int(geo["epsg"]),
            "units": "metre",
        },
        "raster": raster_info,
        "origin_easting_m": float(e0),
        "origin_northing_top_m": float(n_top),
        "pixel_size_m": float(resolution),
        "bounds_utm": bounds,
        "georeferencing": {
            "mode": fit.get("mode"),
            "quality": fit.get("quality"),
            "rotation_deg": fit.get("rotation_deg"),
            "rms_m": fit.get("rms_m"),
            "slam_motion_m": fit.get("slam_motion_m"),
            "gps_motion_m": fit.get("gps_motion_m"),
            "vertical_offset_m": fit.get("vertical_offset_m"),
            "fallback_reason": fit.get("fallback_reason"),
            "yaw_assumed_deg": fit.get("yaw_assumed_deg"),
            "heading_deg_from_north": fit.get("heading_deg_from_north"),
            "heading_source": fit.get("heading_source"),
            "slam_map_plus_x_heading_deg_from_north":
                fit.get("slam_map_plus_x_heading_deg_from_north"),
        },
        "geotiff": os.path.basename(out_tif),
        "metadata_json": os.path.basename(out_json),
        "note": ("PNG is a visual preview only; use the GeoTIFF (or the JSON "
                 "metadata) for GIS / geospatial use."),
    }
    return {
        "Title": title,
        "Software": "post_record_dsm.py (post_record_geodsm/1)",
        "Description": citation,
        "EPSG": str(int(geo["epsg"])),
        "CRS": "WGS 84 / UTM zone %d%s (EPSG:%d)"
               % (int(geo["zone"]),
                  "N" if int(geo["epsg"]) < 32700 else "S",
                  int(geo["epsg"])),
        "GeorefMode": str(fit.get("mode")),
        "GeorefQuality": str(fit.get("quality")),
        "GeoTIFF": os.path.basename(out_tif),
        "MetadataJSON": os.path.basename(out_json),
        "GeoReference": json.dumps(payload, sort_keys=True),
    }


def _fill_triangle(img, zbuf, xs, ys, ds, color):
    """Rasterise one shaded triangle into img with a per-pixel depth buffer."""
    height, width, _ = img.shape
    x0, x1, x2 = float(xs[0]), float(xs[1]), float(xs[2])
    y0, y1, y2 = float(ys[0]), float(ys[1]), float(ys[2])
    d0, d1, d2 = float(ds[0]), float(ds[1]), float(ds[2])
    bx0 = max(0, int(math.floor(min(x0, x1, x2))) - 1)
    bx1 = min(width - 1, int(math.ceil(max(x0, x1, x2))) + 1)
    by0 = max(0, int(math.floor(min(y0, y1, y2))) - 1)
    by1 = min(height - 1, int(math.ceil(max(y0, y1, y2))) + 1)
    if bx0 > bx1 or by0 > by1:
        return False
    denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
    if abs(denom) < 1e-9:
        return False
    yy, xx = np.mgrid[by0:by1 + 1, bx0:bx1 + 1]
    gx = xx.astype(np.float64) + 0.5
    gy = yy.astype(np.float64) + 0.5
    a = ((y1 - y2) * (gx - x2) + (x2 - x1) * (gy - y2)) / denom
    b = ((y2 - y0) * (gx - x2) + (x0 - x2) * (gy - y2)) / denom
    c = 1.0 - a - b
    eps = -1e-4
    mask = (a >= eps) & (b >= eps) & (c >= eps)
    if not mask.any():
        return False
    depth = a * d0 + b * d1 + c * d2
    subz = zbuf[by0:by1 + 1, bx0:bx1 + 1]
    upd = mask & (depth < subz)
    if not upd.any():
        return False
    subz[upd] = depth[upd]
    subimg = img[by0:by1 + 1, bx0:bx1 + 1]
    subimg[upd] = color
    return True


def write_dsm_previews(session, out_prefix, raster, e0, n_top, resolution,
                       geo, citation, out_tif, out_json):
    """Write top (north-up) and isometric PNG previews of the UTM DSM."""
    raster = np.asarray(raster)
    height, width = raster.shape
    valid_mask = raster != np.float32(NODATA)
    if not valid_mask.any():
        raise RuntimeError("DSM raster has no valid cells to preview")
    valid_vals = raster[valid_mask].astype(np.float64)
    vmin = float(valid_vals.min())
    vmax = float(valid_vals.max())
    median = float(np.median(valid_vals))
    epsg = int(geo["epsg"])
    zone = int(geo["zone"])
    hem = "N" if epsg < 32700 else "S"
    fit = geo["fit"]
    warning_text = " ".join(geo.get("warnings") or [])
    bounds = {
        "west_m": float(e0),
        "east_m": float(e0 + width * resolution),
        "north_m": float(n_top),
        "south_m": float(n_top - height * resolution),
        "rows": int(height),
        "cols": int(width),
    }
    footer_text = (
        "E %.2f..%.2f M  N %.2f..%.2f M  |  ELEV %.2f..%.2f M MSL "
        "(MEDIAN %.2f)  |  RES %.2f M  |  RASTER %dx%d PX  |  "
        "GEOTIFF: %s  |  JSON: %s"
        % (bounds["west_m"], bounds["east_m"], bounds["south_m"],
           bounds["north_m"], vmin, vmax, median, resolution,
           width, height, os.path.basename(out_tif),
           os.path.basename(out_json)))
    geo_for_header = dict(geo)
    geo_for_header["resolution"] = float(resolution)
    geo_for_header["valid_cells"] = int(valid_mask.sum())

    cw, ch = 1200, 900
    bg = (22, 24, 28)
    map_left = 40
    map_top = 105
    map_footer = 115
    avail_w = cw - map_left - 190
    avail_h = ch - map_top - map_footer

    # ---- top view (north-up) ----
    top_img = np.empty((ch, cw, 3), dtype=np.uint8)
    top_img[:] = bg
    _render_preview_header(top_img, "DSM TOP VIEW (NORTH UP)",
                           geo_for_header)
    scale = min(avail_w / float(width), avail_h / float(height))
    out_w = max(1, int(round(width * scale)))
    out_h = max(1, int(round(height * scale)))
    x0 = map_left + (avail_w - out_w) // 2
    y0 = map_top + (avail_h - out_h) // 2
    rows = np.minimum(((np.arange(out_h) + 0.5) * height / out_h)
                      .astype(np.int64), height - 1)
    cols = np.minimum(((np.arange(out_w) + 0.5) * width / out_w)
                      .astype(np.int64), width - 1)
    r2 = raster[np.ix_(rows, cols)]
    v2 = r2 != np.float32(NODATA)
    patch = top_img[y0:y0 + out_h, x0:x0 + out_w]
    patch[:] = (16, 18, 22)
    if v2.any():
        patch[v2] = _elevation_rgb(r2[v2], vmin, vmax)
    border = (130, 136, 148)
    _draw_line(top_img, x0 - 1, y0 - 1, x0 + out_w, y0 - 1, border, 1)
    _draw_line(top_img, x0 - 1, y0 + out_h, x0 + out_w, y0 + out_h,
               border, 1)
    _draw_line(top_img, x0 - 1, y0 - 1, x0 - 1, y0 + out_h, border, 1)
    _draw_line(top_img, x0 + out_w, y0 - 1, x0 + out_w, y0 + out_h,
               border, 1)
    # north arrow (top-right inside map)
    ax = x0 + out_w - 24
    ay = y0 + 24
    _draw_text(top_img, ax - 5, ay - 18, "N", scale=2,
               color=(255, 255, 255))
    _draw_line(top_img, ax, ay + 30, ax, ay + 6, (255, 255, 255), 2)
    _draw_line(top_img, ax, ay + 6, ax - 7, ay + 16, (255, 255, 255), 2)
    _draw_line(top_img, ax, ay + 6, ax + 7, ay + 16, (255, 255, 255), 2)
    # scale bar
    span_m = float(width) * float(resolution)
    bar_m = _nice_length_m(span_m)
    bar_px = max(1, int(round(bar_m / max(span_m, 1e-9) * out_w)))
    bx = map_left
    by = ch - 74
    _draw_line(top_img, bx, by, bx + bar_px, by, (255, 255, 255), 2)
    _draw_line(top_img, bx, by - 6, bx, by + 6, (255, 255, 255), 2)
    _draw_line(top_img, bx + bar_px, by - 6, bx + bar_px, by + 6,
               (255, 255, 255), 2)
    label = ("%g M" % bar_m)
    _draw_text(top_img, bx, by - 28, label, scale=2,
               color=(255, 255, 255))
    _render_preview_footer(top_img, footer_text, warning_text)
    _render_colorbar(top_img, vmin, vmax, median)
    top_path = os.path.join(session, out_prefix + "_top.png")
    top_meta = _preview_metadata(
        "DSM top view (north-up)", citation, geo, out_tif, out_json,
        {"width_px": cw, "height_px": ch,
         "direction": "north-up (UTM northing up)"},
        e0, n_top, resolution, width, height, bounds)
    write_png_rgb(top_path, top_img, top_meta)

    # ---- isometric view (camera from SW, vertical exaggeration 2x) ----
    iso_img = np.empty((ch, cw, 3), dtype=np.uint8)
    iso_img[:] = bg
    exag = 2.0
    _render_preview_header(
        iso_img, "DSM ISOMETRIC VIEW (CAMERA FROM SW)",
        geo_for_header, extra="VERT EXAG %.1fX" % exag)
    rr, cc = np.nonzero(valid_mask)
    east = e0 + (cc.astype(np.float64) + 0.5) * resolution
    north = n_top - (rr.astype(np.float64) + 0.5) * resolution
    zvals = raster[rr, cc].astype(np.float64)
    ec = east - float(east.mean())
    nc = north - float(north.mean())
    zc = (zvals - float(zvals.mean())) * exag
    inv_s2 = 1.0 / math.sqrt(2.0)
    sin_a = math.sin(math.radians(35.26438968))
    cos_a = math.cos(math.radians(35.26438968))
    u = (ec - nc) * inv_s2
    hdir = (ec + nc) * inv_s2
    v_up = hdir * sin_a + zc * cos_a
    depth = hdir * cos_a - zc * sin_a
    u_min, u_max = float(u.min()), float(u.max())
    v_min, v_max = float(v_up.min()), float(v_up.max())
    pad = 24
    scale_iso = min((avail_w - 2 * pad) / max(u_max - u_min, 1e-9),
                    (avail_h - 2 * pad) / max(v_max - v_min, 1e-9))
    ox = map_left + (avail_w - (u_max - u_min) * scale_iso) / 2.0
    oy = map_top + (avail_h - (v_max - v_min) * scale_iso) / 2.0
    px = ox + (u - u_min) * scale_iso
    py = oy + (v_max - v_up) * scale_iso
    colors = _elevation_rgb(zvals, vmin, vmax)
    px_grid = np.full((height, width), np.nan, dtype=np.float64)
    py_grid = np.full((height, width), np.nan, dtype=np.float64)
    depth_grid = np.full((height, width), np.nan, dtype=np.float64)
    color_grid = np.zeros((height, width, 3), dtype=np.uint8)
    px_grid[rr, cc] = px
    py_grid[rr, cc] = py
    depth_grid[rr, cc] = depth
    color_grid[rr, cc] = colors
    zbuf = np.full((ch, cw), np.inf, dtype=np.float64)
    triangles = 0
    for r in range(height - 1):
        both = valid_mask[r] & valid_mask[r + 1]
        cols = np.nonzero(both[:-1] & valid_mask[r, 1:]
                          & valid_mask[r + 1, 1:])[0]
        for c in cols:
            p00 = (r, c)
            p01 = (r, c + 1)
            p10 = (r + 1, c)
            p11 = (r + 1, c + 1)
            for tri in ((p00, p01, p10), (p01, p11, p10)):
                xs = [px_grid[i, j] for i, j in tri]
                ys = [py_grid[i, j] for i, j in tri]
                ds = [depth_grid[i, j] for i, j in tri]
                col = np.mean([color_grid[i, j] for i, j in tri],
                              axis=0).astype(np.uint8)
                if _fill_triangle(iso_img, zbuf, xs, ys, ds, col):
                    triangles += 1
    if triangles == 0:
        radius = max(1, int(round(scale_iso * resolution / 8.0)))
        order = np.argsort(-depth)
        for idx in order:
            cx = int(round(float(px[idx])))
            cy = int(round(float(py[idx])))
            xa = max(0, cx - radius)
            xb = min(cw, cx + radius + 1)
            ya = max(0, cy - radius)
            yb = min(ch, cy + radius + 1)
            if xa < xb and ya < yb:
                iso_img[ya:yb, xa:xb] = colors[idx]
    axis_ox = 52
    axis_oy = ch - 90
    _draw_line(iso_img, axis_ox, axis_oy, axis_ox + 34, axis_oy - 16,
               (255, 255, 255), 1)
    _draw_text(iso_img, axis_ox + 39, axis_oy - 24, "E", scale=1,
               color=(255, 255, 255))
    _draw_line(iso_img, axis_ox, axis_oy, axis_ox - 34, axis_oy - 16,
               (255, 255, 255), 1)
    _draw_text(iso_img, axis_ox - 46, axis_oy - 24, "N", scale=1,
               color=(255, 255, 255))
    _render_preview_footer(iso_img, footer_text, warning_text)
    _render_colorbar(iso_img, vmin, vmax, median)
    iso_path = os.path.join(session, out_prefix + "_iso.png")
    iso_meta = _preview_metadata(
        "DSM isometric view", citation, geo, out_tif, out_json,
        {"width_px": cw, "height_px": ch,
         "direction": "isometric, camera from south-west, vertical "
                      "exaggeration %.1fx" % exag,
         "vertical_exaggeration": exag},
        e0, n_top, resolution, width, height, bounds)
    write_png_rgb(iso_path, iso_img, iso_meta)

    return {
        "top": {
            "file": os.path.basename(top_path),
            "path": top_path,
            "bytes": int(os.path.getsize(top_path)),
            "width_px": cw, "height_px": ch,
        },
        "isometric": {
            "file": os.path.basename(iso_path),
            "path": iso_path,
            "bytes": int(os.path.getsize(iso_path)),
            "width_px": cw, "height_px": ch,
            "vertical_exaggeration": exag,
            "mesh_triangles": int(triangles),
        },
        "metadata_embedded": True,
    }


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Create a georeferenced DSM (GeoTIFF + JSON metadata) "
                    "from a finished standalone recording session.")
    parser.add_argument("session_dir",
                        help="recording session folder with chunk_*.pcd, "
                             "chunk_*_odom.csv and gps.csv")
    parser.add_argument("--resolution", type=float, default=0.5,
                        help="DSM pixel size in metres (default 0.5)")
    parser.add_argument("--corridor-radius", type=float, default=30.0,
                        help="keep points within this distance of the SLAM "
                             "trajectory (default 30 m; 0 disables)")
    parser.add_argument("--corridor-cell", type=float, default=5.0,
                        help="corridor lookup cell size (default 5 m)")
    parser.add_argument("--voxel", type=float, default=0.3,
                        help="voxel size for the noise filter (default 0.3 m)")
    parser.add_argument("--min-neighbors", type=int, default=3,
                        help="minimum occupied voxels in 3x3x3 (default 3)")
    parser.add_argument("--cell-rank", type=int, default=3,
                        help="use the N-th highest point per cell "
                             "(default 3)")
    parser.add_argument("--gps-min-quality", type=int, default=1,
                        help="minimum NMEA fix_quality to use (default 1)")
    parser.add_argument("--min-slam-motion", type=float, default=3.0,
                        help="minimum SLAM trajectory bounding diagonal for "
                             "a GPS trajectory fit; below it anchor-only "
                             "fallback is used (default 3 m)")
    parser.add_argument("--max-fit-rms", type=float, default=5.0,
                        help="maximum GPS/SLAM fit RMS in metres (default 5)")
    parser.add_argument("--deg", type=parse_deg_value, default=None,
                        metavar="DEG",
                        help="compass heading of the LiDAR forward (+Y in the "
                             "SLAM map) direction in degrees clockwise from "
                             "true north (0=north, 90=east, 180=south, "
                             "270=west), e.g. --deg=270 or --deg=270degree.  "
                             "For stationary sessions where GPS/SLAM motion "
                             "cannot recover the heading; an explicit nonzero "
                             "value overrides the trajectory fit.  Omit it or "
                             "pass 0 to use the calibrated default heading "
                             "(%.0f deg clockwise from north) when the "
                             "trajectory fit cannot recover the heading; "
                             "moving sessions still use the GPS/SLAM fit."
                             % CALIBRATED_DEFAULT_HEADING_DEG)
    parser.add_argument("--out-prefix", default="dsm_geo",
                        help="output basename in the session folder "
                             "(default dsm_geo -> dsm_geo.tif / dsm_geo.json)")
    parser.add_argument("--quiet", action="store_true",
                        help="only log warnings/summary")
    args = parser.parse_args(argv)
    if args.resolution <= 0:
        parser.error("--resolution must be > 0")
    if args.corridor_radius < 0:
        parser.error("--corridor-radius must be >= 0")
    if args.voxel < 0:
        parser.error("--voxel must be >= 0")
    if args.min_neighbors < 1:
        parser.error("--min-neighbors must be >= 1")
    if args.cell_rank < 1 or args.cell_rank > 20:
        parser.error("--cell-rank must be between 1 and 20")
    if args.min_slam_motion < 0 or args.max_fit_rms <= 0:
        parser.error("invalid motion/fit threshold")
    if not args.out_prefix or "/" in args.out_prefix:
        parser.error("--out-prefix must be a plain file basename")
    return args


def main(argv=None):
    global _LOG_HANDLE
    args = parse_args(argv)
    session = os.path.abspath(os.path.expanduser(args.session_dir))
    if not os.path.isdir(session):
        log("ERROR: session folder not found: %s" % session)
        return 2
    log_path = os.path.join(session, args.out_prefix + ".log")
    try:
        _LOG_HANDLE = open(log_path, "w")
    except Exception as exc:
        _LOG_HANDLE = None
        print("[post_dsm] WARNING: could not open log %s: %s"
              % (log_path, exc))
    started = time.time()
    log("session: %s" % session)
    try:
        surface = build_cell_surface(session, args)
        geo = georeference(session, surface, args)
        raster, e0, n_top, width, height = rasterize_utm(
            surface, geo, args.resolution)
        valid_pix = raster != np.float32(NODATA)
        valid_vals = raster[valid_pix].astype(np.float64)
        if len(valid_vals) == 0:
            raise RuntimeError("georeferenced raster has no valid cells")
        citation = (
            "WGS 84 / UTM zone %d%s (EPSG:%d); DSM surface heights in metres "
            "above mean sea level (NMEA GGA altitude); pixel %.2f m; "
            "post-record processed from %d SLAM chunks / %d GPS fixes"
            % (geo["zone"], "N" if geo["epsg"] < 32700 else "S",
               geo["epsg"], args.resolution,
               len(surface["chunk_files"]), geo["gps_fixes"]))
        out_tif = os.path.join(session, args.out_prefix + ".tif")
        out_json = os.path.join(session, args.out_prefix + ".json")
        log("raster: %dx%d px at %.2f m (origin E %.3f, N %.3f), %d valid "
            "cells, elevation %.3f..%.3f m"
            % (width, height, args.resolution, e0, n_top,
               len(valid_vals), float(valid_vals.min()),
               float(valid_vals.max())))
        write_georeferenced_geotiff(out_tif, raster, e0, n_top,
                                    args.resolution, geo["epsg"], citation)
        shape, tags = read_geotiff_info(out_tif)
        if tuple(shape[:2]) != (height, width):
            raise RuntimeError("GeoTIFF read-back shape mismatch: %s vs %s"
                               % (shape, (height, width)))
        previews = {"top": None, "isometric": None,
                    "metadata_embedded": False}
        try:
            previews = write_dsm_previews(
                session, args.out_prefix, raster, e0, n_top,
                args.resolution, geo, citation, out_tif, out_json)
            log("wrote %s (%d bytes, %dx%d)"
                % (previews["top"]["file"], previews["top"]["bytes"],
                   previews["top"]["width_px"],
                   previews["top"]["height_px"]))
            log("wrote %s (%d bytes, %dx%d)"
                % (previews["isometric"]["file"],
                   previews["isometric"]["bytes"],
                   previews["isometric"]["width_px"],
                   previews["isometric"]["height_px"]))
        except Exception as exc:
            log("WARNING: preview PNG generation failed: %s" % exc)
            geo["warnings"].append("preview PNG generation failed: %s" % exc)
        elapsed = time.time() - started
        fit = geo["fit"]
        json_data = {
            "schema": SCHEMA,
            "created_utc": datetime.datetime.utcnow().strftime(
                "%Y-%m-%dT%H:%M:%SZ"),
            "session_dir": session,
            "elapsed_s": round(elapsed, 2),
            "inputs": {
                "chunk_pcd_files": len(surface["chunk_files"]),
                "odom_files": surface["odom_files"],
                "odom_rows": int(len(surface["traj_t"])),
                "points_total": int(surface["total_points"]),
                "gps_csv_rows": int(geo["gps_rows_raw"]),
                "gps_unique_fixes": int(geo["gps_fixes"]),
                "gps_matched_fixes": int(geo["gps_matched"]),
            },
            "parameters": {
                "resolution_m": args.resolution,
                "corridor_radius_m": args.corridor_radius,
                "corridor_cell_m": args.corridor_cell,
                "voxel_m": args.voxel,
                "min_neighbors": args.min_neighbors,
                "cell_rank": args.cell_rank,
                "gps_min_quality": args.gps_min_quality,
                "min_slam_motion_m": args.min_slam_motion,
                "max_fit_rms_m": args.max_fit_rms,
                "deg_heading": args.deg,
                "calibrated_default_heading_deg":
                    CALIBRATED_DEFAULT_HEADING_DEG,
                "surface": "dsm",
                "ground_classification": "none",
            },
            "counts": {
                "corridor_points": int(surface["corridor_points"]),
                "noise_rejected_points": int(surface["noise_rejected"]),
                "noise_kept_points": int(surface["noise_kept"]),
                "occupied_voxels": int(surface["occupied_voxels"]),
                "dsm_cells": int(len(surface["cell_z"])),
                "raster_pixels": int(width * height),
                "raster_valid_pixels": int(valid_pix.sum()),
                "raster_nodata_pixels": int((~valid_pix).sum()),
            },
            "crs": {
                "model": "WGS 84 / UTM",
                "datum": "WGS 84",
                "epsg": int(geo["epsg"]),
                "utm_zone": int(geo["zone"]),
                "hemisphere": "N" if geo["epsg"] < 32700 else "S",
                "units": "metre",
                "geotiff_raster_type": "PixelIsArea",
                "vertical_datum": fit["vertical_datum"],
            },
            "elevation": {
                "units": "m",
                "datum": "MSL (NMEA GGA altitude)",
                "min_m": float(valid_vals.min()),
                "median_m": float(np.median(valid_vals)),
                "p99_m": float(np.percentile(valid_vals, 99)),
                "max_m": float(valid_vals.max()),
                "nodata": float(NODATA),
            },
            "bounds_utm": {
                "origin_easting_m": float(e0),
                "origin_northing_top_m": float(n_top),
                "west_m": float(e0),
                "east_m": float(e0 + width * args.resolution),
                "north_m": float(n_top),
                "south_m": float(n_top - height * args.resolution),
                "pixel_width_m": float(args.resolution),
                "rows": int(height),
                "cols": int(width),
            },
            "georeferencing": fit,
            "georeferencing_notes": geo["notes"],
            "warnings": geo["warnings"],
            "outputs": {
                "geotiff": os.path.basename(out_tif),
                "metadata": os.path.basename(out_json),
                "log": os.path.basename(log_path),
                "log_written": _LOG_HANDLE is not None,
                "geotiff_bytes": int(os.path.getsize(out_tif)),
                "geotiff_tags_present": sorted(tags.keys()),
            },
        }
        if previews.get("top"):
            json_data["outputs"].update({
                "preview_top": previews["top"]["file"],
                "preview_top_bytes": previews["top"]["bytes"],
                "preview_top_px": [previews["top"]["width_px"],
                                   previews["top"]["height_px"]],
                "preview_isometric": previews["isometric"]["file"],
                "preview_isometric_bytes": previews["isometric"]["bytes"],
                "preview_isometric_px": [
                    previews["isometric"]["width_px"],
                    previews["isometric"]["height_px"]],
                "preview_vertical_exaggeration":
                    previews["isometric"]["vertical_exaggeration"],
                "preview_isometric_triangles":
                    previews["isometric"]["mesh_triangles"],
                "preview_metadata_embedded":
                    bool(previews.get("metadata_embedded")),
            })
        with open(out_json, "w") as handle:
            json.dump(json_data, handle, indent=2, sort_keys=True)
            handle.write("\n")
        log("wrote %s (%d bytes)" % (out_tif, json_data["outputs"]
                                     ["geotiff_bytes"]))
        log("wrote %s" % out_json)
        log("done in %.1f s: %d cells, EPSG:%d, georef=%s (%s), warnings=%d"
            % (elapsed, len(surface["cell_z"]), geo["epsg"],
               fit["mode"], fit["quality"], len(geo["warnings"])))
        return 0
    except Exception as exc:
        log("ERROR: %s" % exc)
        import traceback
        tb = traceback.format_exc()
        print(tb)
        if _LOG_HANDLE is not None:
            try:
                _LOG_HANDLE.write(tb)
                _LOG_HANDLE.flush()
            except Exception:
                pass
        return 1
    finally:
        if _LOG_HANDLE is not None:
            try:
                _LOG_HANDLE.close()
            except Exception:
                pass
            _LOG_HANDLE = None


if __name__ == "__main__":
    sys.exit(main())
