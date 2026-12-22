#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Build ``final_report.txt`` for a standalone recording session.

Usage:
    python3 scripts/record_report.py <session-dir> [--write]

Without --write the report is printed to stdout.  With --write it is atomically
written to <session-dir>/final_report.txt (the same text is still printed).

The report reads only files the recorder wrote: session.json, index.csv,
health.csv and the chunk_*.pcd / chunk_*_imu.csv / chunk_*_odom.csv files.
It never changes a recording file.  Python 3 only, no third-party modules.
"""

from __future__ import print_function

import csv
import json
import os
import sys
from collections import OrderedDict


PASS = "PASS"
WARN = "WARN"
FAIL = "FAIL"
INFO = "INFO"

# Healthy ranges used by the automatic checks.  Keep these in one place and
# explain them in the "HOW TO READ THIS REPORT" section at the bottom.
REGISTERED_PASS_PCT = 99.0
REGISTERED_WARN_PCT = 95.0
IMU_RATE_PASS = (195.0, 205.0)
IMU_RATE_WARN = (185.0, 215.0)
IMU_GAP_PASS_S = 0.05
IMU_GAP_WARN_S = 0.20
LIDAR_RATE_PASS = (9.5, 10.5)
LIDAR_RATE_WARN = (8.5, 11.5)
ODOM_RATE_PASS = (9.5, 10.5)
ODOM_RATE_WARN = (8.5, 11.5)
LAG_POS_PASS_S = 0.5
LAG_POS_WARN_S = 2.0
TEMP_PASS_C = 80.0
TEMP_WARN_C = 90.0
DISK_WARN_FACTOR = 2.0


def _read_json(path):
    try:
        with open(path, "r") as fh:
            return json.load(fh)
    except Exception:
        return None


def _read_csv(path):
    if not os.path.isfile(path):
        return [], []
    try:
        with open(path, "r") as fh:
            reader = csv.reader(fh)
            rows = [r for r in reader if r]
    except Exception:
        return [], []
    if not rows:
        return [], []
    return rows[0], rows[1:]


def _num(value, default=None):
    try:
        if value is None or value == "" or value == "n/a":
            return default
        return float(value)
    except (TypeError, ValueError):
        return default


def _int(value, default=0):
    v = _num(value)
    return default if v is None else int(v)


def _fmt_num(value, fmt="%.2f", dash="n/a"):
    if value is None:
        return dash
    try:
        return fmt % value
    except Exception:
        return str(value)


def _pcd_check(path, bytes_per_point):
    """Return (ok, points, body_bytes, expected_bytes, error)."""
    try:
        with open(path, "rb") as fh:
            header = []
            size = 0
            max_lines = 40
            while len(header) < max_lines:
                line = fh.readline()
                if not line:
                    return False, 0, 0, 0, "no DATA line in header"
                header.append(line)
                if line.startswith(b"DATA"):
                    break
        header_bytes = b"".join(header)
        if not header[-1].startswith(b"DATA binary"):
            return False, 0, 0, 0, "not a binary PCD"
        points = None
        step = None
        for line in header:
            text = line.decode("ascii", "replace").strip()
            if text.startswith("POINTS"):
                try:
                    points = int(text.split()[1])
                except IndexError:
                    pass
            elif text.startswith("POINT_STEP"):
                try:
                    step = int(text.split()[1])
                except (IndexError, ValueError):
                    pass
        if points is None:
            return False, 0, 0, 0, "no POINTS in header"
        if bytes_per_point is None:
            bytes_per_point = step if step else 16
        body = os.path.getsize(path) - len(header_bytes)
        expected = points * bytes_per_point
        if body != expected:
            return (False, points, body, expected,
                    "header POINTS=%d expects %d bytes, file has %d"
                    % (points, expected, body))
        return True, points, body, expected, ""
    except IOError as exc:
        return False, 0, 0, 0, str(exc)


def _csv_scan(path, expected_rows=None):
    """Read a chunk CSV: return dict with rows, first/last stamp, max gap,
    non_monotonic count, error."""
    out = {
        "rows": 0, "first": None, "last": None, "max_gap": None,
        "non_monotonic": 0, "error": "", "rows_match": None,
    }
    if not os.path.isfile(path):
        out["error"] = "file missing"
        return out
    prev = None
    max_gap = 0.0
    rows = 0
    try:
        with open(path, "r") as fh:
            reader = csv.reader(fh)
            next(reader, None)  # header
            for row in reader:
                if not row:
                    continue
                stamp = _num(row[0])
                if stamp is None:
                    continue
                rows += 1
                if out["first"] is None:
                    out["first"] = stamp
                if prev is not None:
                    d = stamp - prev
                    if d < 0:
                        out["non_monotonic"] += 1
                    elif d > max_gap:
                        max_gap = d
                prev = stamp
                out["last"] = stamp
    except IOError as exc:
        out["error"] = str(exc)
        return out
    out["rows"] = rows
    if rows >= 2:
        out["max_gap"] = max_gap
    if expected_rows is not None:
        out["rows_match"] = (rows == expected_rows)
    return out


class Check(object):
    def __init__(self, name, value, target, result, note=""):
        self.name = name
        self.value = value
        self.target = target
        self.result = result
        self.note = note


def _range_result(value, pass_range, warn_range):
    if value is None:
        return WARN
    lo_pass, hi_pass = pass_range
    lo_warn, hi_warn = warn_range
    if lo_pass <= value <= hi_pass:
        return PASS
    if lo_warn <= value <= hi_warn:
        return WARN
    return FAIL


def _mean(values):
    vals = [v for v in values if v is not None]
    if not vals:
        return None
    return sum(vals) / float(len(vals))


def _median_positive(values):
    # Rates: use the median of the non-zero 1 Hz samples.  The warm-up second
    # and the second after the source stops are 0 Hz and must not lower the
    # typical rate.
    vals = sorted(v for v in values if v is not None and v > 0)
    if not vals:
        return None
    mid = len(vals) // 2
    if len(vals) % 2:
        return vals[mid]
    return 0.5 * (vals[mid - 1] + vals[mid])


def build_report(session_dir):
    """Return the report as a string."""
    session_dir = os.path.abspath(session_dir)
    session = _read_json(os.path.join(session_dir, "session.json")) or {}
    recorder = session.get("recorder", {}) or {}
    slam = session.get("slam", {}) or {}
    sensor = session.get("sensor", {}) or {}
    git = session.get("git", {}) or {}
    lagm = session.get("lag", {}) or {}
    pcdm = session.get("pcd", {}) or {}

    index_header, index_rows = _read_csv(os.path.join(session_dir, "index.csv"))
    health_header, health_rows = _read_csv(os.path.join(session_dir, "health.csv"))

    def col(header, row, name):
        try:
            return row[header.index(name)]
        except (ValueError, IndexError):
            return ""

    # ---- chunks from index.csv (fall back to files on disk) -----------------
    chunks = []
    for row in index_rows:
        chunks.append(OrderedDict([
            ("chunk", _int(col(index_header, row, "chunk"))),
            ("points", _int(col(index_header, row, "points"))),
            ("registered_scans", _int(col(index_header, row, "registered_scans"))),
            ("input_scans", _int(col(index_header, row, "input_scans"))),
            ("imu_samples", _int(col(index_header, row, "imu_samples"))),
            ("odom_samples", _int(col(index_header, row, "odom_samples"))),
            ("late_imu", _int(col(index_header, row, "late_imu"))),
            ("late_odom", _int(col(index_header, row, "late_odom"))),
            ("status", col(index_header, row, "status")),
            ("chunk_start_s", _num(col(index_header, row, "chunk_start_s"))),
            ("chunk_end_s", _num(col(index_header, row, "chunk_end_s"))),
        ]))
    disk_pcd = sorted(f for f in os.listdir(session_dir)
                      if f.startswith("chunk_") and f.endswith(".pcd")) \
        if os.path.isdir(session_dir) else []

    # ---- totals -------------------------------------------------------------
    total_points = sum(c["points"] for c in chunks)
    total_reg = sum(c["registered_scans"] for c in chunks)
    total_in = sum(c["input_scans"] for c in chunks)
    total_imu = sum(c["imu_samples"] for c in chunks)
    total_odom = sum(c["odom_samples"] for c in chunks)
    total_late = sum(c["late_imu"] + c["late_odom"] for c in chunks)
    # session.json is authoritative for the run-level counters.
    if recorder:
        total_points = _int(recorder.get("points_written"), total_points)
        total_reg = _int(recorder.get("registered_scans_written"), total_reg)
        total_in = _int(recorder.get("input_scans_received"), total_in)
        total_imu = _int(recorder.get("imu_samples_written"), total_imu)
        total_odom = _int(recorder.get("odom_samples_written"), total_odom)
        total_late = (_int(recorder.get("late_imu")) +
                      _int(recorder.get("late_odom")))
    reg_pct = None
    if total_in > 0:
        reg_pct = 100.0 * total_reg / total_in
    elif _num(recorder.get("registered_pct")) is not None:
        reg_pct = _num(recorder.get("registered_pct"))

    # ---- chunk file integrity ----------------------------------------------
    bytes_per_point = _int(pcdm.get("bytes_per_point"), 16) or 16
    integrity_ok = True
    integrity_notes = []
    pcd_ok_count = 0
    for c in chunks:
        n = c["chunk"]
        pcd_file = os.path.join(session_dir, "chunk_%04d.pcd" % n)
        ok, pts, body, expected, err = _pcd_check(pcd_file, bytes_per_point)
        if not ok:
            integrity_ok = False
            integrity_notes.append("chunk %04d PCD: %s" % (n, err))
        else:
            pcd_ok_count += 1
            if pts != c["points"]:
                integrity_ok = False
                integrity_notes.append(
                    "chunk %04d PCD POINTS=%d but index says %d"
                    % (n, pts, c["points"]))

    imu_scans = {}
    odom_scans = {}
    csv_mismatch = []
    max_gap_imu = None
    max_gap_odom = None
    prev_last_imu = None
    prev_last_odom = None
    non_mono = 0
    for c in chunks:
        n = c["chunk"]
        imu = _csv_scan(os.path.join(session_dir, "chunk_%04d_imu.csv" % n))
        odom = _csv_scan(os.path.join(session_dir, "chunk_%04d_odom.csv" % n))
        imu_scans[n] = imu
        odom_scans[n] = odom
        if imu["rows"] != c["imu_samples"]:
            csv_mismatch.append("chunk %04d IMU rows %d != index %d"
                                % (n, imu["rows"], c["imu_samples"]))
        if odom["rows"] != c["odom_samples"]:
            csv_mismatch.append("chunk %04d odom rows %d != index %d"
                                % (n, odom["rows"], c["odom_samples"]))
        non_mono += imu["non_monotonic"] + odom["non_monotonic"]
        if imu["max_gap"] is not None:
            max_gap_imu = imu["max_gap"] if max_gap_imu is None \
                else max(max_gap_imu, imu["max_gap"])
        if odom["max_gap"] is not None:
            max_gap_odom = odom["max_gap"] if max_gap_odom is None \
                else max(max_gap_odom, odom["max_gap"])
        # continuity across chunk boundary (in stamp order of chunks)
        if prev_last_imu is not None and imu["first"] is not None:
            gap = imu["first"] - prev_last_imu
            if gap < 0:
                non_mono += 1
            elif max_gap_imu is None or gap > max_gap_imu:
                max_gap_imu = gap
        if prev_last_odom is not None and odom["first"] is not None:
            gap = odom["first"] - prev_last_odom
            if gap < 0:
                non_mono += 1
            elif max_gap_odom is None or gap > max_gap_odom:
                max_gap_odom = gap
        if imu["last"] is not None:
            prev_last_imu = imu["last"]
        if odom["last"] is not None:
            prev_last_odom = odom["last"]
    if csv_mismatch:
        integrity_ok = False
        integrity_notes.extend(csv_mismatch)

    # ---- health.csv ---------------------------------------------------------
    def hcol(name):
        if name not in health_header:
            return []
        idx = health_header.index(name)
        vals = []
        for row in health_rows:
            if idx < len(row):
                vals.append(row[idx])
        return vals

    if "recording_active" in health_header:
        ci = health_header.index("recording_active")
        active_rows = [r for r in health_rows
                       if len(r) > ci and r[ci] == "1"]
    else:
        active_rows = health_rows

    def hvals(name):
        if name not in health_header:
            return []
        ci = health_header.index(name)
        return [r[ci] for r in active_rows if len(r) > ci]

    input_hz = [_num(v) for v in hvals("input_hz")]
    cloud_hz = [_num(v) for v in hvals("cloud_hz")]
    imu_hz = [_num(v) for v in hvals("imu_hz")]
    odom_hz = [_num(v) for v in hvals("odom_hz")]
    lag_vals = []
    lag_invalid = 0
    for r in active_rows:
        if "fastlio_lag_s" not in health_header or "lag_valid" not in health_header:
            break
        li = health_header.index("fastlio_lag_s")
        vi = health_header.index("lag_valid")
        if li < len(r) and vi < len(r):
            if r[vi] == "1":
                lv = _num(r[li])
                if lv is not None:
                    lag_vals.append(lv)
            elif r[vi] == "0":
                lag_invalid += 1
    lag_max_pos = max(lag_vals) if lag_vals else None
    lag_min = min(lag_vals) if lag_vals else None
    lag_resets = _int(lagm.get("resets"), 0)
    lag_samples_valid = _int(lagm.get("samples_valid"), len(lag_vals))
    lag_incomp = _int(lagm.get("incomparable_samples"), 0)

    cpu_vals = [_num(v) for v in hvals("cpu_pct") if _num(v) is not None]
    temp_vals = [_num(v) for v in hvals("cpu_temp_c") if _num(v) is not None]
    mem_vals = [_num(v) for v in hvals("mem_used_pct") if _num(v) is not None]
    disk_vals = [_num(v) for v in hvals("disk_free_gb") if _num(v) is not None]
    disk_min = min(disk_vals) if disk_vals else None
    disk_end = disk_vals[-1] if disk_vals else None
    temp_max = max(temp_vals) if temp_vals else None
    cpu_max = max(cpu_vals) if cpu_vals else None
    mem_max = max(mem_vals) if mem_vals else None

    # ---- events / drops -----------------------------------------------------
    queue = recorder.get("queue", {}) or {}
    dropped = queue.get("dropped", {}) or {}
    drop_cloud = _int(dropped.get("cloud"))
    drop_imu = _int(dropped.get("imu"))
    drop_odom = _int(dropped.get("odom"))
    drop_input = _int(dropped.get("input"))
    drop_total = (queue.get("total_dropped")
                  if queue.get("total_dropped") is not None
                  else drop_cloud + drop_imu + drop_odom + drop_input)
    drop_total = _int(drop_total)
    received = _int(queue.get("total_received"), 0)
    events = slam.get("events", {}) or {}
    ev_skip = _int(events.get("skip_no_point"))
    ev_buf = _int(events.get("buffer_drops"))
    ev_loop = _int(events.get("loop_back"))

    min_free_gb = _num(recorder.get("min_free_gb"), 1.0) or 1.0
    duration = _num(recorder.get("duration_s"))
    if duration is None:
        starts = [c["chunk_start_s"] for c in chunks if c["chunk_start_s"] is not None]
        ends = [c["chunk_end_s"] for c in chunks if c["chunk_end_s"] is not None]
        if starts and ends:
            duration = max(ends) - min(starts)

    # ---- checks -------------------------------------------------------------
    checks = []
    status = session.get("status", "unknown")
    if not session:
        checks.append(Check("session.json", "missing", "present", FAIL,
                            "the recorder did not write session metadata"))
    checks.append(Check("recording status", str(status), "complete",
                        PASS if status == "complete" else FAIL))
    errors = session.get("errors", []) or []
    checks.append(Check("recorder errors", str(len(errors)), "0",
                        PASS if not errors else FAIL,
                        "; ".join(str(e) for e in errors[:3])))

    chunks_written = _int(recorder.get("chunks_written"), len(chunks))
    checks.append(Check("chunks on disk", "%d (index: %d, written: %d)"
                        % (len(disk_pcd), len(chunks), chunks_written),
                        "all chunks present",
                        PASS if disk_pcd and len(disk_pcd) == chunks_written
                        and len(disk_pcd) == len(chunks) else FAIL))
    checks.append(Check("PCD header vs body size", "%d/%d match"
                        % (pcd_ok_count, len(chunks)), "all match",
                        PASS if (chunks and integrity_ok
                                 and pcd_ok_count == len(chunks))
                        else FAIL,
                        "; ".join(integrity_notes[:3])))
    checks.append(Check("CSV rows vs index", "match" if not csv_mismatch else
                        "%d mismatch(es)" % len(csv_mismatch), "all match",
                        PASS if (chunks and not csv_mismatch) else FAIL,
                        "; ".join(csv_mismatch[:3])))
    checks.append(Check("timestamps monotonic", "yes" if non_mono == 0
                        else "%d problem(s)" % non_mono, "yes",
                        PASS if (chunks and non_mono == 0) else FAIL))
    skipped_chunks = _int(recorder.get("chunks_skipped"))
    pending = _int(recorder.get("pending_overflow"))
    checks.append(Check("skipped chunks / pending overflow",
                        "%d / %d" % (skipped_chunks, pending), "0 / 0",
                        PASS if skipped_chunks == 0 and pending == 0 else WARN))

    checks.append(Check("input scans (/livox/lidar)", str(total_in), "> 0",
                        PASS if total_in > 0 else FAIL))
    if reg_pct is None:
        checks.append(Check("registered scans", "%d / %d" % (total_reg, total_in),
                            ">= %.0f %%" % REGISTERED_PASS_PCT, FAIL))
    else:
        if reg_pct >= REGISTERED_PASS_PCT:
            res = PASS
        elif reg_pct >= REGISTERED_WARN_PCT:
            res = WARN
        else:
            res = FAIL
        miss = total_in - total_reg
        missing_note = ("%d input scan(s) not registered" % miss) if miss > 0 else ""
        checks.append(Check("registered scans", "%d / %d (%.2f %%)"
                            % (total_reg, total_in, reg_pct),
                            ">= %.0f %%" % REGISTERED_PASS_PCT, res,
                            missing_note))

    if drop_total == 0:
        res = PASS
    elif drop_cloud > 0 or (received > 0 and
                            100.0 * drop_total / received > 1.0):
        res = FAIL
    else:
        res = WARN
    checks.append(Check("queue drops (cloud/imu/odom/input)",
                        "%d (%d/%d/%d/%d)" % (drop_total, drop_cloud, drop_imu,
                                             drop_odom, drop_input),
                        "0", res))
    checks.append(Check("late rows (imu/odom)",
                        "%d/%d" % (_int(recorder.get("late_imu")),
                                   _int(recorder.get("late_odom"))),
                        "0/0", PASS if total_late == 0 else WARN))

    imu_rate = _median_positive(imu_hz) if imu_hz else None
    checks.append(Check("IMU rate", _fmt_num(imu_rate, "%.1f Hz"),
                        "195-205 Hz",
                        _range_result(imu_rate, IMU_RATE_PASS, IMU_RATE_WARN)))
    if max_gap_imu is None:
        gap_res = FAIL if total_imu > 0 else FAIL
    elif max_gap_imu <= IMU_GAP_PASS_S:
        gap_res = PASS
    elif max_gap_imu <= IMU_GAP_WARN_S:
        gap_res = WARN
    else:
        gap_res = FAIL
    checks.append(Check("IMU max gap",
                        _fmt_num(max_gap_imu, "%.4f s"),
                        "< %.2f s" % IMU_GAP_PASS_S, gap_res))
    lidar_rate = _median_positive(input_hz) if input_hz else None
    checks.append(Check("LiDAR input rate", _fmt_num(lidar_rate, "%.2f Hz"),
                        "9.5-10.5 Hz",
                        _range_result(lidar_rate, LIDAR_RATE_PASS,
                                      LIDAR_RATE_WARN)))
    cloud_rate = _median_positive(cloud_hz) if cloud_hz else None
    checks.append(Check("FAST-LIO2 output rate", _fmt_num(cloud_rate, "%.2f Hz"),
                        "9.5-10.5 Hz",
                        _range_result(cloud_rate, LIDAR_RATE_PASS,
                                      LIDAR_RATE_WARN)))
    odom_rate = _median_positive(odom_hz) if odom_hz else None
    checks.append(Check("odometry rate", _fmt_num(odom_rate, "%.2f Hz"),
                        "9.5-10.5 Hz",
                        _range_result(odom_rate, ODOM_RATE_PASS,
                                      ODOM_RATE_WARN)))

    if lag_max_pos is None:
        lag_res = WARN
        lag_val = "no valid sample"
    else:
        lag_val = "steady %.2f s, max %.2f s" % (
            sorted(lag_vals)[len(lag_vals) // 2], lag_max_pos)
        if lag_max_pos <= LAG_POS_PASS_S:
            lag_res = PASS
        elif lag_max_pos <= LAG_POS_WARN_S:
            lag_res = WARN
        else:
            lag_res = FAIL
    checks.append(Check("FAST-LIO2 lag (input - registered)",
                        lag_val, "max +%.1f s" % LAG_POS_PASS_S, lag_res,
                        "%d valid, %d invalid, %d reset(s)"
                        % (lag_samples_valid, lag_invalid + lag_incomp,
                           lag_resets)))
    if lag_resets > 0 or (lag_invalid + lag_incomp) > 0:
        checks.append(Check("lag continuity",
                            "%d reset(s), %d invalid"
                            % (lag_resets, lag_invalid + lag_incomp),
                            "0", WARN))

    if ev_buf == 0 and ev_loop == 0:
        ev_res = PASS if ev_skip <= 1 else WARN
    else:
        ev_res = WARN
    checks.append(Check("FAST-LIO2 events",
                        "skip=%d buf=%d loop=%d"
                        % (ev_skip, ev_buf, ev_loop),
                        "skip<=1, buf/loop=0", ev_res,
                        "skip_no_point=%d, buffer_drops=%d, loop_back=%d"
                        % (ev_skip, ev_buf, ev_loop)))

    if disk_end is None:
        dres = WARN
        dval = "n/a"
    else:
        dval = "end %.1f GB, min %.1f GB" % (disk_end, disk_min)
        if disk_min < min_free_gb:
            dres = FAIL
        elif disk_min < DISK_WARN_FACTOR * min_free_gb:
            dres = WARN
        else:
            dres = PASS
    checks.append(Check("free disk space", dval,
                        "min >= %.1f GB" % min_free_gb, dres))

    if temp_max is None:
        tres = INFO
    elif temp_max <= TEMP_PASS_C:
        tres = PASS
    else:
        tres = WARN
    checks.append(Check("peak CPU temperature", _fmt_num(temp_max, "%.1f C"),
                        "<= %.0f C" % TEMP_PASS_C, tres))
    checks.append(Check("peak / mean CPU use",
                        "%s / %s" % (_fmt_num(cpu_max, "%.0f%%"),
                                     _fmt_num(_mean(cpu_vals), "%.0f%%")),
                        "info only", INFO))
    checks.append(Check("peak memory use", _fmt_num(mem_max, "%.0f%%"),
                        "info only", INFO))

    # ---- build text ---------------------------------------------------------
    results = [c.result for c in checks]
    if FAIL in results:
        verdict = FAIL
    elif WARN in results:
        verdict = WARN
    else:
        verdict = PASS

    lines = []
    w = lines.append
    w("RECORDING FINAL REPORT")
    w("======================")
    w("session    : %s" % session_dir)
    w("host       : %s (%s, %s)" % (
        session.get("hostname", "unknown"),
        (session.get("platform", {}) or {}).get("profile", "unknown"),
        (session.get("platform", {}) or {}).get("arch", "unknown")))
    w("status     : %s" % status)
    w("result     : %s" % verdict)
    if duration is not None:
        w("duration   : %.1f s (%.1f min)" % (duration, duration / 60.0))
    started = (session.get("recording", {}) or {}).get("started_host_time")
    finished = recorder.get("finished_host_time")
    if started or finished:
        w("time       : %s -> %s" % (started or "?", finished or "?"))
    w("chunks     : %d of %d s, %d written, %d points"
      % (len(chunks), _int(recorder.get("chunk_seconds")),
         chunks_written, total_points))
    w("")
    w("CHECKS")
    w("------")
    fmt = "%-38s %-28s %-22s %s"
    w(fmt % ("CHECK", "VALUE", "TARGET", "RESULT"))
    w(fmt % ("-" * 38, "-" * 28, "-" * 22, "-" * 6))
    for c in checks:
        val = c.value if len(c.value) <= 28 else c.value[:25] + "..."
        w(fmt % (c.name, val, c.target, c.result))
        if c.note:
            w("    note: %s" % c.note)
    w("")
    w("DETAILS")
    w("-------")
    w("sensor input   : %s (%s)"
      % (slam.get("input_format", "unknown"),
         sensor.get("driver", "?")))
    w("FAST-LIO2      : %s (%s, %s)"
      % (slam.get("binary", "unknown"), slam.get("build_type", "?"),
         slam.get("message_package", "?")))
    w("workspace      : %s" % slam.get("workspace", "unknown"))
    w("extrinsics T/R : %s / %s"
      % (sensor.get("extrinsics_T_lidar_in_imu_m", "?"),
         sensor.get("extrinsics_R", "?")))
    w("git            : %s @ %s%s"
      % (git.get("branch", "?"), str(git.get("commit", "?"))[:12],
         " (dirty working tree)" if git.get("dirty") == "yes" else ""))
    w("power mode     : %s" % (session.get("power", {}) or {}).get("mode", "?"))
    w("units          : acc in g, gyro in rad/s, PCD x/y/z metres,"
      " frame camera_init")
    w("")
    w("PER CHUNK")
    w("---------")
    if chunks:
        w("%-6s %-9s %-10s %-12s %-5s %s"
          % ("chunk", "points", "reg/input", "imu/odom", "late", "status"))
        for c in chunks:
            pct = "%.1f%%" % (100.0 * c["registered_scans"] / c["input_scans"]) \
                if c["input_scans"] else "n/a"
            w("%-6d %-9d %d/%d %-5s %d/%d %-5s %s"
              % (c["chunk"], c["points"], c["registered_scans"],
                 c["input_scans"], pct, c["imu_samples"], c["odom_samples"],
                 c["late_imu"] + c["late_odom"], c["status"]))
    else:
        w("no chunks in index.csv")
    w("")
    w("HOW TO READ THIS REPORT")
    w("-----------------------")
    for line in GUIDE_LINES:
        w(("  " + line).rstrip())
    w("")
    return "\n".join(lines) + "\n"


GUIDE_LINES = [
    "Start from the top: status and result.",
    "  PASS = all automatic checks are clean. WARN = usable, but something is",
    "  not ideal. FAIL = the recording is not complete or not trustworthy.",
    "",
    "1. recording status must be 'complete' and 'recorder errors' must be 0.",
    "   Anything else means the recorder stopped before it finalized the files.",
    "2. chunks on disk must equal chunks written, and 'PCD header vs body size'",
    "   must match for every chunk. A PCD file with a header POINTS value that",
    "   does not match its size cannot be loaded correctly.",
    "3. input scans (/livox/lidar) is how many LiDAR frames the sensor (or bag)",
    "   delivered. registered scans is how many FAST-LIO2 processed and wrote",
    "   into the PCD. registered scans >= 99% of input is healthy. Below 95%",
    "   means FAST-LIO2 could not keep up (slow CPU, low power mode) or scans",
    "   were skipped. A value a bit over 100% (e.g. 100.3%) is normal: the",
    "   registered scan is stamped at scan end and the input at scan start.",
    "4. queue drops must be 0. A drop means a message was thrown away before it",
    "   reached the disk. Small IMU/odom drops are a warning, cloud drops are",
    "   lost scans.",
    "5. IMU rate should be about 200 Hz and the max gap under 0.05 s. A bigger",
    "   gap means missing motion data; FAST-LIO2 uses the IMU to remove motion",
    "   distortion. The mean acceleration norm should be about 1 g.",
    "6. LiDAR input rate, FAST-LIO2 output rate and odometry rate should all be",
    "   about 10 Hz (9.5-10.5). Steady 10 Hz means no frames are lost.",
    "7. FAST-LIO2 lag = newest LiDAR input stamp minus newest registered scan",
    "   stamp, in the sensor clock. A small negative value (-0.1 s) is normal:",
    "   the registered scan is stamped at the end of the scan. A large positive",
    "   value means FAST-LIO2 is falling behind the input (backlog).",
    "8. FAST-LIO2 events: one skip_no_point at startup is normal. buffer_drops",
    "   or many skip_no_point events mean scans were lost inside FAST-LIO2.",
    "9. free disk space must stay above the watchdog value; otherwise the run",
    "   stops to protect the files already written.",
    "10. peak CPU temperature / CPU use / memory are for information. A very",
    "   hot Nano can throttle and drop frames.",
    "",
    "Other files in the session folder:",
    "  index.csv     one row per chunk (points, scans, rows, status).",
    "  health.csv    one line per second: CPU, memory, temperature, disk, queue",
    "                sizes, drops, topic rates, FAST-LIO2 lag.",
    "  session.json  machine, build, config, formats, units, totals.",
    "  recording.log human-readable log of the same run.",
    "  chunk_NNNN.pcd        registered point cloud (x y z intensity).",
    "  chunk_NNNN_imu.csv    acceleration in g and angular rate in rad/s.",
    "  chunk_NNNN_odom.csv   FAST-LIO2 pose.",
]


def main(argv):
    write = False
    args = []
    for a in argv[1:]:
        if a == "--write":
            write = True
        else:
            args.append(a)
    if not args:
        sys.stderr.write("usage: record_report.py <session-dir> [--write]\n")
        return 2
    session_dir = args[0]
    text = build_report(session_dir)
    if write:
        path = os.path.join(session_dir, "final_report.txt")
        tmp = path + ".tmp"
        try:
            with open(tmp, "w") as fh:
                fh.write(text)
            os.rename(tmp, path)
        except IOError as exc:
            sys.stderr.write("record_report: cannot write %s: %s\n"
                             % (path, exc))
            return 1
    sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
