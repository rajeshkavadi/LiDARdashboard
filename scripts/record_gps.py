#!/usr/bin/env python3
"""Record GPS for one standalone recording session, as two whole-session files.

Writes into --session-dir:
  gps_raw.nmea  every raw NMEA sentence gpsd publishes, unmodified (line per sentence)
  gps.csv       one row per GGA fix with UTC/host time, position, altitude,
                geoid separation, quality, 2D/3D mode, satellites used,
                HDOP/VDOP, gpsd error estimates and the locked SBAS satellite

gpsd is read on localhost:2947 using the same ?WATCH request as
tools/sbaswatch.py (JSON + NMEA).  No third-party modules; Python 3.6+.
If gpsd is unavailable the logger keeps retrying and logs why, so it never
stops the LiDAR recording.  SIGINT/SIGTERM flush and close both files.
"""

from __future__ import print_function

import argparse
import calendar
import csv
import json
import os
import signal
import socket
import sys
import time

# SBAS PRN -> system (same table as tools/sbaswatch.py)
SBAS_NAMES = {
    127: "GAGAN", 128: "GAGAN", 132: "GAGAN",
    129: "MSAS", 137: "MSAS",
    120: "EGNOS", 123: "EGNOS", 124: "EGNOS", 126: "EGNOS", 136: "EGNOS",
    131: "WAAS", 133: "WAAS", 135: "WAAS", 138: "WAAS",
    125: "SDCM", 140: "SDCM", 141: "SDCM",
}

CSV_COLUMNS = [
    "host_receive_s",
    "gps_utc_time",
    "gps_utc_s",
    "latitude_deg",
    "longitude_deg",
    "altitude_msl_m",
    "geoid_separation_m",
    "fix_quality",
    "fix_mode",
    "satellites_used",
    "hdop",
    "vdop",
    "epx_m",
    "epy_m",
    "epv_m",
    "ept_s",
    "sbas_prn",
    "sbas_system",
    "sbas_snr_dbhz",
    "sbas_used",
]

FIX_MODE = {1: "", 2: "2D", 3: "3D"}


def log(msg):
    sys.stdout.write("[gps] %s\n" % msg)
    sys.stdout.flush()


def _clean(value):
    if value is None:
        return ""
    return str(value).strip()


def _num(value):
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return v


def _fmt(value, fmt):
    v = _num(value)
    if v is None:
        return ""
    return fmt % v


def nmea_lat_lon(value, hemi):
    """ddmm.mmmm + N/S (or dddmm.mmmm + E/W) -> decimal degrees, or None."""
    if not value or not hemi:
        return None
    if "." in value:
        ip, fp = value.split(".", 1)
        frac = "." + fp
    else:
        ip, frac = value, ""
    if len(ip) < 3:
        return None
    deg = int(ip[:-2])
    minutes = float(ip[-2:] + frac)
    out = deg + minutes / 60.0
    if hemi.upper() in ("S", "W"):
        out = -out
    return out


def parse_utc_iso(time_field, date_tuple):
    """NMEA hhmmss(.ss) + (Y, M, D) -> (iso8601 string, epoch seconds)."""
    t = _num(time_field)
    if t is None or date_tuple is None:
        return "", ""
    time_str = _clean(time_field)
    whole = int(float(time_str))
    frac = float(time_str) - whole
    hh = whole // 10000
    mm = (whole % 10000) // 100
    ss = whole % 100
    if not (0 <= hh <= 23 and 0 <= mm <= 59 and 0 <= ss <= 60):
        return "", ""
    year, month, day = date_tuple
    try:
        epoch = calendar.timegm((year, month, day, hh, mm, ss, 0, 0, 0)) + frac
    except Exception:
        return "", ""
    ss_part = ss + frac
    iso = "%04d-%02d-%02dT%02d:%02d:%06.3fZ" % (
        year, month, day, hh, mm, ss_part)
    return iso, "%.3f" % epoch


def parse_date_ddmmyy(value):
    value = _clean(value)
    if len(value) != 6 or not value.isdigit():
        return None
    day = int(value[0:2])
    month = int(value[2:4])
    year = 2000 + int(value[4:6])
    if not (1 <= month <= 12 and 1 <= day <= 31):
        return None
    return (year, month, day)


class GpsRecorder(object):
    def __init__(self, session_dir, host="localhost", port=2947):
        self.raw_path = os.path.join(session_dir, "gps_raw.nmea")
        self.csv_path = os.path.join(session_dir, "gps.csv")
        self.host = host
        self.port = port
        self.stop = False
        self.raw = None
        self.csv = None
        self.writer = None
        self.date = None
        self.latest_sky = None
        self.latest_sky_host = None
        self.latest_tpv = None
        self.latest_tpv_host = None
        self.latest_gsa = None
        self.pending = None
        self.raw_lines = 0
        self.fix_rows = 0
        self.gga_seen = 0
        self.reconnects = 0
        self.last_error = None

    def open_files(self):
        self.raw = open(self.raw_path, "w", encoding="ascii", errors="replace",
                        buffering=1)
        self.csv = open(self.csv_path, "w", newline="")
        self.writer = csv.writer(self.csv)
        self.writer.writerow(CSV_COLUMNS)
        self.csv.flush()

    def close_files(self):
        self.flush_pending()
        for fh in (self.csv, self.raw):
            try:
                if fh is not None:
                    fh.flush()
                    fh.close()
            except Exception:
                pass
        self.raw = self.csv = None

    def request_stop(self, *_args):
        self.stop = True

    def sbas_info(self):
        """Strongest SBAS satellite with signal (PRN >= 120, ss > 0)."""
        sky = self.latest_sky or {}
        best = None
        for sat in sky.get("satellites") or []:
            try:
                prn = int(sat.get("PRN", 0))
                ss = _num(sat.get("ss"))
            except (TypeError, ValueError):
                continue
            if prn < 120 or ss is None or ss <= 0:
                continue
            if best is None or ss > best[1]:
                best = (prn, ss, bool(sat.get("used")))
        if best is None:
            return "", "", "", ""
        prn, ss, used = best
        return (str(prn), SBAS_NAMES.get(prn, "other"),
                "%.0f" % ss, "yes" if used else "no")

    def build_row(self, fix, tpv):
        iso, epoch = parse_utc_iso(fix["time"], fix["date"])
        # gpsd error estimates: only use TPV close in host time to this GGA.
        epx = epy = epv = ept = ""
        if tpv is not None and self.latest_tpv_host is not None \
                and abs(self.latest_tpv_host - fix["host"]) <= 5.0:
            epx = _fmt(tpv.get("epx"), "%g")
            epy = _fmt(tpv.get("epy"), "%g")
            epv = _fmt(tpv.get("epv"), "%g")
            ept = _fmt(tpv.get("ept"), "%g")
        gsa = self.latest_gsa or {}
        gsa_fix = gsa.get("fix")
        mode = FIX_MODE.get(gsa_fix, "")
        if not mode and tpv is not None:
            try:
                mode = FIX_MODE.get(int(tpv.get("mode", 0)), "")
            except (TypeError, ValueError):
                mode = ""
        hdop = fix.get("hdop") or ""
        if not hdop:
            hdop = _clean(gsa.get("hdop"))
        vdop = _clean(gsa.get("vdop"))
        if not vdop and self.latest_sky:
            vdop = _fmt(self.latest_sky.get("vdop"), "%g")
        lat = fix.get("lat")
        lon = fix.get("lon")
        sbas_prn, sbas_sys, sbas_snr, sbas_used = self.sbas_info()
        return {
            "host_receive_s": "%.3f" % fix["host"],
            "gps_utc_time": iso,
            "gps_utc_s": epoch,
            "latitude_deg": "" if lat is None else "%.7f" % lat,
            "longitude_deg": "" if lon is None else "%.7f" % lon,
            "altitude_msl_m": _fmt(fix.get("alt"), "%.3f"),
            "geoid_separation_m": _fmt(fix.get("geoid"), "%.3f"),
            "fix_quality": fix.get("quality", ""),
            "fix_mode": mode,
            "satellites_used": fix.get("numsv", ""),
            "hdop": hdop,
            "vdop": vdop,
            "epx_m": epx,
            "epy_m": epy,
            "epv_m": epv,
            "ept_s": ept,
            "sbas_prn": sbas_prn,
            "sbas_system": sbas_sys,
            "sbas_snr_dbhz": sbas_snr,
            "sbas_used": sbas_used,
        }

    def emit_fix(self, fix, tpv):
        if self.writer is None:
            return
        row = self.build_row(fix, tpv)
        self.writer.writerow([row[c] for c in CSV_COLUMNS])
        self.csv.flush()
        self.fix_rows += 1

    def flush_pending(self):
        if self.pending is not None:
            fix = self.pending
            self.pending = None
            self.emit_fix(fix, self.latest_tpv)

    def handle_nmea(self, line):
        # Archival copy: write the sentence verbatim.
        if self.raw is not None:
            self.raw.write(line + "\n")
            self.raw_lines += 1
        if not line.startswith("$"):
            return
        body = line[1:]
        if "*" in body:
            body = body.split("*", 1)[0]
        p = body.split(",")
        if len(p) < 2:
            return
        kind = p[0][-3:]
        if kind == "RMC":
            # $GPRMC,time,status,lat,N,lon,E,speed,track,date,...
            if len(p) > 9:
                d = parse_date_ddmmyy(p[9])
                if d:
                    self.date = d
        elif kind == "ZDA":
            # $GPZDA,time,day,month,year,...
            if len(p) > 4:
                try:
                    day, month, year = int(p[2]), int(p[3]), int(p[4])
                    if 1 <= month <= 12 and 1 <= day <= 31:
                        self.date = (year, month, day)
                except ValueError:
                    pass
        elif kind == "GSA":
            # $GPGSA,A,3,prn...,pdop,hdop,vdop
            if len(p) >= 18:
                try:
                    fix = int(p[2])
                except ValueError:
                    fix = 0
                self.latest_gsa = {
                    "fix": fix,
                    "pdop": _clean(p[15]),
                    "hdop": _clean(p[16]),
                    "vdop": _clean(p[17]),
                }
        elif kind == "GGA":
            self.gga_seen += 1
            # A new GGA means the previous fix never saw a TPV; flush it now
            # using the latest TPV (or blanks when gpsd sent no TPV).
            self.flush_pending()
            now = time.time()
            quality = _clean(p[6]) if len(p) > 6 else ""
            numsv = _clean(p[7]) if len(p) > 7 else ""
            hdop = _clean(p[8]) if len(p) > 8 else ""
            alt = _clean(p[9]) if len(p) > 9 else ""
            geoid = _clean(p[11]) if len(p) > 11 else ""
            fix = {
                "host": now,
                "time": p[1] if len(p) > 1 else "",
                "date": self.date,
                "lat": nmea_lat_lon(p[2], p[3]) if len(p) > 3 else None,
                "lon": nmea_lat_lon(p[4], p[5]) if len(p) > 5 else None,
                "quality": quality,
                "numsv": numsv,
                "hdop": hdop,
                "alt": alt,
                "geoid": geoid,
            }
            # Hold the row until the matching gpsd TPV arrives (gpsd emits
            # the NMEA sentences, then TPV, for each cycle).  If gpsd stops
            # sending TPV, the next GGA or shutdown flushes it with whatever
            # TPV is available.
            self.pending = fix

    def handle_json(self, obj):
        cls = obj.get("class")
        if cls == "SKY" and "satellites" in obj:
            self.latest_sky = obj
            self.latest_sky_host = time.time()
        elif cls == "TPV":
            now = time.time()
            self.latest_tpv = obj
            self.latest_tpv_host = now
            if self.pending is not None:
                fix = self.pending
                self.pending = None
                self.emit_fix(fix, obj)
        elif cls == "NMEA" and obj.get("nmea"):
            self.handle_nmea(_clean(obj.get("nmea")))
        elif cls == "ERROR":
            log("gpsd error: %s" % _clean(obj.get("message")))

    def connect(self):
        sock = socket.create_connection((self.host, self.port), timeout=5.0)
        sock.sendall(b'?WATCH={"enable":true,"json":true,"nmea":true};\n')
        sock.settimeout(1.0)
        return sock

    def run(self):
        self.open_files()
        log("recording to %s and %s (gpsd %s:%d)" % (
            self.raw_path, self.csv_path, self.host, self.port))
        sock = None
        buf = b""
        while not self.stop:
            try:
                if sock is None:
                    sock = self.connect()
                    buf = b""
                    log("connected to gpsd %s:%d" % (self.host, self.port))
                # Read with recv() and keep our own line buffer: a
                # makefile().readline() stream can become unusable after a
                # socket.timeout, which caused spurious reconnect storms.
                chunk = sock.recv(65536)
                if not chunk:
                    raise OSError("gpsd closed the connection")
                buf += chunk
                while b"\n" in buf and not self.stop:
                    raw_line, buf = buf.split(b"\n", 1)
                    line = raw_line.decode("ascii", "replace").strip()
                    if not line:
                        continue
                    if line.startswith("{"):
                        try:
                            obj = json.loads(line)
                        except ValueError:
                            continue
                        if isinstance(obj, dict):
                            self.handle_json(obj)
                    elif line.startswith("$") or line.startswith("!"):
                        self.handle_nmea(line)
            except socket.timeout:
                continue
            except (OSError, IOError, ValueError) as exc:
                err = str(exc)
                if err != self.last_error:
                    log("gpsd unavailable (%s); retrying" % err)
                    self.last_error = err
                try:
                    if sock is not None:
                        sock.close()
                except Exception:
                    pass
                sock = None
                buf = b""
                self.reconnects += 1
                end = time.time() + 1.0
                while time.time() < end and not self.stop:
                    time.sleep(0.1)
        try:
            if sock is not None:
                sock.close()
        except Exception:
            pass
        self.close_files()
        log("stopped: %d fixes, %d GGA, %d raw NMEA sentences, %d reconnect(s)" % (
            self.fix_rows, self.gga_seen, self.raw_lines, self.reconnects))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--session-dir", required=True)
    ap.add_argument("--host", default=os.environ.get("GPSD_HOST", "localhost"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("GPSD_PORT", "2947")))
    args = ap.parse_args(argv)
    if not os.path.isdir(args.session_dir):
        sys.stderr.write("[gps] session dir not found: %s\n" % args.session_dir)
        return 2
    rec = GpsRecorder(args.session_dir, args.host, args.port)
    signal.signal(signal.SIGINT, rec.request_stop)
    signal.signal(signal.SIGTERM, rec.request_stop)
    rec.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
