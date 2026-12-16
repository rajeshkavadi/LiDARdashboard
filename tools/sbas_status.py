#!/usr/bin/env python3
"""Satellites, signal strength and SBAS status from a running gpsd.

No root and no device access needed: it talks to gpsd on 127.0.0.1:2947.
Signal strength is the C/N0 value the receiver reports ("ss" in gpsd, the SNR
field of NMEA GSV), in dB-Hz.

Usage:
    python3 tools/sbas_status.py            # single report, ~4 s
    python3 tools/sbas_status.py --seconds 15
    python3 tools/sbas_status.py --raw      # also print the NMEA/NMEA-raw lines
"""

import argparse
import json
import socket
import sys
import time

# SBAS PRN -> operator/satellite. Source: gps.gov L1 C/A PRN assignment table
# (Jan 2026 edition) + ISRO/AAI GAGAN documentation.
SBAS_PRN = {
    120: "EGNOS / ASECNA (20W-55E)",
    121: "EGNOS (Eutelsat 5WB, 5W)",
    122: "SPAN (Inmarsat 4F2, 143.5E)",
    123: "EGNOS (Astra 5B, 31.5E)",
    124: "SPAN (Inmarsat 4F1, 178E)",
    125: "SDCM (Luch-5B, 16W)",
    126: "EGNOS (Inmarsat 4F2, 63.9E)",
    127: "GAGAN (GSAT-8, 55E)",
    128: "GAGAN (GSAT-10, 83E)",
    129: "MSAS (QZS-6, 90.5E / MTSAT, 140E)",
    130: "BDSBAS (G1, 140E)",
    131: "WAAS (Eutelsat 117WB, 117W)",
    132: "GAGAN (GSAT-15, 93.5E)",
    133: "WAAS (SES-15, 129W)",
    134: "KASS (MEASAT-3D, 91.5E)",
    135: "WAAS (Galaxy 30, 125W)",
    136: "EGNOS (SES-5, 5E)",
    137: "MSAS (QZS-3, 127E)",
    138: "WAAS (Anik F1R, 107.3W)",
    139: "MSAS (QZS-7, 175W)",
}

GNSS_NAME = {
    None: "?", 0: "GPS", 1: "SBAS", 2: "Galileo", 3: "BeiDou",
    4: "IMES", 5: "QZSS", 6: "GLONASS", 7: "NavIC",
}


def sbas_name(prn):
    """Return the SBAS operator string for a PRN, or None if not an SBAS PRN."""
    if prn is None:
        return None
    if 120 <= prn <= 158:
        return SBAS_PRN.get(prn, "SBAS PRN %d" % prn)
    return None


def collect(seconds=4.0, want_raw=False):
    watch = '?WATCH={"enable":true,"json":true,"nmea":true%s};' % (
        ',"raw":1' if want_raw else "")
    sock = socket.create_connection(("127.0.0.1", 2947))
    sock.sendall((watch + "\n").encode())
    sock.sendall(b"?DEVICES;\n")
    time.sleep(2.0)          # let one or two navigation solutions arrive
    sock.sendall(b"?SKY;\n?TPV;\n")
    sock.settimeout(0.5)
    buf = b""
    end = time.time() + seconds
    while time.time() < end:
        try:
            chunk = sock.recv(65536)
            if not chunk:
                break
            buf += chunk
        except socket.timeout:
            continue
    sock.close()
    return buf.decode("utf-8", "replace")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=4.0)
    ap.add_argument("--raw", action="store_true")
    args = ap.parse_args()

    try:
        text = collect(args.seconds, args.raw)
    except OSError as exc:
        sys.exit("cannot reach gpsd on 127.0.0.1:2947: %s\n"
                 "is gpsd running? try: sudo systemctl restart gpsd" % exc)

    skies, tpvs, gga_quality, nmea_sbas, jsons = [], [], [], {}, 0
    for line in text.splitlines():
        line = line.strip()
        if line.startswith('{"class":"SKY"'):
            skies.append(json.loads(line))
        elif line.startswith('{"class":"TPV"'):
            tpvs.append(json.loads(line))
        elif line.startswith("$") and "GGA" in line:
            parts = line.split(",")
            if len(parts) > 6:
                gga_quality.append(parts[6])
        elif line.startswith("$") and "GSV" in line:
            nmea_sbas["gsv"] = nmea_sbas.get("gsv", 0) + 1

    if not skies:
        print("no SKY report from gpsd yet (no fix / still acquiring)")
        return

    sky = skies[-1]
    tpv = tpvs[-1] if tpvs else {}
    sats = sky.get("satellites") or []

    print("=" * 78)
    print("FIX / SOLUTION")
    print("=" * 78)
    if tpv:
        print("  mode      : %s  (0=no fix 1=no fix 2=2D 3=3D)" % tpv.get("mode"))
        print("  lat, lon  : %s, %s" % (tpv.get("lat"), tpv.get("lon")))
        print("  altitude  : %s m" % tpv.get("alt"))
        print("  eph/sep   : %s m / %s m" % (tpv.get("eph"), tpv.get("sep")))
    print("  hdop/vdop : %s / %s" % (sky.get("hdop"), sky.get("vdop")))
    print("  satellites: %d in view, %d used"
          % (len(sats), sum(1 for s in sats if s.get("used"))))

    print()
    print("=" * 78)
    print("SATELLITES  (ss = C/N0 signal strength, dB-Hz)")
    print("=" * 78)
    print("  %-4s %-8s %4s %4s %5s  %-5s %s"
          % ("PRN", "system", "el", "az", "snr", "used", "note"))
    print("  " + "-" * 74)
    sbas_seen = []
    for sat in sorted(sats, key=lambda s: (s.get("gnssid") or 0, s.get("PRN") or 0)):
        prn = sat.get("PRN")
        gnssid = sat.get("gnssid")
        note = ""
        name = sbas_name(prn)
        if name:
            note = "SBAS: " + name
            sbas_seen.append((prn, sat, name))
        elif gnssid == 1:
            note = "SBAS PRN %s" % prn
            sbas_seen.append((prn, sat, note))
        print("  %-4s %-8s %4s %4s %5s  %-5s %s"
              % (prn, GNSS_NAME.get(gnssid, str(gnssid)),
                 sat.get("el"), sat.get("az"), sat.get("ss"),
                 "yes" if sat.get("used") else "-", note))

    str_used = [s.get("ss") for s in sats if s.get("ss") is not None]
    if str_used:
        print("\n  signal strength: best %s dB-Hz, weakest %s dB-Hz, mean %.1f dB-Hz"
              % (max(str_used), min(str_used), sum(str_used) / len(str_used)))

    print()
    print("=" * 78)
    print("SBAS")
    print("=" * 78)
    if not sbas_seen:
        print("  no SBAS satellite tracked")
    for prn, sat, name in sbas_seen:
        print("  tracking PRN %s  (%s)  az %s  el %s  %s dB-Hz  ranging:%s"
              % (prn, name, sat.get("az"), sat.get("el"), sat.get("ss"),
                 "yes" if sat.get("used") else "no"))

    q = sorted(set(gga_quality))
    if q:
        print()
        print("  GGA fix quality: %s" % ",".join(q))
        if "2" in q:
            print("  -> 2 = DGPS/SBAS corrections ARE being applied")
        else:
            print("  -> 1 = autonomous fix, SBAS corrections NOT applied yet")
            print("     (tracking does not guarantee use: a wrong-region GEO,")
            print("      a `usage` setting, or an incomplete correction set will")
            print("      leave the fix at quality 1)")
    print()
    print("  Which SBAS *system* is authoritative only in UBX-NAV-SBAS")
    print("  (sys: 0=WAAS 1=EGNOS 2=MSAS 16=GPS). Reading it needs root:")
    print("      sudo python3 tools/sbas_status.py --ubx")


if __name__ == "__main__":
    if "--ubx" in sys.argv:
        print("UBX-NAV-SBAS requires device access (root/dialout).")
        print("Use u-center, or the raw poll in sbas.md section 9/7.")
        sys.exit(2)
    main()
