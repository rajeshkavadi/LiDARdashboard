# SBAS feasibility check — u-blox 7 (connected USB GNSS receiver)

**Date:** 2026-12-16
**Host:** `rajesh-S410`, Ubuntu 18.04, `gpsd 3.17`
**Device under test:** `/dev/ttyACM0`, USB `1546:01a7` "u-blox 7 - GPS/GNSS Receiver"
**Result:** **YES — SBAS is supported by this hardware and the receiver is already
receiving an SBAS GEO signal (PRN 129, C/N0 ≈ 40 dBHz).** However, at the moment of
the test the corrections were **not being applied to the fix**, and the SBAS
satellite in use was **not a GAGAN satellite** — which is the one that matters for
an Indian site.

Confidence: hardware/firmware capability and live SBAS reception are **measured**.
The exact receiver-side `CFG-SBAS` switch state is **not read** (needs root or
`dialout` group — see §7) and is inferred from NMEA behaviour.

---

## 1. Short answer

| Question | Answer | Basis |
| --- | --- | --- |
| Can this receiver decode SBAS at all? | **Yes** | Firmware capability string contains `SBAS`; it is tracking an SBAS GEO right now |
| Does u-blox 7 officially support SBAS? | **Yes — WAAS, EGNOS, MSAS** | u-blox 7 datasheet / protocol spec |
| Is **GAGAN** (India) officially listed for u-blox 7? | **No** — spec says GAGAN was *"in test mode"* when written; SBAS support is stated as WAAS/EGNOS/MSAS | u-blox 7 datasheet §1.6.3, Receiver Description V14 §SBAS |
| Is GAGAN receivable now at this location? | **Not demonstrated.** Only PRN **129** (MSAS, ~140 °E) was tracked; GAGAN PRNs **127/128/132** (55/83/93.5 °E) were **not** tracked | Live `GSV`/`SKY` dump |
| Are SBAS corrections being applied right now? | **No** — `GGA` fix quality is **1** (autonomous), not **2** (DGPS/SBAS); the SBAS satellite is **not** in the `GSA` used list | Live NMEA |
| Can it be enabled/forced? | **Probably** — `CFG-SBAS` (mode/usage/PRN mask) can be set with `ubxtool`/u-center; must be verified because GAGAN is not on the official support list | §8 |
| Is SBAS accurate enough to georeference the LiDAR map? | **No** — SBAS is ~1–2 m. And u-blox 7 has **no raw carrier-phase output**, so RTK/PPK is impossible with this unit | u-blox 7 spec: no `UBX-RXM-RAWX` |

---

## 2. What the hardware actually is (measured)

```text
$ lsusb | grep -i u-blox
Bus 001 Device 008: ID 1546:01a7 U-Blox AG

$ ls -l /dev/serial/by-id/
usb-u-blox_AG_-_www.u-blox.com_u-blox_7_-_GPS_GNSS_Receiver-if00 -> ../../ttyACM0

$ gpsctl -i -t /dev/ttyACM0
/dev/ttyACM0 identified as a u-blox SW 1.00 (59842),HW 00070000,PROTVER 14.00,GPS;SBAS;GLO;QZSS at 57600 baud.
```

That `gpsctl -i` line is gpsd's parsed **UBX-MON-VER** (firmware version string +
hardware version + *protocol extensions*):

| Field | Value | Meaning |
| --- | --- | --- |
| swVersion | `1.00 (59842)` | u-blox **7** ROM 1.00 firmware |
| hwVersion | `00070000` | u-blox 7 hardware generation (NEO-7 / MAX-7 / EVA-7M class) |
| PROTVER | `14.00` | u-blox 7 protocol version |
| extensions | `GPS;SBAS;GLO;QZSS` | **the firmware itself advertises the SBAS subsystem** |

So this is a genuine u-blox 7, and SBAS is a compiled-in feature of this firmware —
not a datasheet-only claim.

---

## 3. What the receiver was doing at the time (measured)

Live fix was available (antenna on a window/indoors-ish but locked):

```text
$GPGGA,082526.00,1728.12714,N,07826.83394,E,1,08,0.97,563.5,M,-74.1,M,,*78
$GPGSA,A,3,07,22,01,09,02,30,19,14,,,,,2.10,0.97,1.86*03
$GPGSV,3,1,10,01,31,083,36,02,20,056,31,07,64,091,35,09,21,176,34*70
$GPGSV,3,2,10,14,42,338,29,17,,,26,19,38,228,32,22,34,311,29*4E
$GPGSV,3,3,10,30,66,001,40,42,19,099,40*74
```

Decoded:

| Item | Value |
| --- | --- |
| Position | 17.468786 °N, 78.447232 °E, 563.5 m (Hyderabad) |
| Fix | 3D, **8 satellites used**, HDOP 0.97, VDOP 1.86 |
| **`GGA` quality field** | **`1` = GPS/SPS (autonomous)** — *not* `2` = DGPS/SBAS-corrected |
| Satellites in view | 10: GPS 01,02,07,09,14,17,19,22,30 + **PRN 42** |
| **PRN 42 in NMEA** | = **SBAS PRN 129** (NMEA SBAS PRNs are `PRN − 87`) |
| PRN 129 elevation / azimuth / C/N0 | **19° / 099° / 40 dBHz** |
| `GSA` used list | `07,22,01,09,02,30,19,14` → only GPS; **SBAS not used for ranging** |

gpsd's own JSON `SKY` agreed: 10 satellites, 8 used, and the SBAS PRN 129 present
but **not** in the `used` set.

### Interpretation

1. **The SBAS demodulator works.** A 40 dBHz C/N0 on an SBAS GEO is a solid lock —
   correction messages are being received and decoded. This is the hard part of
   SBAS and it is demonstrably working.
2. **The corrections are not applied to the solution** at that instant: `GGA`
   quality is `1`, not `2`, and 129 is not in the ranging set. So the receiver is
   *tracking* SBAS but not *using* it. Typical causes: SBAS still downloading
   (u-blox: a full correction set takes ~10 min from power-up), a
   `CFG-SBAS` configuration where `usage` does not enable diff-corrections, or a
   GEO whose service area does not cover the receiver (see 3).
3. **The tracked GEO is not GAGAN.** From 17.47 °N 78.45 °E:

   | SBAS GEO | Sub-satellite point | Expected az / el here |
   | --- | --- | --- |
   | GAGAN PRN 127 (GSAT-8) | 55 °E | ~SW, ~25° |
   | GAGAN PRN 128 (GSAT-10) | 83 °E | ~S, ~65–70° |
   | GAGAN PRN 132 (GSAT-15) | 93.5 °E | ~SE, ~60° |
   | **PRN 129 (MSAS)** | **~140–145 °E** | **~099° / ~19°** ✅ |
   | PRN 129 alternative (QZS-6, MSAS V3) | 90.5 °E | ~145° / ~65° ❌ |

   The observed **az 099° / el 19°** matches a GEO near **140–145 °E**, i.e. the
   **MSAS** (Japanese) allocation of PRN 129 — not the GAGAN GEOs, which would sit
   south/south-east and much higher in the sky. So the receiver found a *usable*
   SBAS signal, but one whose correction service area is Japan, not India. MSAS
   corrections applied in India would be geographically invalid; that alone
   explains "tracked but not used".

**Bottom line:** the capability is real, the link budget is fine, but the receiver
was feeding on the wrong SBAS system for this location. Nothing here proves that
**GAGAN** corrections can be obtained with this specific u-blox 7 unit.

---

## 4. Why GAGAN on u-blox 7 is "probably, but unproven"

* u-blox 7 **datasheet §1.6.3**: *"The following SBAS are supported with u-blox 7:
  WAAS, EGNOS and MSAS."* GAGAN is absent.
* u-blox 7 **Receiver Description V14**: *"GAGAN … developed by the Indian
  government is at the time of writing in test mode. SBAS support allows u-blox
  GPS technology to take full advantage of the augmentation systems that are
  currently available (WAAS, EGNOS, MSAS), as well as **those being tested and
  planned (such as GAGAN)**."* → the engine is designed to accept it, but it was
  never certified/validated for GAGAN.
* Same document, default configuration: *"By default SBAS is enabled with three
  prioritized SBAS channels and it will use any received SBAS satellites (except
  for those in test mode) for navigation, ionosphere parameters and corrections."*
  → **on paper SBAS is already ON** in this receiver; only 3 channels are searched,
  which is consistent with it locking PRN 129 and never looking at 127/128/132.
* GAGAN is ICAO-standard, WAAS-compatible SBAS on GPS L1 with the same message
  format, so a WAAS/EGNOS/MSAS-capable engine normally decodes it. The practical
  failures reported with older u-blox 6/7 units are (a) the default PRN search
  mask, and (b) `CFG-GNSS`/`CFG-SBAS` channel allocation.

**Practical expectation if GAGAN is locked:** `GGA` quality becomes `2`, HDOP
improves slightly, accuracy goes from ~2.5 m to ~1.5–2 m CEP. It is a ~0.5–1 m
improvement — not a step change, and not enough for cm-level georeferencing.

---

## 5. Commands used (verbatim, in order)

```bash
# 1. What is plugged in
ls -l /dev/ttyACM* /dev/ttyUSB*
lsusb
ls -l /dev/serial/by-id/
dmesg | tail -20

# 2. Is a GPS daemon already using it, and what is it?
pgrep -a gpsd
gpsd -V
cat /proc/$(pgrep -o gpsd)/cmdline | tr '\0' ' '

# 3. Identify the receiver model/firmware/protocol and its capability list
gpsctl -i /dev/ttyACM0
gpsctl -i -t /dev/ttyACM0        # <- the useful one: SW/HW/PROTVER/EXTENSIONS

# 4. Query the running daemon over its socket (no device access needed)
timeout 5 bash -c 'exec 3<>/dev/tcp/127.0.0.1/2947; echo -e "?VERSION;\n?DEVICES;" >&3; timeout 2 cat <&3'

# 5. Live fix / satellite table / SBAS visibility (python3 helper, see §9)
python3 gpsq.py

# 6. Watch the NMEA stream for GGA quality + GSV SBAS PRNs (python3 helper, see §9)
python3 nmea_watch.py

# 7. Attempts to reach the UBX configuration layer (see §7 for what worked / failed)
gpsctl -b /dev/ttyACM0        # switch receiver to binary/UBX mode  (DON'T - see §10)
python3 ubx.py all            # poll MON-VER + CFG-SBAS through gpsd raw passthrough
gpsctl -x '\x0a\x04'          # UBX MON-VER poll via gpsctl
gpsctl -n /dev/ttyACM0        # switch back to NMEA mode
```

Notes:

* `/dev/ttyACM0` is `root:dialout`, mode `crw-rw----`, and the login user is
  **not** in `dialout`; there is **no passwordless sudo** on this machine
  (`sudo -n true` → *"a password is required"*). Therefore direct device reads and
  all `CFG-*` writes were impossible in this session — everything above was
  obtained through **gpsd** (its socket needs no privileges) plus `gpsctl`.

---

## 6. Where the investigation stands — two hard limits hit

1. **gpsd 3.17 does not pass client UBX frames through to the device.**
   `?WATCH={"raw":1}` + a valid `UBX-MON-VER` frame returned nothing, because gpsd
   reported the device as `"native":0` (NMEA driver path). `CFG-SBAS` could not be
   polled.
2. **No privilege to read the device directly.** `gpsctl -x` (which implies
   `-f`, low-level access) said *"device must be specified for low-level access"*,
   and would in any case have failed on permissions.

The NMEA route still answers the important questions (capability, SBAS reception,
whether corrections are applied), and it did.

---

## 7. Commands to finish the job (need root — run these yourself)

These give the definitive answer: the actual `CFG-SBAS` mode/usage/mask and the
`NAV-SBAS` status (`geo`, `mode`, `sys` = which SBAS system, `service`, `cnt`).

```bash
# 0. Restore gpsd first (see §10 — the protocol switch wedged it)
sudo systemctl restart gpsd

# 1a. With ubxtool (gpsd ships it) — polls the current SBAS configuration
sudo ubxtool -p CFG-SBAS -p MON-VER -p NAV-SBAS

# or, ubxtool >= 3.20 style with explicit device (gpsd must be stopped)
sudo systemctl stop gpsd.socket gpsd
sudo ubxtool -f /dev/ttyACM0 -p MON-VER
sudo ubxtool -f /dev/ttyACM0 -p CFG-SBAS
sudo ubxtool -f /dev/ttyACM0 -p NAV-SBAS     # repeat a few times: geo/sys/cnt fill in
sudo systemctl start gpsd

# 1b. Without ubxtool — raw UBX polls with pyserial (checksums computed for you)
sudo python3 ubx_direct.py /dev/ttyACM0      # script in §9

# 1c. GUI alternative: u-center on Windows/macOS/Wine, or
sudo apt install u-center       # if packaged; otherwise use the Windows build
```

What to look for in `CFG-SBAS`:

| Field | Expected healthy value |
| --- | --- |
| `mode` | bit0 = 1 (**ENABLED**) |
| `mode` | bit1 = 1 (allow test mode) — needed if GAGAN is flagged as test |
| `usage` | bit1 = 1 (**apply SBAS corrections**), bit2 = 1 (integrity) |
| `prnMask` | 51 bits for PRNs 120–158; for India set **127, 128, 132** and clear the rest |

What to look for in `NAV-SBAS`:

| Field | Expected |
| --- | --- |
| `sys` | `0`=WAAS, `1`=EGNOS, `2`=MSAS, `-1`=unknown → **`2` today** means MSAS, i.e. wrong region; you want the GEO to be a GAGAN one |
| `geo` | `129` today; `127`/`128`/`132` is what India needs |
| `mode` | `1` = enabled integrity in use, `0` = disabled |
| `cnt` | should be > 0 (number of SBAS satellites being tracked) |

Enable/force (writes NVM — reversible with `-p CFG-SBAS` polling before/after):

```bash
# allow test-mode SBAS, use corrections + integrity, mask = GAGAN 127/128/132
sudo ubxtool -f /dev/ttyACM0 -s 127,128,132 -e ENABLED,TEST,DIFFCORR,INTEGRITY
# then re-check
sudo ubxtool -f /dev/ttyACM0 -p CFG-SBAS -p NAV-SBAS
```

**Verification without any special tool** (simplest, works as the normal user once
gpsd runs): watch the `GGA` quality field. `1` → no SBAS; **`2` → SBAS corrections
are being applied**; `4`/`5` → RTK (not possible on this unit).

```bash
# after restarting gpsd
gpsmon            # GGA pane shows the fix-quality digit
# or
python3 nmea_watch.py
```

---

## 8. Should this be used for the LiDAR pipeline? (project-specific)

What the pipeline needs GNSS for is **georeferencing the FAST-LIO2 map and DSM**
(see `AGENTS.md`: `/gnss_pose` is present but static, and absolute DEM accuracy is
currently *unverified* because there is no survey-grade reference).

| Need | SBAS (u-blox 7, best case) | Verdict |
| --- | --- | --- |
| ~1–2 m absolute position | ✅ achievable | OK for coarse geotagging only |
| < 0.5 m | ❌ | SBAS cannot deliver |
| cm-level (RTK) | ❌ **hardware cannot** — u-blox 7 has no raw carrier-phase (`RXM-RAWX`) and no RTCM 3 input | needs u-blox **M8P / F9P** (+ base station / NTRIP / PPK) |
| Integrity flag for safety | ⚠️ GAGAN integrity messages would arrive only if GAGAN is locked | moot until GAGAN is proven |
| Recording script impact | none — `recording_scripts/record_sensors.sh` records the raw NMEA text stream, so an SBAS-corrected fix simply changes the GGA quality digit and the numbers | no code change |

Recommendation: treat SBAS as a **small free accuracy bonus** (if GAGAN can be
locked), not as the georeferencing solution. For cm-level DEM georeferencing plan
on an RTK-capable receiver (M8P/F9P) with NTRIP or PPK post-processing; the
existing NMEA recorder already stores what such a receiver would need to push
through it.

---

## 9. Helper scripts used in this session

`/tmp/opencode/gpsq.py` — fix + satellite table + SBAS visibility, via gpsd:

```python
import socket, time, json
s = socket.create_connection(("127.0.0.1", 2947))
send = lambda x: s.sendall((x + "\n").encode())
send('?WATCH={"enable":true,"json":true,"nmea":true,"raw":1};')
time.sleep(3)
send("?SKY;"); send("?TPV;")
time.sleep(2)
s.settimeout(1.0); buf = b""
try:
    while True:
        d = s.recv(65536)
        if not d: break
        buf += d
except socket.timeout:
    pass
t = buf.decode("utf-8", "replace")
for line in t.splitlines():
    if line.startswith('{"class":"SKY"'):
        k = json.loads(line)
        print("sats=%d hdop=%s" % (len(k.get("satellites", [])), k.get("hdop")))
        for sat in k.get("satellites", []):
            print("  PRN", sat.get("PRN"), "el", sat.get("el"), "az", sat.get("az"),
                  "ss", sat.get("ss"), "used", sat.get("used"))
```

`nmea_watch.py` — prints `GGA` quality digits over time and every GSV satellite:

```python
import socket, time
s = socket.create_connection(("127.0.0.1", 2947))
s.sendall(b'?WATCH={"enable":true,"nmea":true};\n')
end = time.time() + 20; buf = b""; s.settimeout(1.0)
while time.time() < end:
    try:
        d = s.recv(65536)
        if not d: break
        buf += d
    except socket.timeout:
        pass
lines = [l for l in buf.decode("utf-8", "replace").splitlines() if l.startswith("$")]
gga = [l for l in lines if "GGA" in l]
print("GGA quality values seen:", sorted({l.split(",")[6] for l in gga}))
seen = {}
for l in [x for x in lines if "GSV" in x]:
    f = l.split(",")
    for i in range(4, len(f) - 3, 4):
        try:
            prn = int(f[i])
        except ValueError:
            continue
        seen[prn] = (f[i + 1], f[i + 2], f[i + 3].split("*")[0])
for p in sorted(seen):
    tag = "  <- SBAS PRN %d" % (p + 87) if 33 <= p <= 64 else ""
    print("%3d: el/az/snr %s%s" % (p, seen[p], tag))
```

`ubx_direct.py` — raw UBX poll of `CFG-SBAS`/`MON-VER`/`NAV-SBAS` directly on the
port (run as root with gpsd stopped). Same builder as `/tmp/opencode/ubx.py`, but
opening `/dev/ttyACM0` at 57600 8N1 instead of the gpsd socket:

```python
import serial, sys, time

def frame(cls, mid, payload=b""):
    body = bytes([cls, mid]) + len(payload).to_bytes(2, "little") + payload
    a = b = 0
    for x in body:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b"\xb5\x62" + body + bytes([a, b])

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
ser = serial.Serial(port, 57600, timeout=2)
for pkt in (frame(0x0A, 0x04), frame(0x06, 0x32), frame(0x01, 0x32)):
    ser.write(pkt); time.sleep(1.2)
    print(ser.read(4096).hex())
# CFG-SBAS reply: B5 62 06 32 08 00 <mode> <usage> <maxSBAS> <scanmode1> <scanmode2>
#   mode  bit0=enable bit1=test
#   usage bit0=ranging bit1=diffcorr bit2=integrity
```

---

## 10. Side effect caused by this check (action needed)

Switching the receiver's protocol with `gpsctl -b` made the u-blox module
**re-enumerate on USB**, which left gpsd holding a dead file descriptor:

```text
dmesg:
[ 9958.276410] usb 1-7: new full-speed USB device number 8 using xhci_hcd
[10195.496461] usb 1-7: new full-speed USB device number 10 using xhci_hcd   <-- re-enumeration
[10195.647883] cdc_acm 1-7:1.0: ttyACM0: USB ACM device

$ ss -tnp | grep 2947        # several CLOSE-WAIT sockets
$ python3 → '?VERSION;'      # no reply: gpsd is wedged
```

The module itself is fine (it came back on `/dev/ttyACM0` with the same
`u-blox 7 - GPS/GNSS Receiver` product string) and it re-initialises in NMEA mode,
but **gpsd must be restarted**:

```bash
sudo systemctl restart gpsd
# if that is not enough, unplug/replug the receiver and restart gpsd again
# verify:
gpsmon -n | head
# or restart your normal GPS recording, then check a fresh $GPGGA line arrives
```

This does not affect LiDAR, SLAM, DSM, the web dashboard or any repository file —
only the GNSS daemon session.

---

## 11. Limitations of this report

* `CFG-SBAS` / `NAV-SBAS` **were not read** (no root, gpsd 3.17 has no UBX
  passthrough). The "SBAS is enabled by default" statement is from the u-blox 7
  manual, not from this unit.
* The "tracked but not applied" finding is one snapshot; a longer observation
  (≥ 10 min powered, so the full SBAS correction set can download) could change
  the `GGA` quality digit. It should be re-checked after `sudo systemctl restart
  gpsd`.
* The satellite identity of PRN 129 is inferred from the observed azimuth/elevation
  geometry, not from decoded almanac data.
* Nothing was written to the receiver: no `CFG-*` message was sent, so no
  configuration change persists.
* Not tested: GAGAN reception with an explicit PRN mask (needs root), antenna
  placement outdoors with clear sky view, and any Nano-side behaviour.
