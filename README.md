# LiDAR Live — Livox Mid-360 Web Point-Cloud Viewer

Browser-based, real-time, multi-directional visualisation of a Livox LiDAR
point cloud. It runs alongside the existing ROS Melodic driver and RViz and
adds:

- **Dashboard** — LiDAR, ROS bridge, stream, WebSocket, tunnel and RViz status.
- **RViz** — the native RViz workflow, unchanged and monitored from the page.
- **View** — a Three.js point-cloud viewer with FRONT / BACK / LEFT / RIGHT /
  **TOP** / FREE camera modes, 5 m range rings in TOP, Height / Intensity /
  **Distance** point colouring, live FPS and point counts.

This is **visualisation only**. There is no object detection, no
PointPillars, no inference, no bounding boxes and no classification anywhere
in this project. Point-cloud data is never uploaded for cloud processing; the
Cloudflare Tunnel only proxies the local web app.

---

## Quick start — one command

Everything (web backend + Cloudflare tunnel + ROS bridge + SLAM + DEM worker)
is started by a single script. From the repository root:

```bash
cd ~/LiDARdashboard
./scripts/start_all.sh --live              # full stack + start the Livox driver
./scripts/start_all.sh                     # full stack, driver already running
./scripts/start_all.sh --bag              # full stack + replay the default bag
./scripts/start_all.sh /path/to/other.bag # full stack + replay that bag
./scripts/start_all.sh --bag=/path/other.bag
./scripts/start_all.sh --file /path/to/clip_folder  # full stack + stitch the
                                                   # clips into one replay
./scripts/start_all.sh --help
```

The script prints a banner with the local URL and the Cloudflare Quick Tunnel
URL, then starts each component in order and stops all of them with `Ctrl-C`.
With `--live` it also starts the Livox MID-360S driver, so nothing has to be
started in another terminal: the bridge, SLAM and DEM consume `/livox/lidar`
and `/livox/imu` directly from the sensor. Without `--live`, those topics are
expected from a driver you started yourself (the old workflow). The current
LiDAR address is **10.77.77.193** and the host Ethernet address is
**10.77.77.5**; override with `LIVOX_IP`, `LIVOX_HOST_IP` or `LIVOX_IFACE`.
When a bag was given, it is played **once**: at the end of the recording the
whole stack (dashboard, tunnel, bridge, SLAM, DEM) is stopped and the script
exits, so an unattended run cleans up after itself.
It also starts `roscore` for you (and reuses one that is already running), so
the manual `roscore` terminal below is only needed when starting components
individually.
Open the printed `https://<random>.trycloudflare.com` (or
`http://127.0.0.1:5000` locally, or the printed
`http://<lan-ip>:5000` from another device on the same network) and use the
tabs:

| Tab | Should show |
|---|---|
| **Dashboard** | LiDAR, bridge, stream, WebSocket, tunnel and RViz all green |
| **View → LIVE** | ~10 fps, ~20,000 points/frame |
| **View → GLOBAL MAP** | point count and trajectory growing in real time |
| **Terrain / DEM** | `has_grid: true`, tiles filling in, elevation range in metres |

Useful variants:

```bash
NO_TUNNEL=1 ./scripts/start_all.sh --bag          # offline; no cloudflared needed
NO_DEM=1    ./scripts/start_all.sh --bag          # skip the DEM worker
NO_SLAM=1   ./scripts/start_all.sh --bag          # LIVE view only, no global map
NO_TUNNEL=1 ./scripts/start_all.sh --live         # direct sensor, no tunnel
LIVOX_IP=10.77.77.193 LIVOX_HOST_IP=10.77.77.5 \
  ./scripts/start_all.sh --live                   # explicit addresses
NO_TUNNEL=1 ./scripts/start_all.sh ~/bags/site2.bag   # any bag, anywhere
```

The bag argument needs no flag: a bare path is taken as the recording to
replay (`--bag=<path>` works too). Relative paths resolve from the repository
root, `~` expands, and a path that does not exist stops the script with
`start_all: bag not found: <path>` before anything is started. Without a path,
`--bag` replays the first `.bag` found in the repository root. The bag plays
once and the stack shuts down when it ends; set `BAG_LOOP=--loop` to keep it
repeating until `Ctrl-C`. Other `rosbag play` options are not forwarded by
`start_all.sh` — run `scripts/play_bag.sh` directly for those.

### Sequential clips from an edge device

When the recorder uploads one long run as short segments (typically 10 s
`.bag` files in one directory), point `--file` at that directory instead of at
a single bag. `recording_scripts/record_sensors.sh` writes one folder per
recording day, so the date folder and its `lidar_data/` are both accepted:

```bash
./scripts/start_all.sh --file ~/sensor_recording/2026-11-27          # that day's run
./scripts/start_all.sh --file ~/sensor_recording/2026-11-27/lidar_data
./scripts/start_all.sh --file=/path/to/clip_folder
./scripts/start_all.sh --file            # newest dated folder under
                                         # ~/sensor_recording (LIDAR_BAG_DIR)
./scripts/start_all.sh --file --follow   # folder still being written: stream it
```

There are two playback modes for a folder:

**Stitched** (default for a finished recording). The clips are merged into one
bag (`tools/stitch_clips.py`) on a single continuous timeline and that bag is
replayed once, so the SLAM stack sees exactly the stream it would have seen
from one long recording: the LiDAR publisher never disappears, there is no
`rosbag play` restart between clips, and the LIVE view, GLOBAL MAP, trajectory
and DEM tiles simply keep going. The merged bag is cached, so a repeated run
starts immediately. The catchment is the whole folder, so nothing is shown
until the last clip has been merged — fine for an archive, useless while the
device is still uploading.

**Follow** (`--follow`, or automatically when a clip arrived less than
`LIDAR_FOLLOW_WINDOW` seconds ago). Each clip is played as soon as its file is
complete and the dashboard is already live when the next one lands: the live
view runs about one clip (≈10 s) behind the sensor instead of waiting for the
whole recording, and the SLAM/DEM processes are never restarted between clips.
The stream ends after `LIDAR_FOLLOW_IDLE` seconds without a new clip. This is
the mode for "the edge sends 10 s chunks, show me as it moves"; stitching the
whole folder first would defeat exactly that purpose.

```
play_bag: streaming clips as they arrive (follow mode: 3 clip(s) so far)
play_bag: SLAM keeps running across clip boundaries; stops after 30s without a new clip
play_bag: new clip lidar_20261126_200134_0.bag
play_bag: new clip lidar_20261126_200146_0.bag
```

For the map to stay continuous in follow mode the clips must be *slices of one
stream*, not separate recordings: `recording_scripts/record_sensors.sh` now
starts one `rosbag record --split --duration=<segment>` session for the whole
run, so the seam between two files holds 5 ms of data, not 1.7 s of missing
motion. Folders recorded with the older per-segment recorder still have that
dead time baked in; stitch those (the default) to seal the seams.

```
play_bag: stitching 46 clips into one continuous bag ...
play_bag: 1 clip(s) stitched into one bag: 41bd….bag
play_bag: one continuous timeline (no clip boundaries, no dead time)
```

- Replaying the files separately (`BAG_STITCH=0`) is *not* equivalent for a
  folder recorded by the old per-segment recorder: each clip boundary becomes a
  publisher gap plus a multi-second hole in the sensor stream that the odometry
  has to jump over, which smears the map.
- The stitcher logs the **dead time** it removed between two clips. With the
  old recorder it is ~1.7 s per 10 s clip (`dead time 1.68 s -> 0.02 s`): that
  data was never written, because the script stopped and restarted `rosbag
  record` for every segment. `recording_scripts/record_sensors.sh` no longer
  does that: it records one split session, so new clips have nothing to seal
  and follow mode is continuous by itself. The seam is configurable with
  `LIDAR_STITCH_GAP` (seconds, default `0.02`); `0` joins them back to back.
- `LIDAR_STITCH_CACHE` (default `/tmp/lidar_stitch`) holds the merged bag;
  `BAG_STITCH_FORCE=1` rebuilds it. The cache key covers clip path, size and
  mtime, so re-uploaded or replaced clips are picked up automatically. The
  merged bag is roughly the size of the clips themselves (a 46-clip session is
  ~2.3 GB); if there is not enough free space the player falls back to
  clip-by-clip playback with a warning.
- A damaged or still-uploading clip makes the stitch step fail; the player then
  falls back to playing each clip as before, so a bad clip costs only that
  clip instead of the whole session.
- Clips must be sorted by filename, which the recorder's timestamped names
  (`lidar_20261126_200111_0.bag`) already are; `clip2` sorts before `clip10`.
- Only the top level of the directory is scanned (`*.bag`, symlinks included).
- `BAG_LOOP=--loop` repeats the whole stitched session; `Ctrl-C` stops it.
- `scripts/play_bag.sh --folder <dir>` replays a folder on its own, for use with
  individually started components.

Remote access needs `cloudflared` in `PATH` (section 8.1). Without it the
banner prints `CLOUDFLARE STATUS: CLOUDFLARED NOT INSTALLED` and the dashboard
keeps working on `http://127.0.0.1:5000`; use `NO_TUNNEL=1` to silence the
install hint.

If the backend cannot start (bad port, missing dependency), `start_all.sh`
stops immediately with `[start_all] ERROR: the web backend never answered ...`
instead of starting the other components against a dead port.

Stop everything by pressing `Ctrl-C` in the terminal that ran `start_all.sh`.
Each component can also be run on its own — see section 13.2.

### What a healthy run looks like

Measured on this machine (Ubuntu 18.04, ROS Melodic, `OutdoorRoad_cut1.bag`)
with `NO_TUNNEL=1 ./scripts/start_all.sh --bag`:

| Quantity | Result |
|---|---|
| Live point cloud | 10.18 fps, 20,064 points/frame, topic auto-detected as `/mid360/livox/lidar` |
| SLAM backend | `builtin` (bundled ICP odometry) on `/Odometry` |
| Global map | 568,665 voxel points over 169 tiles |
| Trajectory | 445 points, ~50 m path |
| DEM | `has_grid: true`, 128×139 cells @ 0.5 m, `error: null` |
| Exports | `current.tif`, `ground_points.pcd`, `dem_meta.json` in `/tmp/lidar_dem` |

---

## 1. Verified environment and data source

| Item | Value |
| --- | --- |
| OS | Ubuntu 18.04 |
| ROS | Melodic (`/opt/ros/melodic`, Python 2.7 rospy) |
| Web runtime | Python 3.6.9 |
| LiDAR | Livox Mid-360 |
| ROS topic | `/mid360/livox/lidar` (bridges auto-detect; `/livox/lidar` also works) |
| Message type | `sensor_msgs/PointCloud2` |
| Frame | `mid360_frame` (`livox_frame` on legacy drivers) |
| Fields | `x`, `y`, `z`, `intensity` (float32), plus `tag`, `line`, `timestamp` |
| Point step | 26 bytes |
| Rate | 10 Hz |
| Points per frame | ~20,000 |
| Recording | `OutdoorRoad_cut1.bag` (45 s, 3.1 GB, 453 LiDAR frames) |

The point-cloud topic, message type, field offsets, frame id and rate above
were read from the supplied bag; nothing here assumes a different topic.

**Coordinate frame.** `livox_frame` / `mid360_frame` follow the standard ROS / Livox
convention: **X forward, Y left, Z up**. The camera presets use exactly this
convention. If your sensor is mounted rotated on the robot, change the `VIEWS`
table in `webapp/static/js/viewer.js` (one line per direction) rather than
rotating the data.

---

## 2. Architecture

```
Livox Mid-360
      │  (unchanged)
      ▼
Existing Livox ROS driver ──────────────► RViz (unchanged)
      │
      ▼  /livox/lidar  sensor_msgs/PointCloud2
ros_bridge.py  (ROS Melodic, Python 2.7, read-only subscriber)
      │  binary frames over loopback TCP 127.0.0.1:8765
      ▼
webapp/app.py + frame_hub.py  (Python 3, Flask + WebSocket)
      │  binary WebSocket /ws/points
      ├──────────────► http://localhost:5000   (local browser)
      └── cloudflared ─► https://…trycloudflare.com  (remote browser)
```

### Why a Python 2 bridge?

ROS Melodic's `rospy` only runs on Python 2.7, while the modern web stack
runs on Python 3.6. Instead of installing a second ROS stack, `ros_bridge.py`
is a small Python 2.7 node that subscribes to the existing topic and forwards
frames to the Python 3 web process over a loopback socket. This keeps the
driver, topic and RViz untouched and avoids duplicate drivers or nodes.

The bridge subscribes with `queue_size=1`, so a slow or disconnected browser
can never back up the ROS callback. Only the two newest frames are queued for
transmission; older ones are dropped.

### Binary frame protocol

Identical from bridge → backend and backend → browser:

| Offset | Size | Type | Field |
| --- | --- | --- | --- |
| 0 | 4 | char[4] | magic `LVP1` |
| 4 | 4 | uint32 | point count |
| 8 | 8 | float64 | header stamp (s) |
| 16 | 4 | uint32 | sequence number |
| 20 | 2 | uint16 | frame_id length |
| 22 | 2 | – | zero padding |
| 24 | n | char[n] | frame_id, padded to 4 bytes |
| … | n×16 | float32 | x, y, z, intensity |

No JSON is used for point data. The browser parses the header with
`DataView`, views the payload as a `Float32Array` (4-byte aligned, no copy),
and updates one existing `BufferGeometry` with `updateRange` so only changed
ranges are re-uploaded.

### Streaming behaviour

- Backend keeps **one** latest frame. Every WebSocket client receives the
  newest frame available; slow clients skip frames instead of queueing them.
- Each client is handled in its own thread, so a stuck browser cannot block
  ingest or other viewers.
- The frontend reconnects automatically with exponential backoff (1 s → 10 s)
  and works over `ws://` locally and `wss://` through the tunnel.
- WebSocket URLs are derived from `window.location`; no tunnel URL is hardcoded.

---

## 3. Project structure

```
LiDARdashboard/
├── OutdoorRoad_cut1.bag                 # recording (unmodified)
├── README.md
├── requirements.txt
├── scripts/
│   ├── start_web.sh                     # Flask + WebSocket backend
│   ├── start_bridge.sh                  # ROS → web bridge (Python 2.7)
│   ├── start_tunnel.sh                  # Cloudflare Quick Tunnel
│   └── play_bag.sh                      # replay the recording for testing
├── webapp/
│   ├── app.py                           # Flask app, /api/status, /ws/points
│   ├── frame_hub.py                     # loopback ingest, latest-frame hub, status
│   ├── templates/
│   │   └── index.html                   # Dashboard / RViz / View tabs
│   └── static/
│       ├── css/style.css
│       ├── js/app.js                    # tabs, status polling, WS client
│       ├── js/viewer.js                 # Three.js viewer + camera presets
│       └── vendor/
│           ├── three.min.js             # Three.js r128 (vendored, offline)
│           └── OrbitControls.js         # r128 OrbitControls
└── ros_pkg/
    └── lidar_web_bridge/
        ├── package.xml
        ├── CMakeLists.txt
        ├── launch/lidar_web.launch
        ├── rviz/lidar_view.rviz
        └── scripts/ros_bridge.py        # Python 2.7 rospy node
```

**Newly created:** everything listed above except the bag.
**Modified existing files:** none — the original directory contained only the
bag. **Unmodified:** `OutdoorRoad_cut1.bag`, the Livox driver, and any
existing RViz configuration.

---

## 4. Install dependencies

### 4.1 ROS / bridge (already required by the existing setup)

```bash
sudo apt install ros-melodic-rviz python-numpy python-scipy
python -c "import rospy, numpy, sensor_msgs; print('bridge deps OK')"
python2 -c "import scipy.spatial; print('SLAM deps OK')"
```

`python-scipy` is only needed by the bundled ICP odometry (`GLOBAL MAP` and
`DEM`); the live point cloud works without it. A Python 2.7 scipy wheel unpacked
into `vendor/py2/` is used automatically when the distro package is absent
(Ubuntu 18.04's Python 2 has no `pip`):

```bash
pip3 download --no-deps --only-binary=:all: --python-version 27 \
  --implementation cp --abi cp27mu --platform manylinux1_x86_64 \
  scipy==1.2.3 -d /tmp/scipy27
unzip -q /tmp/scipy27/scipy-*.whl -d vendor/py2
```

### 4.2 Web backend (Python 3.6)

```bash
cd ~/LiDARdashboard
python3 -m pip install --user -r requirements.txt
```

Pins are intentional for Ubuntu 18.04's Python 3.6 (Flask 2.0.3 / Werkzeug
2.0.3 / flask-sock 0.7.0). Three.js is vendored under
`webapp/static/vendor/`, so the browser needs no internet access and there is
no Node/npm build step.

### 4.3 Cloudflare Tunnel

`cloudflared` is already present at `~/.local/bin/cloudflared`. If installing
on another machine:

```bash
# Debian package (recommended)
curl -L -o /tmp/cloudflared.deb \
  https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-linux-amd64.deb
sudo dpkg -i /tmp/cloudflared.deb
cloudflared --version
```

---

## 5. Start the system

Run each component in its own terminal.

### 5.0 Quick start — four terminals + a browser

Exact launch order, verified with `OutdoorRoad_cut1.bag`. Skip Terminal 4 and
start the real driver (5.1) instead when the sensor is in use.

**One command instead of four terminals:** `./scripts/start_all.sh` starts the
backend (with tunnel), the live bridge, SLAM and the DEM worker; add `--bag` to
replay the recording too. See section 13.

**Terminal 1 — ROS master**

```bash
source /opt/ros/melodic/setup.bash
roscore
```

**Terminal 2 — web backend**

```bash
cd ~/LiDARdashboard
./scripts/start_web.sh
```

Wait for `Running on http://127.0.0.1:5000`.

**Terminal 3 — ROS → web bridge**

```bash
cd ~/LiDARdashboard
./scripts/start_bridge.sh
```

Wait for `subscribed to /livox/lidar` and `connected to web backend`.

**Terminal 4 — replay the bag**

```bash
cd ~/LiDARdashboard
./scripts/play_bag.sh
```

It loops the bag at 1× (~20,000 points/frame, ~10 FPS).

**Browser — open the dashboard**

```bash
# IMPORTANT: clear the snap-terminal GL variables (see 11. WebGL note)
env -u LIBGL_DRIVERS_PATH -u LD_LIBRARY_PATH firefox http://localhost:5000
```

Launching Firefox from the desktop app menu also works. Hard-refresh with
**Ctrl+Shift+R** after updating the app. Then:

- **Dashboard** — LiDAR `Streaming`, Bridge `online`, WebSocket `Connected`,
  ~20,000 points at ~10 FPS.
- **View** — the cloud appears within a second. Use FRONT / BACK / LEFT /
  RIGHT / **TOP** / FREE VIEW, and the Color dropdown for Height, Intensity
  or **Distance** (see section 7).

Stop in reverse order: Terminal 4 (bag), 3 (bridge), 2 (backend), 1 (roscore).

### 5.1 LiDAR driver

`scripts/start_all.sh --live` starts the MID-360S driver for you through
`scripts/start_live.sh`: it writes a config for the current LiDAR address
(`10.77.77.193`), assigns the host address (`10.77.77.5/24`) to the Ethernet
interface when it can, and launches `livox_ros_driver2` with PointCloud2
output (`/livox/lidar` and `/livox/imu`) and no RViz window.

The script also stops NetworkManager from managing the sensor interface. If it
did, NM's default DHCP profile could deactivate the link or flush the static
address while the driver is starting, which makes the SDK's broadcast discovery
fail with `Detection lidars failed, Send to lidar failed` (errno
`ENETUNREACH`) a few seconds after the ping succeeded. The interface stays
unmanaged until you undo it:

```bash
sudo nmcli device set enp0s31f6 managed yes   # only if you need NM on that port
```

Assigning the host address needs root. If sudo has no cached credentials,
`--live` prints the two `ip` commands to run once and stops, rather than
leaving a driver that cannot receive data. When the interface is already
configured, skip the check with
`LIVOX_SETUP_NET=0 ./scripts/start_all.sh --live` (or `--no-net` when running
`scripts/start_live.sh` directly).

After the driver starts, `start_live.sh` waits `LIVOX_READY_TIMEOUT` seconds
(25 by default) for a real frame on `/livox/lidar`. If none arrives it prints
the interface address, route, ARP entry and ping so an empty dashboard is
explained instead of silent. Set `LIVOX_READY_CHECK=0` to skip that report.

To start the driver by itself instead:

```bash
source /opt/ros/melodic/setup.bash
./scripts/start_live.sh                 # same driver, standalone
./scripts/start_live.sh --dry-run       # print the resolved addresses/config
```

Or keep using the original launch file, after updating its JSON to the new
addresses:

```bash
source /opt/ros/melodic/setup.bash
source ~/ws_livox/devel/setup.bash
roslaunch livox_ros_driver2 rviz_MID360s.launch
```

Do not start a second driver. RViz can run at the same time as before:

```bash
rviz -d ~/LiDARdashboard/ros_pkg/lidar_web_bridge/rviz/lidar_view.rviz
```

### 5.2 Web backend

```bash
cd ~/LiDARdashboard
./scripts/start_web.sh
```

Defaults: HTTP + WebSocket on `0.0.0.0:5000` (all interfaces, so other
machines on the same LAN can open `http://<lan-ip>:5000`), ingest on
`127.0.0.1:8765` (loopback only). Environment overrides: `LIDAR_WEB_HOST`
(set it to `127.0.0.1` for local-only access), `LIDAR_WEB_PORT`,
`LIDAR_INGEST_PORT`. Local dashboard: **http://localhost:5000**

The dashboard works locally even with no ROS running and with the tunnel off.

### 5.3 ROS bridge

```bash
cd ~/LiDARdashboard
./scripts/start_bridge.sh
```

This sources ROS Melodic, adds `ros_pkg/` to `ROS_PACKAGE_PATH`, and runs
`rosrun lidar_web_bridge ros_bridge.py`. Overrides: `TOPIC` (default
`/livox/lidar`), `POINT_STRIDE` (default 1), `LIDAR_INGEST_PORT`.

Equivalent launch file (bridge, plus RViz optionally):

```bash
export ROS_PACKAGE_PATH=$HOME/rviz_web_app/ros_pkg:$ROS_PACKAGE_PATH
roslaunch lidar_web_bridge lidar_web.launch rviz:=true
```

`roslaunch` arguments: `topic:=`, `point_stride:=`, `max_points:=`,
`rviz:=true|false`.

> Run only one bridge node at a time. ROS will shut down an older node when a
> second node with the same name registers.

### 5.4 Testing without the LiDAR

With `roscore` and the bridge running:

```bash
cd ~/LiDARdashboard
./scripts/play_bag.sh             # plays the supplied bag once at 1×
BAG_LOOP=--loop ./scripts/play_bag.sh   # repeat it until Ctrl-C
./scripts/play_bag.sh OutdoorRoad_cut1.bag -r 2 -u 30   # faster, 30 s
```

Replaying the bag does not touch the live driver; stop it when the real
sensor is in use.

---

## 6. Verify the point-cloud topic

```bash
source /opt/ros/melodic/setup.bash

rostopic info /livox/lidar          # type: sensor_msgs/PointCloud2
rostopic hz /livox/lidar            # expect ~10 Hz
rostopic echo -n1 /livox/lidar/header
rostopic echo -n1 /livox/lidar/fields
```

Expected fields: `x`, `y`, `z` (float32 at offsets 0/4/8), `intensity`
(float32 at 12), `tag`, `line`, `timestamp`. If the topic differs, start the
bridge with `TOPIC:=/your/topic` or `roslaunch ... topic:=/your/topic`.

Check the backend sees frames:

```bash
curl -s http://localhost:5000/api/status | python3 -m json.tool
```

Look for `ros.lidar_active: true`, `cloud.points ≈ 20000`, `cloud.fps ≈ 10`.

---

## 7. Using the View tab

| Button | Camera position | Direction |
| --- | --- | --- |
| FRONT | LiDAR origin `(0,0,0)` | +X forward |
| BACK | LiDAR origin `(0,0,0)` | −X backward |
| LEFT | LiDAR origin `(0,0,0)` | +Y left |
| RIGHT | LiDAR origin `(0,0,0)` | −Y right |
| TOP | orthographic overhead map | straight down (−Z) |
| FREE VIEW | orbit camera (pulled back) | user controlled |

All four directional views use the **same** live point cloud and the **same**
camera position; only orientation changes.

TOP is a true overhead map: an orthographic camera looks straight down, with
+X up the screen and +Y to the left. It draws concentric **distance rings on
the ground plane every 5 m (5, 10, 15 … 40 m)**, each labelled with its radius
in metres, so you can read range directly off the scene. Rings are shown in
TOP only and are drawn on top of the points so they stay visible. The default
framing fits the **5 m ring**, keeping the near field readable; scroll down to
zoom out and reveal the 10, 15 … 40 m rings as needed. Switching views never
reconnects the WebSocket or pauses the stream.

FREE VIEW enables OrbitControls: left-drag rotates, wheel zooms, right-drag
pans. When entering FREE VIEW the camera keeps the current look direction but
moves 24 m backwards so it can orbit the origin.

Other controls:

- **Color** — **Height (Z)** with an adaptive height scale, **Intensity**
  (`intensity / 255`), or **Distance** (3-D range `√(x²+y²+z²)`), scaled to the
  99th-percentile range of the frame so outliers do not flatten the ramp. The
  legend switches to `DISTANCE` and shows 0 m → max range; intensity has no
  legend because it is a raw 0–255 value.
- **Zoom** — spin the mouse wheel over the scene. FRONT / BACK / LEFT / RIGHT
  zoom by narrowing the field of view (the camera stays at the LiDAR origin);
  TOP zooms the orthographic scale, so the rings spread out but stay circular.
  Ranges are 0.15× to 8× (0.15× is wide enough to frame the full 40 m ring set)
  and every view switch resets to the 5 m default framing.
  In FREE VIEW the wheel is OrbitControls' dolly, as before.
- **Max points** — 50k / 120k / 250k / unlimited. Frames above the limit are
  decimated with a stride before touching the GPU buffers.
- HUD — view label, FPS, rendered points, WebSocket and LiDAR indicators.
- Scene — colored points, XY reference grid, RGB axes (X red, Y green,
  Z blue), LiDAR origin marker.

### What the colour modes mean

Points arrive as `(x, y, z, intensity)` in the sensor frame `livox_frame`:
**X forward, Y left, Z up**, in metres, origin at the LiDAR.

| Mode | Value used | Notes |
| --- | --- | --- |
| Height (Z) | `z` | Height **relative to the sensor**, not the floor. The min/max adapt to the frame with smoothing, so the ramp does not flicker. |
| Intensity | `intensity` (0–255) | Raw return strength reported by the Livox driver, coloured as `intensity / 255`. No legend, because it is a raw value. |
| Distance | `√(x² + y² + z²)` | True 3-D range in metres. Coloured `range / dMax`, where `dMax` is the frame’s 99th-percentile range (smoothed) so a few stray long returns cannot flatten the ramp. Legend shows `0 m → dMax`, e.g. `0.0 m … 41.4 m`. |

**Reflectance / reflectivity** is a physical surface property — the fraction of
emitted light that returns. In this data the `intensity` field is the
uncalibrated echo strength, not calibrated reflectance: it also drops with
range and with grazing incidence angle. Read it as “how strong was this echo”,
not as a material constant.

Note that the TOP **rings** are **horizontal** distance drawn on the ground
plane (Z=0), while the Distance colour mode uses the true 3-D range. A point
high above the sensor appears slightly outside its ground radius in TOP; the
colour ramp is the exact range.

### Testing the TOP view

1. With the cloud streaming, click **View → TOP**.
2. Confirm the readout reads `TOP · −Z`, +X points up the screen and +Y points
   left, and the scene is a top-down map centred on the LiDAR marker.
3. The default framing shows the 5 m ring; scroll down to reveal `10 m` …
   `40 m` and confirm the rings are evenly spaced and labelled.
4. Scroll up over the map: the rings grow and their labels stay attached and
   readable; scroll back down to see the outer rings again. Confirm the rings
   stay circular at every zoom level.
5. Switch to FRONT: the rings disappear and the zoom resets. Switch back to
   TOP: rings return at the default framing, with the stream still live
   (FPS/points keep updating).

### Testing the Distance colour mode

1. Set **Color → Distance**; the legend title becomes `DISTANCE` and shows
   `0.0 m` to the current maximum around 40 m.
2. Confirm near points are blue/cyan and the furthest returns are yellow/red,
   and that the ramp is stable frame to frame.
3. Switch to **Intensity**: the legend hides. Switch to **Height**: the legend
   returns as `HEIGHT` with signed metres, e.g. `-1.4 m … +18.7 m`.

### Testing the directional views

1. Start the backend, bridge and a live or replayed cloud.
2. Open `http://localhost:5000`, click **View**, select **FRONT**.
3. Confirm the scene in front of the sensor fills the view and the label reads
   `FRONT · +X`; the HUD FPS/points stay live (no freeze or reconnect).
4. Place an asymmetric object ahead of the sensor. FRONT shows it ahead; BACK
   shows it behind; LEFT/RIGHT show it on the respective side. Ensure the view
   is from the sensor's position (points radiate outward from the centre).
5. Switch back and forth while watching the FPS counter: it must not pause.
6. Scroll up/down in FRONT: the scene zooms in/out without the camera moving
   from the origin (near points stay centred); switching views resets it.

### Testing FREE VIEW

1. Click **FREE VIEW**; the button turns amber and the control hint appears.
2. Drag to rotate, wheel to zoom, right-drag to pan.
3. Confirm directional buttons switch back to origin-based views immediately.

---

## 8. Cloudflare Tunnel

### 8.1 Quick Tunnel (current workflow, no Cloudflare account)

With the backend already running:

```bash
cd ~/LiDARdashboard
./scripts/start_tunnel.sh
```

The public `https://<random>.trycloudflare.com` URL is printed and written to
`/tmp/lidar_cf_tunnel.log`. The dashboard reads that log and shows the same URL
under **Cloudflare Tunnel**.

- The URL is temporary and changes on every restart — it is never hardcoded.
- WebSocket uses `wss://` automatically because the page is served over HTTPS.
- Start/stop the tunnel independently of ROS and the LiDAR; the local URL keeps
  working when the tunnel is down.
- Nothing is processed in the cloud: cloudflared only proxies HTTP/WebSocket
  to `localhost:5000`.

### 8.2 Named tunnel (stable hostname, optional)

```bash
cloudflared tunnel login
cloudflared tunnel create lidar-web
# ~/.cloudflared/config.yml
#   tunnel: lidar-web
#   credentials-file: /home/<user>/.cloudflared/<tunnel-id>.json
#   ingress:
#     - hostname: lidar.example.com
#       service: http://localhost:5000
#     - service: http_status:404
cloudflared tunnel route dns lidar-web lidar.example.com
cloudflared tunnel run lidar-web
```

Then set `LIDAR_TUNNEL_URL=https://lidar.example.com` when starting the backend
so the dashboard displays the stable URL.

---

## 9. Testing procedures

### WebSocket connection

1. Open DevTools → Network → WS → `ws/points`. Status 101; messages are
   binary, ~300–330 KB each, at ~10/s.
2. Stop the backend: the WS status turns red and the page starts retrying.
   Restart the backend: it reconnects automatically within a few seconds.
3. Stop and restart the tunnel: remote pages reconnect with `wss://`.
4. Optional CLI check on the machine:

```bash
python3 -m pip install --user websocket-client==0.59.0
python3 - <<'PY'
import struct, websocket
ws = websocket.create_connection('ws://127.0.0.1:5000/ws/points', timeout=10)
data = ws.recv()
magic, count, stamp, seq, flen = struct.unpack('<4sIdIH', data[:22])
print(magic, count, seq, data[24:24+flen], len(data))
ws.close()
PY
```

Expected: `b'LVP1' 20064 <seq> b'livox_frame' 321060`.

### Performance

1. Watch the View HUD FPS and `cloud.fps` in `/api/status`; both should track
   the LiDAR rate (~10 fps at 1× playback).
2. Watch CPU with `top -p $(pgrep -f 'webapp/app.py')` and browser GPU memory.
   One geometry and two attributes are reused; capacity is only reallocated if
   a frame exceeds it.
3. Over a slow remote link, set **Max points** to 50k or start the bridge with
   `POINT_STRIDE=2` to halve bandwidth.
4. Confirm `cloud.bytes_sent` grows steadily and `cloud.total_frames` keeps
   increasing with no unbounded memory growth.

---

## 10. Troubleshooting

| Symptom | Check |
| --- | --- |
| Dashboard shows “No frames” | `rostopic hz /livox/lidar`; bridge log; topic name |
| Bridge offline in dashboard | backend running and on ingest port 8765; `roscore` running (`rosnode list`); `scripts/start_bridge.sh` log |
| No global map / no DEM | `python2 -c "import scipy.spatial"` (SLAM needs `python-scipy`); SLAM lines in the `start_all.sh` output |
| “no SLAM topics found” in the log | the exporter waits up to `~topic_wait_s` (120 s) for `/Odometry` + the registered cloud; if it still fails the SLAM backend is not running (`rosnode list`, `rostopic list`) |
| WS reconnecting | backend process; tunnel logs; firewall |
| Tunnel URL missing | `/tmp/lidar_cf_tunnel.log`; `cloudflared` in `PATH` |
| “3D view unavailable” / empty view | browser has no WebGL; see note below |
| Empty black view | WebGL enabled; browser console; frames arriving |
| Wrong directions | sensor mount rotation → adjust `VIEWS` in `viewer.js` |
| RViz unaffected | this project never modifies the driver or RViz |

---


## 11. WebGL note (important on this machine)

The 3D view needs WebGL. This desktop runs a snap-packaged terminal that
exports `LIBGL_DRIVERS_PATH` and `LD_LIBRARY_PATH` pointing into
`/snap/alacritty/.../dri`; a browser launched from such a terminal inherits
them and cannot create a WebGL context (the app then shows “3D view
unavailable”). Launch the browser from the desktop, or clear those variables:

```bash
env -u LIBGL_DRIVERS_PATH -u LD_LIBRARY_PATH firefox http://localhost:5000
```

Verify with `http://localhost:5000` after launching this way; the View HUD
should show live points and ~10 FPS.

---

## 12. Scope

Intentionally excluded: object detection, PointPillars, ML/inference,
3D bounding boxes, object classification/tracking, georeferencing (GPS, NMEA,
UTM, WGS84), PTP time sync, and any modification of the Livox driver or RViz
workflow.

Included since section 13: local SLAM (plug-in backends), global map,
trajectory and incremental DEM/GeoTIFF generation — all in local coordinates.


---

## 13. Global mapping (SLAM), trajectory and DEM

The **GLOBAL MAP** tab is fed by a real SLAM pipeline: motion-compensated
scans are registered into one global frame, and the map, sensor trajectory and
terrain grid accumulate across the whole session. Raw sensor-relative points
are never accumulated.

### 13.1 Backends (agnostic by design)

Any backend that publishes the usual ROS contracts works:

| Backend | Status | Notes |
|---|---|---|
| `lidar_odometry.py` (bundled, default) | works out of the box | numpy/scipy ICP + IMU deskew; no build, no network |
| FAST-LIO2 | `SLAM_BACKEND=fastlio2` | auto-picks this checkout's `slam_ws` build if present, then `~/mx_ws`, `~/ws_livox`, then any other catkin workspace under `$HOME` that already has `devel/lib/fast_lio/fastlio_mapping` (e.g. `~/pdal_dem/fastlio_ws`); the converter uses the same Livox message package (`livox_ros_driver` or `livox_ros_driver2`) the selected binary was built against |
| FAST-LIO2 (already running) | drop-in | set `SLAM_BACKEND=external`, run FAST-LIO2 yourself |
| Point-LIO / LIO-SAM / DLIO | drop-in | same contract: `nav_msgs/Odometry` + registered `PointCloud2` |

The exporter (`slam_web_bridge.py`) auto-detects the odometry topic
(`/Odometry`, `/lio_sam/mapping/odometry`, ...) and the registered cloud
(`/cloud_registered`, `/point_lio/cloud_registered`, ...). Nothing in the web
app knows which SLAM produced the data; the dashboard shows the backend label
from the exporter handshake.

The bundled odometry is deliberately small: voxel downsampling, point-to-plane
free ICP with an Umeyama fit, a local voxel map, and scan deskew from the real
per-point `timestamp` field plus IMU gyro. It is not a loop-closing SLAM; it
drifts on long loops, which is why FAST-LIO2 stays a first-class option.

FAST-LIO2 itself is also odometry-only, so the exporter adds an optional
loop-closure / pose-graph back end
(`slam_ws/src/lidar_slam_bridge/scripts/loop_closure.py`) on top of it. It
stores keyframes, verifies revisits with ICP, optimises an SE(3) pose graph,
and rebuilds the map from corrected poses whenever a loop closes. FAST-LIO2's
own front end and configuration are untouched. It is on by default for the
`fastlio2` backend; set `LOOP_CLOSURE=0` to see the raw FAST-LIO2 map.

### 13.2 Commands

```bash
# everything (backend + tunnel + bridge + SLAM + DEM)
./scripts/start_all.sh
./scripts/start_all.sh --live         # plus the Livox driver, direct sensor stream
./scripts/start_all.sh --bag          # plus bag replay (first .bag in repo root)
./scripts/start_all.sh /path/to/x.bag # plus replay of a specific bag
./scripts/start_all.sh --bag=/path/to/x.bag
./scripts/start_all.sh --file /path/to/clip_folder  # clip folder -> stitched replay
./scripts/start_all.sh --file /path/to/clip_folder --follow  # stream new clips
./scripts/start_all.sh --help         # argument summary

# components individually
./scripts/start_web.sh                # dashboard + Cloudflare tunnel
./scripts/start_live.sh               # Livox MID-360S driver (live /livox/lidar)
./scripts/start_bridge.sh             # live point cloud (tcp 8765)
./scripts/start_slam.sh               # SLAM + exporter (tcp 8766)
./scripts/start_dem.sh                # incremental DEM worker
./scripts/play_bag.sh                 # auto-finds the .bag in the repo root
./scripts/play_bag.sh --folder DIR    # stitch every .bag in DIR, play it once
./scripts/play_bag.sh --folder DIR --follow  # play clips as they land

# use FAST-LIO2 instead of the bundled odometry: this checkout's slam_ws is
# tried first, then ~/mx_ws, ~/ws_livox, then any other workspace under $HOME
# with a built fast_lio/fastlio_mapping
SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh

# FAST-LIO2 + loop-closure pose graph (default). Disable it to see the raw map:
LOOP_CLOSURE=0 SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh

# force a particular FAST-LIO2 workspace (must contain devel/setup.bash and
# devel/lib/fast_lio/fastlio_mapping)
FASTLIO_WS=~/another_ws SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh

# attach the exporter to FAST-LIO2 (or any other backend) you launched yourself
SLAM_BACKEND=external SLAM_NAME=fast-lio2 ./scripts/start_slam.sh
```

Every bridge and SLAM node auto-detects its topics, so Mid-360
(`/mid360/livox/lidar`), legacy Livox (`/livox/lidar`) and Ouster bags need no
arguments. Override with `TOPIC=`, `LIDAR_TOPIC=`, `IMU_TOPIC=`.

### 13.2.1 Using a different dataset

Anything that publishes `sensor_msgs/PointCloud2` works — the topic name does
not have to be on any list:

```bash
./scripts/start_all.sh /workspace/datasets/demo1.bag
```

Topic resolution is layered, so an unfamiliar or partly-renamed recording still
runs without configuration:

1. `~topic` / `~lidar_topic` / `LIDAR_TOPIC` if you set one (tried first, but
   not exclusive — a stale value cannot make the node deaf).
2. A built-in candidate list: `/livox/lidar`, `/livox/lidar_custom`,
   `/livox/lidar_raw`, `/livox/points`, `/livox/lidar_front|left|right|1|2`,
   `/mid360/livox/lidar`, `/mid360/lidar`, `/avia/livox/lidar`,
   `/horizon/livox/lidar`, `/ouster/points`, `/os_cloud_node/points`,
   `/velodyne_points`, `/hesai/points`, `/rslidar_points`,
   `/lslidar_point_cloud`, `/points`, `/points_raw`, `/lidar_points`,
   `/cloud`, `/scan_cloud`, `/sensor_points`.
3. Any topic whose name contains `livox`, `mid360`, `lidar`, `velodyne`,
   `ouster`, `hesai`, `rslidar`, `scan`, `points` or `cloud`.
4. Any remaining `sensor_msgs/PointCloud2` topic.

All candidates are subscribed at once and the node **locks onto the first one
that actually delivers frames**; a topic that is registered but silent (a dead
publisher, a leftover parameter) is ignored. If a bag carries several LiDARs,
the better-ranked topic takes over within the first 5 frames and the rest are
dropped. IMU topics resolve the same way (`/livox/imu`, `/mid360/livox/imu`,
`/imu`, `/imu/data`, `/imu/data_raw`, `/imu_raw`, `/ouster/imu`, `/vn100/imu`,
…); an IMU is optional — without one the odometry runs LiDAR-only.

`play_bag.sh` also adapts: it replays every `sensor_msgs/PointCloud2` and
`sensor_msgs/Imu` topic it finds in the bag (not a fixed list), and replays the
whole bag if it finds none. Set `BAG_TOPICS="/a /b"` to override.

The cloud is parsed from its real `PointField` layout, so `x,y,z,intensity`,
`x,y,z,rgb` (Velodyne-style packed colour, used as intensity) and float64
variants all work. Dense sensors are handled too: frames above ~12k points are
decimated for SLAM (`process_stride=0`, automatic) while the LIVE view keeps
the full cloud — a 167k-point/frame bag still runs at ~10 fps.

### 13.3 Configuration

| Variable | Default | Meaning |
|---|---|---|
| `SLAM_BACKEND` | `builtin` | `builtin`, `fastlio2` or `external` |
| `FASTLIO_WS` | auto | explicit workspace for `fastlio2`; default tries this checkout's `slam_ws`, then `~/mx_ws`, `~/ws_livox`, then any other workspace under `$HOME` with a built `fast_lio/fastlio_mapping` |
| `SLAM_NAME` | = backend | label shown in the dashboard |
| `DESKEW` | `1` | per-point motion compensation |
| `DEM_RESOLUTION` | `0.5` | DEM cell size (m) |
| `LIDAR_DEM_DIR` | `/tmp/lidar_dem` | exports directory |
| `LIDAR_BAG_DIR` | `~/sensor_recording` | root a bare `--file` picks the newest dated folder from |
| `LIVOX_IP` | `10.77.77.193` | MID-360S address used by `--live` |
| `LIVOX_HOST_IP` | `10.77.77.5` | host address on the LiDAR Ethernet link |
| `LIVOX_HOST_CIDR` | `10.77.77.5/24` | full host address/prefix when it is not a /24 |
| `LIVOX_IFACE` | auto | Ethernet interface used by `--live` (`enp0s31f6` here) |
| `LIVOX_SETUP_NET` | `1` | `0` skips the IP/ping setup in `start_live.sh` |
| `LIVOX_NM_UNMANAGE` | `1` | `0` leaves NetworkManager managing the LiDAR interface |
| `LIVOX_READY_TIMEOUT` | `25` | seconds `start_live.sh` waits for a real `/livox/lidar` frame |
| `LIVOX_READY_CHECK` | `1` | `0` disables the frame-readiness report |
| `LIVOX_START_DRIVER` | `1` | `0` reuses an already-running Livox driver |
| `LIDAR_FOLLOW` | auto | `1` stream clips as they arrive, `0` always stitch |
| `LIDAR_FOLLOW_IDLE` | `30` | follow mode ends after this many s without a new clip |
| `LIDAR_FOLLOW_WINDOW` | `120` | a clip newer than this selects follow mode automatically |
| `LIDAR_STITCH_GAP` | `0.02` | seam (s) between two clips in the stitched bag |
| `LIDAR_STITCH_CACHE` | `/tmp/lidar_stitch` | where the stitched session bag is cached |
| `BAG_STITCH` | `1` | `0` plays clips one by one instead of stitching them |
| `LIDAR_PDAL_BIN` | auto | explicit `pdal` binary |

Odometry tuning is exposed as private ROS params: `~voxel_size` (0.35),
`~map_voxel` (0.5), `~max_iterations` (12), `~max_correspondence` (1.0),
`~max_map_points` (250,000), `~process_stride`, `~deskew`.

DEM parameters: `--resolution`, `--tile-size` (20 m accumulation),
`--batch-points`, `--max-pending-points`, `--max-halo-points`,
`--export-interval`, and the SMRF set `--smrf-cell/slope/threshold/window`.

### 13.4 How the DEM is produced

1. The exporter voxel-downsamples the registered cloud per 20 m tile and sends
   only *new* points to the backend (loopback tcp 8766), so the browser never
   receives the whole map per frame.
2. `webapp/dem_service.py` reads the same stream over loopback HTTP
   (`/internal/map/stream`), accumulates points per 20 m tile, and classifies
   ground with **PDAL** `filters.smrf` → `filters.range Classification[2:2]`.
   Only the centre tile is committed; its 3×3 neighbourhood acts as a halo so
   tile borders classify consistently.
3. Ground returns are aggregated to the **lowest** z per cell. Cells with no
   ground return stay `NoData` (NaN on the wire, `-9999` in exports) — the
   service never interpolates or invents elevations.
4. Updates are sent as `LVD1` FULL (extent changed) or PATCH rectangles
   (0.5 s throttle); a rejected PATCH returns HTTP 409 and the service resends
   a FULL grid, so a backend restart cannot wedge the DEM.
5. Tiles that stop growing are flushed after 8 s, so thin areas are not stuck
   waiting for a full batch.

If PDAL is missing, a numpy morphological filter (minimum surface + slope
tolerance) is used instead; the dashboard reports which classifier ran.

**All coordinates are local metres in the SLAM map frame.** There is no CRS,
no georeferencing, no GPS/NMEA and no PTP anywhere in this pipeline.

### 13.5 Exports (local coordinates only)

Written to `$LIDAR_DEM_DIR` (`/tmp/lidar_dem` by default):

| File | Content |
|---|---|
| `current.tif` | GeoTIFF, `output_type=min`, `nodata=-9999`, cell size = `--resolution` |
| `ground_points.pcd` | classified ground returns (ASCII PCD) |
| `dem_meta.json` | origin, extent, resolution, elevation range, classifier, counts |

The files carry no projection: the dashboard and the JSON state explicitly
that X/Y are relative metres from the map origin. Loading them into QGIS/GDAL
requires the user to declare a local CRS deliberately.

### 13.6 Verification performed

All of the following was run on this machine (Ubuntu 18.04, ROS Melodic,
Python 2.7 / 3.6.9, `OutdoorRoad_cut1.bag`, 3.1 GB, 453 frames).

- **Odometry offline** (`tools/odometry_eval.py`): 453 frames at 41.7 fps
  offline / 10.07 Hz real time, **0 rejected frames**, path 49.9 m with 28.2 m
  net displacement.
- **Repeatability**: the same scan fed 30× drifts **1.3 mm** — the ICP does not
  accumulate error on stationary data.
- **Live node**: `lidar_odometry.py` ran at 10.07 Hz against the bag with
  `_lidar_topic:=/mid360/livox/lidar _imu_topic:=/mid360/livox/imu`.
- **Point-cloud bridge**: `/mid360/livox/lidar` auto-detected, 10.18 fps,
  20,064 points/frame.
- **Full one-command run** (`NO_TUNNEL=1 ./scripts/start_all.sh --bag`):
  cloud 10.18 fps / 20,064 pts, map **568,665 points / 169 tiles**,
  trajectory **445 points**, backend label `builtin`, DEM `has_grid: true`,
  grid 128×139 @ 0.5 m, `error: null`, all three exports present.
- **Larger replay**: map 800k+ voxel points / 160+ tiles, trajectory 400+
  points, DEM grid ~170×170 cells @ 0.5 m, elevation span −6.0…1.6 m.
- **Ground classifier sanity check**: PDAL kept 85% of true ground returns and
  **0%** of the +1.5…3 m above-ground layer.
- **`current.tif`**: valid classic little-endian GeoTIFF (`II*` magic,
  205 KB); PDAL 1.6 has no `readers.gdal`, so it was validated by TIFF header
  and cell-by-cell comparison against the grid in memory.
- **Bugs found by these runs and fixed**: `_match_ground` marking every point
  as ground (elevations up to 54 m); numpy 1.13 `savetxt` failure on an open
  float handle (now binary PLY plus a temp-file spill); grid-growth tuple
  crash in the DEM loop; DEM PATCH wedging permanently after a lost FULL grid
  (now HTTP 409 → resend FULL).
- `python2 -m py_compile` / `python3 -m py_compile` clean on every script, and
  `bash -n` clean on every shell script. No pytest suite exists in this repo.

#### A second dataset with a completely different layout

`/workspace/datasets/demo1.bag` — 10 s, 101 frames, **167,616 points/frame**,
fields `x,y,z,rgb` (no `intensity`, no per-point `timestamp`), single topic
`/livox/lidar`, **no IMU**, 32-byte point step:

| Quantity | Result |
|---|---|
| Topic resolution | locked onto `/livox/lidar` (packed `rgb` used as intensity) |
| Live cloud | 10.04 fps, 152,400–169,200 points/frame |
| SLAM rate | 9.5 frames/s offline (`tools/odometry_eval.py`), 101 frames, 0 rejected |
| Trajectory | 188.2 m path, 188.1 m net, 97% inliers |
| Global map | 1.07M points over 644 tiles, 169 trajectory points |
| DEM | `has_grid: true`, 1180×168 cells, 12,159 ground points, `error: null` |
| Exports | `current.tif`, `ground_points.pcd`, `dem_meta.json` written |

No IMU means no deskew and no gyro prior for this bag; the odometry still
tracks the 68 km/h drive without a rejected frame. Two bugs were found by this
run and fixed: the point-field `dtype` builder rejected **every** frame on a
cloud without an `intensity` field (see the fix notes below), and the bundled
ICP ran at 1.6 fps on 167k-point frames until automatic decimation was added.

### 13.7 Known limitations

- The bundled odometry has no loop closure, so `GLOBAL MAP` drifts on long
  loops; use FAST-LIO2 for production mapping.
- The FAST-LIO2 loop-closure back end only corrects the map when a revisited
  keyframe passes ICP checks. It cannot fix a carry between disjoint areas with
  no overlap, a lost track, wrong LiDAR/IMU extrinsics/time sync, or a false
  loop; tune `lc_*` parameters in `mid360_slam_web.launch` if needed.
- `/gnss_pose` in `OutdoorRoad_cut1.bag` is static (≈1e-7 m between messages),
  so trajectory accuracy in this repo is **not** verified against ground truth.
- SMRF runs per tile batch with a 3×3 halo, not globally, so tile seams can
  differ slightly on steep terrain.
- GeoTIFF export rewrites the whole raster every 20 s; on very large maps that
  is the slowest part of the worker (it never blocks the dashboard).
- The map is held in memory (export defaults to a 1.5M ground-point buffer and
  bounded pending tiles); nothing is persisted to disk beyond the exports.
- The Cloudflare Quick Tunnel auto-start path was **not** exercised during these
  runs (`cloudflared` is not installed on this machine); sections 8.1 and 13.2
  describe the expected behaviour, and `NO_TUNNEL=1` was used for verification.
- SLAM decimates dense frames to ~12,000 points (`target_points_per_frame` in
  `slam_core.py`) to stay real time; the LIVE view always gets the full cloud.
  Raise it for denser maps at the cost of frame rate.
- A bag with several LiDARs registers all of them; the node picks the
  best-ranked one within the first 5 frames. Set `LIDAR_TOPIC` / `TOPIC` to
  force a specific sensor.
