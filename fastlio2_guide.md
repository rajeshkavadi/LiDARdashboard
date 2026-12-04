# FAST-LIO2 guide — install inside this project and launch with the web dashboard

Target machine: **Jetson Nano (aarch64 / ARM64), Ubuntu 18.04, ROS Melodic**.
Everything below builds and runs **inside this repository**; nothing is installed
system-wide except ordinary `apt` packages.

> Status of this document: it is a procedure for the Nano, written against this
> checkout. It was **not** executed end-to-end on the Nano — no arm64 board or
> Livox sensor is attached to the machine this file was written on. Repo facts
> checked here are marked ✅; anything involving the board, the sensor or the
> network is unverified by definition.

---

## 1. What already exists in this repo

| Path | What it is | State |
|---|---|---|
| `slam_ws/src/FAST_LIO/` | FAST-LIO2 source (package `fast_lio`, node `fastlio_mapping`) + `config/mid360.yaml` + `launch/mapping_mid360.launch` ✅ | source present |
| `slam_ws/src/livox_ros_driver/` | **only the message definitions** (`CustomMsg`, `CustomPoint`, `package.xml`, `CMakeLists.txt`) — *not* the sensor driver ✅ | messages only |
| `slam_ws/src/lidar_slam_bridge/` | the web exporter (`slam_web_bridge.py`), the PointCloud2→CustomMsg adapter (`livox_pc2_to_custom.py`), and the FAST-LIO2 web launch ✅ | present |
| `slam_ws/src/lidar_slam_bridge/config/mid360_web.yaml` | Mid-360 FAST-LIO2 config for the web path (`pcd_save_en: false`) ✅ | present |
| `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch` | converter + `laserMapping` + exporter, all in one ✅ | present |
| `slam_ws/devel/lib/fast_lio/fastlio_mapping` | the FAST-LIO2 binary | ❌ **missing** — must be built |
| `slam_ws/build/`, `slam_ws/devel/` | **x86_64** catkin artefacts committed to git | ❌ unusable on ARM |

So on the Nano you are missing exactly two things:

1. the Livox **driver** that publishes `/livox/lidar` and `/livox/imu`
   (`slam_ws/src/livox_ros_driver` only provides message types), and
2. the **FAST-LIO2 build** for aarch64.

---

## 2. Check the machine

```bash
uname -m                     # must print aarch64
lsb_release -ds              # Ubuntu 18.04.x LTS
echo $ROS_DISTRO             # melodic (after sourcing /opt/ros/melodic/setup.bash)
free -h                      # Nano has ~4 GB; see the swap note in step 5
```

If `ROS_DISTRO` is empty, source ROS in every terminal used below:

```bash
source /opt/ros/melodic/setup.bash
```

---

## 3. System dependencies (apt)

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git \
  ros-melodic-pcl-ros ros-melodic-eigen-conversions ros-melodic-tf \
  ros-melodic-rviz \
  libeigen3-dev libpcl-dev libboost-all-dev libusb-1.0-0-dev \
  python-numpy python-scipy
```

`python-scipy` is only needed by the bundled fallback odometry, but installing it
keeps `start_slam.sh` quiet. RViz is optional — on a Nano you normally **do not**
run it (see `optimization.md`).

The web dashboard itself is Python 3; install its pinned dependencies from the
repository root (Three.js is vendored, so this needs no internet on the browser
side):

```bash
cd <this-repo>
python3 -m pip install --user -r requirements.txt
```

---

## 4. Install the Livox driver (the sensor side)

The Mid-360 needs Livox's SDK2 and a ROS driver. Use **livox_ros_driver2**; do
**not** clone the old `livox_ros_driver` v1 into `slam_ws/src`, because this repo
already contains a package with that exact name (the message definitions) and the
two would collide.

### 4.1 Livox-SDK2

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git ~/Livox-SDK2
cd ~/Livox-SDK2
mkdir -p build && cd build
cmake .. && make -j2
sudo make install
sudo ldconfig
```

### 4.2 livox_ros_driver2 into this workspace

```bash
cd <this-repo>/slam_ws/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
```

**Do not run the driver's `build.sh` inside this workspace.** It does
`rm -rf ../../build ../../devel` and deletes `../CMakeLists.txt`, which in this
layout is `slam_ws/src/CMakeLists.txt` (the catkin top-level file) — it would
break the workspace. Instead, select the ROS 1 package manifest by hand and
build the workspace normally (step 5):

```bash
cd <this-repo>/slam_ws/src/livox_ros_driver2
cp -f package_ROS1.xml package.xml
```

Configure the sensor IPs for your network in
`slam_ws/src/livox_ros_driver2/config/MID360_config.json` (host IP, LiDAR IP,
`cmd_data_port`, `push_msg_port`, `point_data_port`, `imu_data_port`). The default
file already contains the standard `192.168.1.1xx` Mid-360 layout; change the
`host_ip` entries (`192.168.1.5` in the sample) to the Nano's address on the
LiDAR network.

---

## 5. Build FAST-LIO2 in this workspace (aarch64)

The committed `slam_ws/build` and `slam_ws/devel` are x86_64 and catkin will
happily reuse the stale `CMakeCache.txt`, producing link errors or an
`Illegal instruction` at runtime. **Move them aside** (do not delete: they are
tracked in git and belong to the PC):

```bash
cd <this-repo>/slam_ws
mv build build.x86_64 2>/dev/null || true
mv devel devel.x86_64 2>/dev/null || true
```

Build:

```bash
cd <this-repo>/slam_ws
source /opt/ros/melodic/setup.bash
catkin_make -DROS_EDITION=ROS1 -DCMAKE_BUILD_TYPE=Release -j2
source devel/setup.bash
```

Notes for the Nano:

- `-j2` is deliberate; `-j4` on a 4 GB Nano often gets OOM-killed while compiling
  PCL/Eigen-heavy translation units. If it still dies, add swap first:
  ```bash
  sudo fallocate -l 2G /swapfile && sudo chmod 600 /swapfile
  sudo mkswap /swapfile && sudo swapon /swapfile
  ```
  then rebuild with `catkin_make -j1`.
- If CMake fails at `find_package(PythonLibs REQUIRED)`, install `python-dev`
  (FAST-LIO2 only needs the headers for `matplotlibcpp.h`).
- Expected result:
  ```bash
  ls -l devel/lib/fast_lio/fastlio_mapping
  file devel/lib/fast_lio/fastlio_mapping     # must say ARM aarch64
  ```
- The repo's `CMakeLists.txt` sets `CMAKE_BUILD_TYPE "Debug"` at the top and then
  forces `-O3`; passing `-DCMAKE_BUILD_TYPE=Release` gives you a smaller, faster
  binary anyway. See `optimization.md` §3.4 for the exact edit if you want to fix
  this permanently.

`livox_ros_driver2` builds in the same `catkin_make` run because it was placed in
`slam_ws/src` with `package.xml` copied from `package_ROS1.xml` (step 4.2). It has
its own messages, so it does not clash with the repo's `livox_ros_driver` message
package that FAST-LIO2 depends on. `-DROS_EDITION=ROS1` is what the driver's own
`build.sh` passes.

**Do not commit the aarch64 `build/`/`devel/`.** After building, `git status`
will show many modified files under `slam_ws/`; leave them uncommitted, or on the
PC restore the x86 artefacts with
`git checkout -- slam_ws/build slam_ws/devel`.

---

## 6. Start the Livox driver and check its output

The driver ships two launch files per sensor, and which one you use **is** the
choice between Path A and Path B below:

| Launch file (in `launch_ROS1/`) | `xfer_format` | Publishes | Use with |
|---|---|---|---|
| `rviz_MID360.launch` | 0 | `sensor_msgs/PointCloud2` (`x,y,z,reflectivity,tag,line,timestamp`) | **Path A** |
| `msg_MID360.launch` | 1 | `livox_ros_driver2/CustomMsg` | **Path B** |

Start it without RViz (RViz on a Nano is expensive):

```bash
source /opt/ros/melodic/setup.bash
source <this-repo>/slam_ws/devel/setup.bash

# Path A driver:
roslaunch livox_ros_driver2 rviz_MID360.launch rviz_enable:=false
# Path B driver:
roslaunch livox_ros_driver2 msg_MID360.launch
```

If `roslaunch` cannot find the file, give the explicit path:
`roslaunch livox_ros_driver2 launch_ROS1/rviz_MID360.launch rviz_enable:=false`.

In another terminal:

```bash
rostopic hz /livox/lidar        # ~10 Hz
rostopic hz /livox/imu          # ~200 Hz
rostopic info /livox/lidar | grep -E 'Type|Publishers'
```

What the type tells you decides which path you take in step 7:

| `/livox/lidar` type | Meaning | Path |
|---|---|---|
| `sensor_msgs/PointCloud2` | driver emits a point cloud; check the fields | **A** (project web path) |
| `livox_ros_driver2/CustomMsg` (or `livox_ros_driver/CustomMsg`) | driver already emits FAST-LIO2's native format | **B** (skip the converter) |

For Path A, check the per-point `timestamp` field the converter needs:

```bash
rostopic echo -n1 /livox/lidar/fields
```

The adapter `livox_pc2_to_custom.py` requires `x, y, z, timestamp` (absolute
nanoseconds) and **refuses to publish** without them instead of inventing
timing. `rviz_MID360.launch` (`xfer_format 0`) publishes exactly that. If the
`timestamp` field is missing on your driver version, use Path B
(`msg_MID360.launch`) instead of patching the converter.

---

## 7. Launch FAST-LIO2 with the web dashboard

The dashboard is fed by `slam_web_bridge.py` on TCP 8766. There are two ways to
get FAST-LIO2 in front of it.

### Path A — `mid360_slam_web.launch` (recommended for PointCloud2)

Starts three nodes in one launch: the PointCloud2→CustomMsg converter, FAST-LIO2
(`laserMapping`), and the exporter pre-wired to `/Odometry` + `/cloud_registered`.

```bash
# terminal 1 — everything except SLAM (web backend, live bridge, DEM, roscore)
NO_SLAM=1 ./scripts/start_all.sh

# terminal 2 — FAST-LIO2 + converter + exporter
source /opt/ros/melodic/setup.bash
source slam_ws/devel/setup.bash
roslaunch lidar_slam_bridge mid360_slam_web.launch input_topic:=/livox/lidar
```

Or let `start_slam.sh` choose the workspace and start the same launch:

```bash
SLAM_BACKEND=fastlio2 ./scripts/start_slam.sh
```

It uses `slam_ws/devel/lib/fast_lio/fastlio_mapping` from this checkout when that
build exists, then `~/mx_ws/devel` (the Nano's working ARM build), then
`~/ws_livox/devel`. Set `FASTLIO_WS=/path/to/ws` to force another workspace. Set
`LIDAR_TOPIC=/your/topic` in the environment when the driver topic is not
`/livox/lidar`; it is forwarded as the launch's `input_topic`.

Some FAST-LIO2 builds use `livox_ros_driver/CustomMsg` and others (including the
Nano's `~/mx_ws` build) are patched for `livox_ros_driver2/CustomMsg`.
`start_slam.sh` inspects the selected binary and passes the matching
`custom_msg_pkg:=...` to the converter automatically, so both builds work. For
a manual launch, pass it yourself:

```bash
roslaunch lidar_slam_bridge mid360_slam_web.launch \
  custom_msg_pkg:=livox_ros_driver2
```

Wait until `start_all.sh` prints the dashboard URL before starting terminal 2 —
that means `roscore` is up and `roslaunch` will find a master.

`input_topic` is `/livox/lidar` for a single Mid-360. If your driver publishes
under another name (multi-LiDAR setups often get `/livox/lidar_<ip>`), pass it:

```bash
roslaunch lidar_slam_bridge mid360_slam_web.launch input_topic:=/livox/lidar_192_168_1_1xx
```

Optional launch arguments: `map_port:=8766`, `backend_name:=fastlio2`,
`tile_size:=20.0`, `voxel_size:=0.15`, `max_voxels:=2000000`,
`custom_topic:=/livox/lidar_custom`, `custom_msg_pkg:=livox_ros_driver`
(or `livox_ros_driver2`).

### Path B — native CustomMsg (lowest CPU on the Nano)

If the driver publishes `CustomMsg` (`msg_MID360.launch`), do **not** run the
converter (it subscribes `PointCloud2` and would just log errors). Run FAST-LIO2
directly and start the exporter separately:

```bash
# terminal 1
editor slam_ws/src/FAST_LIO/config/mid360.yaml
#   pcd_save/pcd_save_en: false     (otherwise every scan is written to PCD/)
#   publish/path_en: true           (optional, /path for RViz)
#   common/lid_topic: "/livox/lidar"
#   common/imu_topic:  "/livox/imu"

roslaunch fast_lio mapping_mid360.launch rviz:=false
```

`pcd_save_en: true` in the shipped config writes PCD files into
`slam_ws/src/FAST_LIO/PCD/`; on a Nano's SD card that fills the disk quickly.

Then the exporter (it auto-detects `/Odometry` + `/cloud_registered`, waiting up
to 120 s for them):

```bash
# terminal 2
SLAM_BACKEND=external SLAM_NAME=fast-lio2 ./scripts/start_slam.sh
```

`start_slam.sh` with `SLAM_BACKEND=external` starts **only**
`slam_web_bridge.py` — it does not launch FAST-LIO2, exactly as needed here.

> Always pass `NO_SLAM=1` to `start_all.sh` when you launch FAST-LIO2 yourself.
> Without it, `start_all.sh` also starts the bundled ICP odometry, which publishes
> a second `/Odometry` and confuses the exporter.

---

## 8. Verify the stack

```bash
rostopic hz /Odometry            # ~10 Hz from FAST-LIO2
rostopic hz /cloud_registered    # ~10 Hz registered scan
rostopic echo -n1 /Odometry/pose/pose/position
curl -s http://127.0.0.1:5000/api/status | python3 -m json.tool | head -40
```

Open `http://<nano-ip>:5000/` (or the Cloudflare URL) and check:

1. **LIVE** tab: the raw cloud moves with the sensor (this is `ros_bridge`, not
   FAST-LIO2 — if LIVE is dead, check the live bridge, not SLAM).
2. **GLOBAL MAP** tab: the map grows and the trajectory line follows the sensor;
   the HUD backend label should read `fast-lio2` (the `SLAM_NAME` you passed).
3. `/api/status` reports `slam.connected: true`, `slam.status: "mapping"` and a
   rising `map.points` / `map.trajectory_points`.

For a bag instead of a live sensor (useful to validate the build on the Nano
without the LiDAR on the network):

```bash
# terminal 1 — no SLAM from start_all; the launch below provides it
NO_TUNNEL=1 NO_SLAM=1 ./scripts/start_all.sh --bag

# terminal 2 — Path A or Path B launch from section 7
```

---

## 9. Nano-specific FAST-LIO2 tuning

Edit `slam_ws/src/lidar_slam_bridge/config/mid360_web.yaml` (Path A) or
`slam_ws/src/FAST_LIO/config/mid360.yaml` (Path B).

| Parameter | Shipped | Nano suggestion | Effect |
|---|---|---|---|
| `preprocess.point_filter_num` | 3 | **4–6** | Fewer points into the ESIKF; the single biggest CPU saving. |
| `filter_size_surf` (launch) | 0.3 / 0.5 | **0.4–0.5** | Smaller local map, faster neighbour queries. |
| `filter_size_map` (launch) | 0.3 / 0.5 | **0.5** | Fewer map points in the ikd-Tree. |
| `max_iteration` (launch) | 3 | **2** | One fewer ESIKF iteration per scan. |
| `cube_side_length` | 1000 | **200** | Smaller active cube → smaller tree, less RAM. |
| `publish.dense_publish_en` | true | **false** | `/cloud_registered` carries fewer points; less exporter work. |
| `publish.scan_bodyframe_pub_en` | true/false | **false** | Saves one full cloud copy per scan (the web exporter does not use it). |
| `pcd_save_en` | true (Path B config) | **false** | No PCD writes to the SD card. |
| `preprocess.blind` | 0.5 | keep | Points closer than this are dropped anyway. |

The IMU↔LiDAR extrinsics in both configs are already set for the Mid-360
(`extrinsic_T: [-0.011, -0.02329, 0.04412]`, identity rotation). **Do not change
them** unless you re-measure your mount; a wrong `extrinsic_R` looks exactly like
a drifting map.

---

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `RLException: [fastlio_mapping] is neither a launch file ... nor a node` | Workspace not built, or `slam_ws/devel/setup.bash` not sourced in that terminal. |
| `ModuleNotFoundError: No module named 'Queue'`, or the converter dies under the venv | An activated Python 3 venv put its `python` first on `PATH`, so a ROS node with `#!/usr/bin/env python` started under Python 3. The ROS Melodic scripts now use `#!/usr/bin/env python2`; pull the current checkout if you have an older copy. |
| Webapp dies with `Illegal instruction` on the Nano | OpenBLAS guessed the wrong ARM core. `export OPENBLAS_CORETYPE=ARMV8`; `start_all.sh`/`start_slam.sh` now set it automatically on `aarch64`/`arm64`. |
| `import livox_ros_driver` fails, or FAST-LIO2 ignores `/livox/lidar_custom` | The converter is publishing the other message package. `start_slam.sh` detects it from the binary; for a manual launch pass `custom_msg_pkg:=livox_ros_driver2` (or `livox_ros_driver`). |
| FAST-LIO2 launch picks the wrong workspace | The resolver tries `slam_ws`, `~/mx_ws`, then `~/ws_livox`; force one with `FASTLIO_WS=/path/to/ws`. |
| `RLException: [rviz_MID360.launch] is neither a launch file ...` | The driver launch files live in `launch_ROS1/`; use `roslaunch livox_ros_driver2 launch_ROS1/rviz_MID360.launch rviz_enable:=false`. |
| `livox_ros_driver2` fails to configure (`package.xml` is for ROS 2) | It was not built with the ROS 1 manifest: `cp -f package_ROS1.xml package.xml` in the package and rebuild (step 4.2/5). |
| `fastlio_mapping: cannot execute binary file` / `Illegal instruction` | The x86 `devel/` was reused. Move `build`/`devel` aside (step 5) and rebuild. |
| `[livox_pc2_to_custom] refusing to publish: missing timestamp` | Driver is in CustomMsg mode, or its PointCloud2 lacks the `timestamp` field. Use Path B, or switch the driver's `xfer_format`. |
| `roslaunch` starts, no `/Odometry` | Check the driver topics and that `lid_topic`/`imu_topic` match. FAST-LIO2 needs **both** LiDAR and IMU; with no IMU it never initialises. |
| `/Odometry` publishes but the map is empty in the browser | Exporter started before ROS was ready, or the dashboard's SLAM socket (8766) is down. Restart the exporter; it retries for `~topic_wait_s` (120 s). |
| `GLOBAL MAP` drifts / spirals upward | Not a Nano problem — see the 2026-11-29 section of `context.md`. Replay one continuous timeline, and never `BAG_LOOP` while FAST-LIO2 stays alive. |
| `NaN` in the FAST-LIO2 console, pose flies away | IMU not calibrated / wrong axes, or extrinsics wrong. Check `rostopic echo /livox/imu` orientation and the accel signs. |
| Nano becomes unresponsive, `dmesg` shows OOM | Rebuild with `-j1`, add swap, and stop RViz. See `optimization.md`. |
| Build dies with `file truncated` on a `.o` | Interrupted compile. Remove zero-length objects and rebuild: `find build -name '*.o' -size 0 -delete`. |
| `PCD/` grows to gigabytes | `pcd_save_en: true`. Set it to `false` and delete `slam_ws/src/FAST_LIO/PCD/1`. |

---

## 11. Relationship to the rest of the docs

- `README.md` §13.1/§13.2 — backend contract and commands (generic SLAM entry).
- `context.md` — history, including why FAST_LIO_SLAM/SC-PGO was removed and why
  FAST-LIO2 is the chosen backend.
- `optimization.md` — what to change when the Nano cannot keep up.
