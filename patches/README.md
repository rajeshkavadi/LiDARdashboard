# Patches applied to external source trees

The FAST-LIO2 checkout lives at `slam_ws/src/FAST_LIO`, but it is **not a git
submodule of this repository** (no `.gitmodules` entry; `git submodule status`
reports "no submodule mapping"). Changes made directly inside that tree are
therefore invisible to this repo and cannot be reproduced from a clone. The
patches here are the tracked, reproducible form of those changes.

## `fast_lio_release.patch`

**What it changes.** `CMakeLists.txt` of hku-mars FAST_LIO hardcodes
`SET(CMAKE_BUILD_TYPE "Debug")` at the top, so `-DCMAKE_BUILD_TYPE=Release` is
silently ignored and `catkin_make -DCMAKE_BUILD_TYPE=Release` still produces a
debug build (assertions on, `-g`, no `-DNDEBUG`). The patch replaces that line
with "respect an explicit build type, default to Release".

**Source revision it applies to.** hku-mars/FAST_LIO commit `7cc4175`
("Support MARSIM simulator."), file `CMakeLists.txt` blob `5f91a33`. This is the
revision present in this checkout (`git -C slam_ws/src/FAST_LIO log -1`).

**Apply:**

```bash
cd slam_ws/src/FAST_LIO
git apply ../../../patches/fast_lio_release.patch     # or: patch -p1 < ../../../patches/fast_lio_release.patch
```

The patch was verified with `patch -p1 --dry-run` against a pristine copy of
`git show HEAD:CMakeLists.txt` from `7cc4175` and with `git apply --check
--reverse` against the working tree.

**Build in Release:**

```bash
cd slam_ws
source /opt/ros/melodic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

CMake 3.10 (Ubuntu 18.04) has no `-S/-B`, so it must be an in-tree
`catkin_make`; that is what the command above does.

**Verify the resulting binary really is Release:**

```bash
grep -E "CMAKE_BUILD_TYPE:STRING|CMAKE_CXX_FLAGS_RELEASE" slam_ws/build/CMakeCache.txt
# expect: CMAKE_BUILD_TYPE:STRING=Release
#         CMAKE_CXX_FLAGS_RELEASE:STRING=-O3 -DNDEBUG
strings slam_ws/devel/lib/fast_lio/fastlio_mapping | grep -c "assert"   # low/0
# and the build log lines contain: -O3 -DNDEBUG ... not -g
```

## `fastlio_queue_sizes.patch`

**What it changes.** Replaces the two hardcoded `200000` ROS subscriber queue
depths in `src/laserMapping.cpp` with two parameters,
`common/lid_queue_size` and `common/imu_queue_size` (both default 200000, i.e.
upstream behaviour unless a launch file overrides them). `start_slam.sh` adds:

* live mode -> `lidar_queue_size=3` (bounded RAM; ROS drops the *oldest* scans
  when the estimator falls behind, and the shortfall becomes visible);
* bag playback -> 200000 (every recorded scan can still be processed).

The IMU queue is separate and stays large; dropping IMU samples would corrupt
the pre-integration interval, not just lose a scan.

**Source revision it applies to.** hku-mars/FAST_LIO `7cc4175`, file
`src/laserMapping.cpp` blob `fc41408`. It touches only the parameter block and
the `nh.subscribe(...)` lines, so it applies on top of the Nano's
`livox_ros_driver2` namespace patch.

**Apply:**

```bash
cd slam_ws/src/FAST_LIO
git apply ../../../patches/fastlio_queue_sizes.patch   # or patch -p1 < ...
```

Then rebuild the node (Release) exactly as above. The launch file
`slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch` must also carry
the `lidar_queue_size` / `imu_queue_size` arguments (it does in this repo).

For a workspace outside this repository:

```bash
grep -E "CMAKE_BUILD_TYPE:STRING" ~/pdal_dem/fastlio_ws/build/CMakeCache.txt
```

**Which workspace the recorded Gate A replays used.** Both the 2026-12-09
`NO_DEM=1` replay and the 2026-12-09 `DSM enabled` replay log:

```
[slam] backend: FAST-LIO2 (workspace: /home/rajesh/pdal_dem/fastlio_ws)
[slam] FAST-LIO2 message package: livox_ros_driver
```

i.e. `~/pdal_dem/fastlio_ws`, **not** this checkout's `slam_ws` (whose
`devel/lib/fast_lio/` is empty). Its `CMakeCache.txt` says
`CMAKE_BUILD_TYPE:STRING=Release`, the source is FAST_LIO `7cc4175` **plus this
patch plus local modifications in `src/preprocess.cpp`/`src/preprocess.h`**
that are not part of this repository.

**2026-12-14:** this patch (and the one below) is now applied and built on the
Jetson Nano (`~/mx_ws`, `livox_ros_driver2`, Release).

## `fastlio_lidar_buffer_cap.patch`

**What it changes.** Adds `common/lidar_buffer_size` (default `0` = off) and a
cap on FAST-LIO2's internal pending-scan list (`lidar_buffer` in
`src/laserMapping.cpp`). That list is **not** the ROS subscriber queue: the
callbacks return as soon as a scan is preprocessed, so the queue rarely fills
while the list grows without limit. Measured on the Nano (2026-12-14): with
`lidar_queue_size=3` and no cap the map still fell **293 s** behind the sensor
and used 1,013 MB RSS; with a cap of 3 the lag stayed **≤ 0.4 s**, RSS was
434 MB, 72 % of scans were processed (28 % dropped), and the map covered the
whole 967 s bag. See `report_nano.md`.

When the list is full the node drops the **oldest** scan and logs
`lidar buffer full (N), dropping oldest scan; dropped M` (one line per 100).
IMU handling is untouched.

**Source revision it applies to.** Applies **on top of**
`fastlio_queue_sizes.patch` in the same tree (`src/laserMapping.cpp`).

**Apply and build:**

```bash
cd slam_ws/src/FAST_LIO
git apply ../../../patches/fastlio_queue_sizes.patch
git apply ../../../patches/fastlio_lidar_buffer_cap.patch
cd ../.. && catkin_make -DCMAKE_BUILD_TYPE=Release
```

The launch file passes `lidar_buffer_size:=...`, and `start_slam.sh` defaults it
to **3** in live mode and **0** (off) for bag playback; override with
`LIDAR_BUFFER_SIZE=<n>`. For a whole bag on a slow host use
`LIDAR_BUFFER_SIZE=3` (current map, some scans dropped) or `BAG_RATE=0.65`
(every scan, slower playback).
