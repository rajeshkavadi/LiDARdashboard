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
that are not part of this repository. The patch has not been applied or built
on the Jetson Nano.
