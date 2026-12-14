# Laptop vs Jetson Nano FAST-LIO2 configuration comparison

Read-only comparison, 2026-12-14. The Nano was inspected over SSH
(`nvidia@192.168.1.103`); nothing was modified.

## Halves of the stack

| item | laptop | Nano |
| --- | --- | --- |
| dashboard repo | `/home/rajesh/rviz_web_app` @ `02d99c6` (`main`) + uncommitted working-tree changes | `~/sayooj/LiDARdashboard` @ `4b4df74` (`main`), clean |
| FAST-LIO2 workspace | `~/pdal_dem/fastlio_ws` | `~/mx_ws` |
| `FAST_LIO` git commit | `7cc4175de6f8ba2edf34bab02a42195b141027e9` | `7cc4175de6f8ba2edf34bab02a42195b141027e9` |
| message package | `livox_ros_driver` (`CustomMsg`) | `livox_ros_driver2` (`CustomMsg`) |
| build type | Release (`CMakeCache CMAKE_BUILD_TYPE=Release`) | Release (`CMakeCache CMAKE_BUILD_TYPE=Release`) |
| binary | 1,078,160 B x86-64 | 885,776 B aarch64 |
| `nproc` / online | 4 cores | **4 cores, `0-3` (MAXN)** |
| MP flags (effective) | `MP_EN`, `MP_PROC_NUM=2` (4 cores) | `MP_PROC_NUM=1`, **no `MP_EN`** (aarch64 branch) |

## Project configuration actually loaded

Both use `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch`, which
loads `slam_ws/src/lidar_slam_bridge/config/mid360_web.yaml`. That file is
**byte-identical** on both machines:

```
md5  248d2a51195018eecad32dd82e662e6e
```

So the effective parameters are the same on both:

| parameter | value | where |
| --- | --- | --- |
| `lid_topic` | `/livox/lidar_custom` | `mid360_web.yaml` |
| `imu_topic` | `/livox/imu` | `mid360_web.yaml` |
| `lidar_type` | 1 (Livox `CustomMsg`) | `mid360_web.yaml` |
| `scan_line` | 4 | `mid360_web.yaml` |
| `blind` | 0.5 m | `mid360_web.yaml` |
| `point_filter_num` | 3 | yaml + launch parameter |
| `det_range` | 100.0 m | `mid360_web.yaml` |
| `fov_degree` | 360 | `mid360_web.yaml` |
| `acc_cov`, `gyr_cov` | 0.1, 0.1 | `mid360_web.yaml` |
| `b_acc_cov`, `b_gyr_cov` | 0.0001, 0.0001 | `mid360_web.yaml` |
| `extrinsic_T` | `[-0.011, -0.02329, 0.04412]` | `mid360_web.yaml` |
| `extrinsic_R` | identity | `mid360_web.yaml` |
| `extrinsic_est_en` | false | `mid360_web.yaml` |
| `cube_side_length` | 1000 | launch parameter |
| `filter_size_surf` / `_map` | 0.3 / 0.3 | launch parameters |
| `max_iteration` | 3 | launch parameter |
| `feature_extract_enable` | 0 | launch parameter |
| `pcd_save_en` | false | `mid360_web.yaml` |
| `publish/scan_bodyframe_pub_en` | false | `mid360_web.yaml` |

`det_range` and `cube_side_length` are therefore **not** a difference between
the machines, so they cannot explain the laptop/Nano throughput gap.

## Source differences in FAST-LIO2 (same commit, different local patches)

Both checkouts carry the Release-build fix in `CMakeLists.txt` (upstream
`7cc4175` otherwise hardcodes `Debug`).

| file | laptop | Nano |
| --- | --- | --- |
| `CMakeLists.txt` | Release fix | Release fix + `livox_ros_driver2` component |
| `package.xml` | unmodified | `livox_ros_driver` → `livox_ros_driver2` |
| `src/laserMapping.cpp` | unmodified | `livox_ros_driver2::CustomMsg` namespace only |
| `src/preprocess.{h,cpp}` | `livox_ros_driver2`? **no** — `livox_ros_driver`, plus a new **MID360 PointCloud2 handler** (`lidar_type == 5`) | `livox_ros_driver2` namespace only |
| `src/IMU_Processing.hpp` | unmodified | unmodified |

The laptop's extra `mid360_handler` is **dead code for this pipeline**: the
launch sets `lidar_type: 1`, which calls `avia_handler` on the converter's
`CustomMsg`. So it cannot change the trajectory, but it is a real source
difference and must be preserved if that checkout is ever used with
`lidar_type: 5`.

The Nano's only functional source difference is the message package namespace,
required because its driver is `livox_ros_driver2`.

## Machine differences that do affect throughput

| item | laptop | Nano |
| --- | --- | --- |
| CPU | x86-64, 4 cores | ARM Cortex-A57, 4 cores in MAXN |
| OpenMP matching loop | `MP_EN`, 2 threads | single-threaded (`MP_EN` not defined) |
| RAM | 3.73 GB | 3.95 GB, swap in use (`kswapd0` seen) |
| storage | SSD | SD card (~5.28 MB/s bag read) |
| power mode during 06:49 run | n/a | **MAXN** (`nvpmodel -m 0` at 06:19, no later change) |

## Still to verify (supply these files if a deeper diff is needed)

The Nano files were readable over SSH, so this is optional. If the two builds
must be compared line by line:

1. `~/mx_ws/src/FAST_LIO/src/laserMapping.cpp` (full file, not the diff)
2. `~/mx_ws/src/FAST_LIO/src/preprocess.cpp`, `src/preprocess.h`
3. `~/mx_ws/src/FAST_LIO/CMakeLists.txt`, `package.xml`
4. `~/mx_ws/build/CMakeCache.txt` (effective compile flags) and
   `~/mx_ws/build/fast_lio/CMakeFiles/fastlio_mapping.dir/flags.make`
5. The Nano's deployed
   `~/sayooj/LiDARdashboard/slam_ws/src/lidar_slam_bridge/config/mid360_web.yaml`
   (md5 already matched), and `scripts/profiles/nano.env` if it exists.

Files 1–3 were inspected for this report; 4–5 only partially (cache type and
the yaml hash were confirmed, `flags.make` was not read).
