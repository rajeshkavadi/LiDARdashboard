# Next Jetson Nano full-bag benchmark — procedure (prepared, not run)

Prepared 2026-12-14 on the laptop. **Nothing in this file has been executed on
the Nano.** The Nano was only read over SSH to confirm its power mode and to
collect configuration facts (see `nano_config_comparison.md`). No package,
service, config or clock setting on the Nano was changed.

The benchmark is automated by `tools/nano_bench_fullbag.sh`.

## Why this run is needed

The 06:49 UTC full-bag run measured **5,874 registered scans out of 9,600
delivered (6.15 Hz, 163 ms/scan)** while `/api/status` reported `dropped=0`,
`queue=0`. The scans were not skipped; they sat in FAST-LIO2's 200,000-message
subscriber queue (~1.38 GB of stale CustomMsg). The previous report could not
name the power mode of that run.

`journalctl -b` on the Nano now shows:

```
Dec 14 04:55:06 jtop: nvpmodel running in [1]5W - Default: 0
Dec 14 06:19:01 pkexec: nvidia: Executing command [USER=root]
                    [COMMAND=/usr/sbin/nvpmodel -m 0]
```

`-m 0` is MAXN, and there is no later `nvpmodel` record, so the 06:49 run **was
already in MAXN with all 4 cores online**. Therefore the 6.15 Hz was not a
low-power-mode artefact: it is full-stack contention and/or the Cloudflare
tunnel, which the controlled bench did not have. This benchmark isolates that.

## Preconditions

On the Nano, with the bag already on disk:

```bash
ssh nvidia@192.168.1.103
cd ~/sayooj/LiDARdashboard
nvpmodel -q                      # must print: NV Power Mode: MAXN
nproc                            # must print: 4
cat /sys/devices/system/cpu/online   # must print: 0-3
```

Do not run the benchmark in 5 W mode; the script refuses to start unless MAXN
is reported.

Cloudflare tunnel and any browser must be off. The script exports
`NO_TUNNEL=1` and starts no browser; close any dashboard tab on your laptop
before running it (a connected browser loads the Nano's Flask process).

Stop any existing stack first — the script aborts if `:5000` answers.

## Commands

```bash
# from the repo root on the Nano
bash tools/nano_bench_fullbag.sh

# with jetson_clocks applied (recommended for the "MAXN + clocks pinned" run)
APPLY_CLOCKS=1 bash tools/nano_bench_fullbag.sh

# explicit paths
REPO=$HOME/sayooj/LiDARdashboard \
BAG=$HOME/sayooj/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag \
bash tools/nano_bench_fullbag.sh
```

Optional knobs:

| env | default | meaning |
| --- | --- | --- |
| `APPLY_CLOCKS` | `0` | `1` runs `sudo -n jetson_clocks` before starting |
| `MAX_WALL_S` | `2400` | hard stop; 967 s bag + backlog drain + headroom |
| `STABLE_SAMPLES` | `3` | stop after 3 x 10 s with no new registered scans, once `rosbag play` has exited |

The script runs the normal user path:

```bash
NO_TUNNEL=1 SLAM_BACKEND=fastlio2 OPENBLAS_CORETYPE=ARMV8 \
  ./scripts/start_all.sh "<bag>"
```

and stops the process group it started at the end.

## What it records

Output directory: `logs/run_<YYYYmmdd_HHMMSS>/`

| file | contents |
| --- | --- |
| `env.txt` | date, host, arch, `nproc`, online CPUs, `nvpmodel -q`, governor, max frequency, bag size, git commit/branch, `free -m` |
| `samples.txt` | one line per 10 s: wall t, delivered frames, registered scans, registered per 10 s, that rate in Hz, `lag_s`, cloud fps, map points, trajectory points, DSM cells, FAST-LIO2 RSS, FAST-LIO2 swap, system swap, available RAM, SLAM status |
| `summary.txt` | final wall time, delivered, registered, throughput, mean scan cost, backlog scans, max lag, peak RSS, min available RAM, max swap |
| `run.log` | the whole `start_all.sh` output (converter `N frames` lines are the delivered count) |
| `status_last.json` | the last `/api/status` payload |

Definitions used:

* **delivered** — converter log `[livox_pc2_to_custom] N frames` (frames that
  reached FAST-LIO2 after the PointCloud2 → CustomMsg conversion).
* **registered** — rows in
  `<FAST-LIO2 workspace>/src/FAST_LIO/Log/mat_pre.txt`, resolved through
  `scripts/fastlio2_ws.sh` (Nano `~/mx_ws`). `mat_pre.txt` is truncated at
  start so the count belongs to this run.
* **throughput** — `registered_scans / wall_clock_seconds`. It is **not**
  derived from `mat_pre` timestamp spacing: those stamps are bag time, so they
  would report 10 Hz even while the estimator is minutes behind.
* **lag_s** — `newest /livox/lidar header stamp − newest /Odometry header
  stamp`, from the new `/api/status` field. This is the first run-level number
  that shows the backlog directly.
* **backlog** — `delivered − registered` at the end.

## How to read the result

| observation | meaning |
| --- | --- |
| `mat_pre` bag-time span < bag duration, **no `dt` gaps** | backlog: frames queued, estimator behind |
| `dt` gaps (0.2 s, 0.3 s, …) | frames actually skipped/dropped |
| `lag_s` rising steadily | estimator falling behind in real time |
| `lag_s` around 0.1 s while `registered` rises | keeping up |
| registered per 10 s ≈ 100 | 10 Hz, no backlog |
| registered per 10 s ≈ 60 | ~6 Hz, backlog growing |

Because the live-mode LiDAR queue is now bounded to 3, a live run that cannot
keep up will **drop old scans** and log the shortfall, instead of hoarding them.
Bag playback keeps the large queue, so this benchmark still measures the true
backlog (and drains it after the bag ends).

## If MAXN still measures below 10 Hz

Change one variable at a time and archive each `logs/run_*` directory:

1. **Playback speed** — `BAG_RATE=0.6 ./scripts/start_all.sh --bag <bag>` (or
   `BAG_RATE=0.6` with `play_bag.sh`). `0.6x` is a starting point, not a
   guaranteed optimum. With the queue bounded this turns "falling behind" into
   "keeping up with a slower stream".
2. **`point_filter_num` 3 → 4** — FAST-LIO2 keeps every Nth valid LiDAR
   point, so 4 keeps **3/4 of the points that 3 keeps (25 % fewer)**, which
   cuts the per-scan matching and ikd-Tree work proportionally. The cost is
   proportionally less geometric detail in the map (sparser walls/kerbs) —
   acceptable for a robot pose, not for a survey. Set it in
   `slam_ws/src/lidar_slam_bridge/config/mid360_web.yaml` (or the launch
   parameter) and rerun. Compare registered/10 s and trajectory error.
3. **ARM multithreading** — in `slam_ws/src/FAST_LIO/CMakeLists.txt` the
   `MP_EN`/`MP_PROC_NUM` branch is x86-only; aarch64 gets `MP_PROC_NUM=1` with
   no `MP_EN`. Code inspection: the parallel loop
   (`laserMapping.cpp`, `h_share_model`) writes only per-index slots
   (`point_selected_surf[i]`, `normvec->points[i]`, `res_last[i]`,
   `Nearest_Points[i]`) and reads the ikd-Tree through `Nearest_Search`, which
   is const-style and has its own rebuild mutex protocol; the
   `total_residual` accumulation and `laserCloudOri` packing happen in the
   following **serial** loop. So enabling OpenMP should be data-race free, but
   it still has to be built and measured — `find_package(OpenMP QUIET)` already
   adds the flags on aarch64, only `MP_EN`/`MP_PROC_NUM` are missing.
4. **`det_range` / `cube_side_length`** — in this code they are used only by
   `lasermap_fov_segment()` to decide when the local map cube must be
   re-centred (`MOV_THRESHOLD * DET_RANGE`, `cube_len`). `det_range` does **not**
   filter scan points by range; `cube_side_length` does not cap the ikd-Tree
   point count directly. Per-scan search cost can grow with the local map size,
   but these two values have not been shown to drive the Nano's cost. Change
   only if a run with a fixed queue shows scan cost growing over time.

**Acceptance for any optimisation:** trajectory (x, y, z) from the exported
`traj.csv` / `/api/map/export.trajectory` must stay within **0.2 m** of the
reference run over the common processed prefix (nearest-pose distance, report
median and p95). A speed-up that moves the trajectory more than that is not
accepted.
