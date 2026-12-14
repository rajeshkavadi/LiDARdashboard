# Jetson Nano full-bag benchmark — report

Date: 2026-12-14. Measured on the Nano (`tegra-ubuntu`, 192.168.1.103), repo
`~/sayooj/LiDARdashboard`, FAST-LIO2 from `~/mx_ws` (`livox_ros_driver2`).
Bag: `recording_204159` (967.5 s, 9,675 `/livox/lidar`, 193,505 `/livox/imu`).
Stack: `NO_TUNNEL=1 SLAM_BACKEND=fastlio2 ./scripts/start_all.sh <bag>`, no
browser, loop closure off.

## 1. Summary

| run | FAST-LIO2 binary | LiDAR queue / buffer | bag rate | max `lag_s` | registered | wall | map covers bag | max RSS |
| --- | --- | --- | ---: | ---: | ---: | ---: | --- | ---: |
| A 08:40 | 11 Dec, upstream queues | 200000 / none | 1.0 | **239 s** | 4,863 (stopped at 739 s) | — | no | 897 MB |
| B 09:16 | new queue params | **3 / none** | 1.0 | **293 s** | 5,460 (stopped at 852 s) | — | no | 1,013 MB |
| C 09:36 | new queue params | **3 / 3** | 1.0 | **0.40 s** | 6,965 of 9,650 | 1,021 s | **yes** | 434 MB |
| D 10:17 | new queue params | **3 / 3** | **0.5** | **0.003 s** | **9,654 (every scan)** | 1,985 s | **yes** | 457 MB |

Run C is the full run at normal speed: the whole bag was mapped, the newest pose
was never more than 0.4 s behind the sensor, and RAM use halved. It processed
72 % of the scans; the other 28 % were dropped on purpose (see §4).

Run D is the same test with the bag played at half speed (`rosbag play -r 0.5`,
§10). It processed every scan and stayed current. It takes twice as long.

## 2. The main finding: the subscriber queue is not the backlog

Runs A and B both let the map fall minutes behind the sensor, even though run B
already had `lidar_queue_size=3`. The node confirmed it at startup:

```
[slam] queues: lidar=3 imu=200000 lidar_buffer=3
queue sizes: lidar=3 imu=200000 lidar_buffer=3
```

Cause: FAST-LIO2's LiDAR callback is cheap. It preprocesses the scan and pushes
it into its own internal list (`lidar_buffer`, an unbounded `deque` in
`src/laserMapping.cpp`) and returns. The ROS rabbit queue therefore almost never
fills, and a slow host accumulates every scan in that list instead. So the ROS
queue depth cannot bound staleness; the internal list is the real queue.

Run B proved it: `/livox/lidar_custom` was current (sequence 4652 at bag 465 s,
9.9 Hz) while `/cloud_registered` and `/Odometry` were 140 s old.

## 3. What was changed to fix it

1. `~/mx_ws/src/FAST_LIO/src/laserMapping.cpp` — two reviewed patches:
   - `patches/fastlio_queue_sizes.patch`: separate `common/lid_queue_size` and
     `common/imu_queue_size` (upstream hardcoded 200000 for both).
   - `patches/fastlio_lidar_buffer_cap.patch` (new today): cap on the internal
     pending-scan list (`common/lidar_buffer_size`). When the list is full the
     node drops the **oldest** scan and logs a warning. `0` keeps upstream
     behaviour (offline replay processes every scan).
2. Repo files updated on the Nano: `slam_ws/src/lidar_slam_bridge/launch/mid360_slam_web.launch`
   (new `lidar_buffer_size` argument), `scripts/start_slam.sh` (new
   `LIDAR_BUFFER_SIZE`, default 3 live / 0 bag, echoed in the startup line),
   `tools/nano_bench_fullbag.sh` (fixed the delivered-frame counter),
   `patches/fastlio_lidar_buffer_cap.patch`.
3. Both patches applied and `catkin_make -DCMAKE_BUILD_TYPE=Release -j4` run in
   `~/mx_ws` (09:07 and 09:34 UTC, both clean). Nothing else on the Nano was
   installed, upgraded or reconfigured. `nvpmodel` was not touched.

## 4. Run C — full bag, queue 3 + buffer 3

Bench summary (`logs/run_20261214_093618/summary.txt`):

```
wall_time_s            1021
delivered_scans        9650
registered_scans       6965
throughput_hz          6.822   (registered / wall)
mean_scan_cost_ms      146.6
backlog_scans          2685      (now = dropped, not queued)
max_lag_s              0.401
max_fastlio_rss_mb     434
min_available_ram_mb   1709
max_swap_used_mb       511
```

Details:

- **Dropped on purpose**: 2,701 scans (`dropping oldest scan; dropped 2701`,
  28 warning lines), plus 1 upstream `No point, skip this scan!`.
- **`mat_pre.txt`**: 6,965 rows spanning bag time **0.30 → 967.2 s**, median
  step 0.101 s, 2,697 gaps > 0.15 s (the dropped scans), **0 gaps > 0.5 s**.
  The map covers the whole recording; in run A the same file stopped at 587 s.
- **Estimator stays current**: `lag_s` max 0.40 s, mean 0.20 s, final −0.10 s.
  `pose_age_s` 0.097 s. The 1.0 s warning threshold was never reached, so the
  dashboard `LAGGING` badge would have stayed off (it would show in runs A/B).
- **Map**: 1,788,447 points, 140 tiles, 3,914 trajectory points, 177.1 m path,
  `dropped_points: 0`.
- **DSM**: 15,784 cells, 289 batches, `error: null`, resolution 0.5 m.
- **Live cloud**: 10.07 fps, 20,064 points/frame, stamp current.
- **Throughput rose over the run**: 5.8 Hz at 09:42 → 9.5 Hz at 09:50. It is
  not a constant 6.8 Hz; the mean includes the slower middle part.

## 5. Runs A and B — where the staleness came from

| | A (200000 / none) | B (3 / none) |
| --- | --- | --- |
| samples | 70 (t = 21…739 s) | 80 (t = 20…852 s) |
| mean registered rate | 6.70 Hz | 6.50 Hz |
| max `lag_s` | 239.4 s | 292.8 s |
| mean `lag_s` | 104.9 s | 127.8 s |
| max FAST-LIO2 RSS | 897 MB | 1,013 MB |
| min available RAM | 1,073 MB | 1,096 MB |
| registered at stop | 4,863 | 5,460 |

Both were stopped early (A by an external stop signal at 08:53, B by me once
the cause was confirmed). Neither finished the bag. They are the "before"
evidence, not acceptance runs.

## 6. What this does and does not prove

Proved by measurement:

- The internal scan list is the backlog; the ROS queue depth does not bound it.
- With a 3-scan bound the map stays current (≤ 0.4 s) for a whole 16-minute
  bag, RAM drops from ~1 GB to 434 MB, and available RAM stays above 1.7 GB.
- The `lag_s` field in `/api/status` reports the real staleness: it followed
  the backlog in A and B and stayed ~0.2 s in C.

Not proved here:

- **Quality cost of the 28 % drop.** Run C maps the whole bag, but with 2,697
  scans missing (0.2 s spacing instead of 0.1 s). I did not compare map
  accuracy against a full-scan run; that needs the DSM evaluation
  (`tools/eval_dsm.py`) and a full-scan map to compare with.
- **Zero-drop alternative.** At 146.6 ms/scan the estimator needs ~0.68× time;
  `BAG_RATE=0.65` (documented) would let the Nano process every scan but takes
  ~25 min for this bag. Not run.
- **Exporter `sendall` fix**: no socket error occurred, so the new timeout and
  single-writer lock were never exercised on the Nano.
- **TOP point size** and the `LAGGING` badge: UI changes, not looked at (no
  browser on this run).
- **CPU split per process**: this benchmark does not sample `top`; only RAM and
  status are recorded.
- Single run, single bag, one power mode (MAXN).

## 7. Recommendation

- Live on the Nano: keep `lidar_queue_size=3` and `lidar_buffer_size=3`
  (defaults). The map stays current; some scans are dropped, which is visible
  and bounded.
- Whole-bag replay on the Nano: default `lidar_buffer_size=0` keeps every scan
  but rebuilds the multi-minute backlog. For a bag on this host use
  `LIDAR_BUFFER_SIZE=3` (current map, 72 % of scans) **or** `BAG_RATE=0.65`
  (every scan, current map, slower).
- On the laptop the same bag runs at ~10 Hz, so no cap is needed there.

## 8. Machine state at the end

- All Nano processes stopped by the benchmark; ports 5000/8765/8766/11311 free.
- `nvpmodel` still MAXN (`nproc=4`, `online=0-3`); `jetson_clocks` NOT applied.
- Nano working tree now has the two patch files, the updated launch and
  `start_slam.sh`, the fixed benchmark script, and `logs/run_*` from today.
  `~/mx_ws/src/FAST_LIO` has both patches applied and a Release build.

## 9. Artefacts

Copied to this laptop under `nano_runs/`:

- `run_20261214_084039/` (run A): `samples.txt`, `env.txt`
- `run_20261214_091621/` (run B): `samples.txt`, `env.txt`
- `run_20261214_093618/` (run C): `samples.txt`, `env.txt`, `summary.txt`,
  `status_last.json`, `mat_pre.txt`

On the Nano: `/tmp/nano_build.log`, `/tmp/nano_build2.log`,
`logs/run_*/run.log` (17 MB for run C).

Reproduce run C:

```bash
# on the Nano
cd ~/sayooj/LiDARdashboard
LIDAR_QUEUE_SIZE=3 LIDAR_BUFFER_SIZE=3 bash tools/nano_bench_fullbag.sh
```

## 10. Run D — same test with the bag played at half speed

Added 2026-12-14 (§1, run D). The request was to repeat the run C test with
`rosbag play -r 0.5` (half speed). The default is unchanged: `BAG_RATE` is not
set for a normal run, so the bag still plays at its recorded 10 Hz. The rate was
given on the command line for this run only, and no repo file was edited for it.

Command (on the Nano, repo root):

```bash
BAG_RATE=0.5 LIDAR_QUEUE_SIZE=3 LIDAR_BUFFER_SIZE=3 MAX_WALL_S=3600 \
  bash tools/nano_bench_fullbag.sh
```

The stack log confirms both settings:

```
play_bag: playback rate 0.5x (rosbag play -r)
[slam] queues: lidar=3 imu=200000 lidar_buffer=3
```

Bench summary (`logs/run_20261214_101745/summary.txt`):

```
wall_time_s            1985
delivered_scans        8950      <- counter reading is low, see below
registered_scans       9654
throughput_hz          4.863
mean_scan_cost_ms      205.6
max_lag_s              0.003
max_fastlio_rss_mb     457
min_available_ram_mb   1670
max_swap_used_mb       510
```

Two numbers in that block must be read with care:

- `delivered_scans 8950` and `backlog_scans -704` are a **counting fault**, not
  missing scans. The benchmark reads the converter counter from `run.log`, and
  this run's `run.log` had the converter lines split by carriage returns. The
  converter's own log shows the true total: **9,650 frames** (last line
  `[livox_pc2_to_custom] 9650 frames, 20064 points, 100.4 ms span`). The bag
  holds 9,675 LiDAR messages, so 25 were lost at start-up and shut-down.
- `mean_scan_cost_ms 205.6` is `wall / registered`. It includes about 50 s of
  start-up and stop, and the input only arrived every 200 ms. It is an upper
  bound, not the true cost.

Measured details:

- **No drops.** 0 lines of `dropping oldest scan`; 2 lines of upstream
  `No point, skip this scan!`. So the 3-scan cap never had to act.
- **Every scan registered.** `mat_pre.txt` has **9,654 rows** over bag time
  **0.4 → 965.7 s**. Median step **0.100 s**, maximum 0.107 s, and **0 gaps
  above 0.15 s** (run C had 2,697 such gaps). The estimator did not skip a
  scan.
- **Stays current.** `lag_s`: min −0.101, mean −0.038, median 0.000, **max
  0.003 s**. It never came near the 1.0 s warning threshold. `pose_age_s`
  0.127 s. Input rate was 5.0 Hz, registration rate 4.87 Hz mean over wall,
  5.10 Hz median.
- **Map**: 2,022,653 points, 145 tiles, 5,338 trajectory points,
  `dropped_points: 0`. That is 13 % more points than run C (1,788,447) and
  matches the extra 2,689 scans.
- **DSM**: 15,321 cells, 445 batches, `error: null`, resolution 0.5 m.
- **RAM**: peak FAST-LIO2 RSS 457 MB (run C 434 MB), lowest available RAM
  1,670 MB, swap in use 510 MB.
- **Live cloud**: 5.02 fps, 19,968 points per frame. This is the half-speed
  input, not a slowdown of the dashboard.
- **Time**: 1,985 s wall for a 967.5 s bag, i.e. about 2.05× the bag length.

### Quality check from `mat_pre.txt` (runs C and D, same bag)

| item | C (10 Hz, 72 % of scans) | D (0.5×, all scans) |
| --- | ---: | ---: |
| rows / bag span | 6,965 / 0.30–967.2 s | 9,654 / 0.4–965.7 s |
| path sum | 192.6 m | 193.2 m |
| end pose minus start pose | 0.11 m | 0.11 m |
| height span (z) | 1.40 m | 1.45 m |
| \|g\| start / end | 9.8090 / 9.8090 m/s² | 9.8090 / 9.8090 m/s² |
| gravity drift (first to last) | 0.543° | 0.651° |
| worst gravity deviation | 0.725° | 0.848° |
| map points | 1,788,447 | 2,022,653 |

The two runs agree on drift, final position and gravity. Run D is denser and
slightly noisier in gravity, which is expected with more scans.

### What run D proves

- At 0.5× the Nano keeps up with no help from the drop cap: every scan
  processed, map current, `lag_s` ≤ 0.003 s.
- Two-times time buys the full map on this host. One bag takes about 33 minutes
  instead of 17.

### Not proved by run D

- **How close 0.5× is to the limit.** The estimator cost was not measured
  alone. Run C measured 146.6 ms per scan, and the input arrived every 200 ms
  here, so there is roughly 53 ms of headroom per scan. This is an estimate from
  two runs, not a measurement.
- **Any rate between 0.5 and 1.0.** Only 1.0 (run C) and 0.5 (run D) were run.
  `BAG_RATE=0.65` was not tested.
- **Map accuracy on the ground.** No DSM evaluation (`tools/eval_dsm.py`)
  against a reference map was done for run D.
- Single run, single bag, one power mode (MAXN), `jetson_clocks` not applied.

### Artefacts and machine state

- Laptop: `nano_runs/run_20261214_101745/` (`samples.txt`, `env.txt`,
  `summary.txt`, `status_last.json`, `mat_pre.txt`).
- Nano: `~/sayooj/LiDARdashboard/logs/run_20261214_101745/` (`run.log` 18 MB,
  `samples.txt`, `summary.txt`, `mat_pre.txt`).
- All Nano processes stopped by the benchmark; ports 5000/8765/8766/11311 free.
  `nvpmodel` still MAXN, `jetson_clocks` not applied. No repo file was changed by
  this run.
