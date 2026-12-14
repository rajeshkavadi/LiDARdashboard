# Jetson Nano full-bag benchmark — report

Date: 2026-12-14. Measured on the Nano (`tegra-ubuntu`, 192.168.1.103), repo
`~/sayooj/LiDARdashboard`, FAST-LIO2 from `~/mx_ws` (`livox_ros_driver2`).
Bag: `recording_204159` (967.5 s, 9,675 `/livox/lidar`, 193,505 `/livox/imu`).
Stack: `NO_TUNNEL=1 SLAM_BACKEND=fastlio2 ./scripts/start_all.sh <bag>`, no
browser, loop closure off.

## 1. Summary

| run | FAST-LIO2 binary | LiDAR queue / buffer | max `lag_s` | registered | wall | map covers bag | max RSS |
| --- | --- | --- | ---: | ---: | ---: | --- | ---: |
| A 08:40 | 11 Dec, upstream queues | 200000 / none | **239 s** | 4,863 (stopped at 739 s) | — | no | 897 MB |
| B 09:16 | new queue params | **3 / none** | **293 s** | 5,460 (stopped at 852 s) | — | no | 1,013 MB |
| C 09:36 | new queue params | **3 / 3** | **0.40 s** | 6,965 of 9,650 | 1,021 s | **yes** | 434 MB |

Run C is the full run: the whole bag was mapped, the newest pose was never more
than 0.4 s behind the sensor, and RAM use halved. It processed 72 % of the
scans; the other 28 % were dropped on purpose (see §4).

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
