# Full-bag Nano run (2026-12-14 06:49–07:05 UTC) — data analysis

Analysis of artefacts only. No run was repeated. Sources:
`/tmp/opencode/nano_matpre/{stats.txt,frames.txt,mat_pre.txt}` (copies of the
Nano's `/tmp/nano_stats.txt`, `/tmp/nano_frames.txt`,
`~/mx_ws/src/FAST_LIO/Log/mat_pre.txt`).

## 1. Power mode: the run *was* in MAXN

This corrects the "power mode unknown" caveat in the previous report.
`journalctl -b` on the Nano contains:

```
Dec 14 04:55:06 jtop: nvpmodel running in [1]5W - Default: 0
Dec 14 06:19:01 pkexec: nvidia: Executing command [USER=root]
                    [COMMAND=/usr/sbin/nvpmodel -m 0]
```

`nvpmodel -m 0` is MAXN. There is no later `nvpmodel` record, and the run
started at 06:49. Current state confirms it: `NV Power Mode: MAXN`, `nproc=4`,
`/sys/devices/system/cpu/online = 0-3`.

**Measured conclusion:** the 163 ms/scan / 6.15 Hz full-bag run happened with
all four cores and MAXN clocks. It was not a 5 W run. The remaining difference
from the 99 ms/scan MAXN bench is the full stack (Flask + DSM + bridge +
exporter), the Cloudflare tunnel that was up, and SD-card I/O.

## 2. Throughput (correct formula)

| quantity | value | source |
| --- | ---: | --- |
| delivered frames | 9,600 | converter log, sampled 192x / 955 s |
| registered scans | 5,874 | `mat_pre.txt` rows |
| wall time | 955 s | frame-counter samples |
| **throughput** | **6.15 Hz** | **5,874 / 955 s** |
| mean scan cost | 163 ms | 955 / 5,874 |
| backlog at teardown | 3,726 scans (~373 s of bag) | delivered − registered |

`mat_pre.txt` covers bag time 0.30 → 587.60 s (60.7 % of the 967.5 s bag) with
median inter-row `dt` 0.100 s and **max 0.107 s** — no gaps. It is a contiguous
processed prefix, so the frames were queued, not skipped. This is consistent
with `No point, skip this scan!` appearing once at startup.

## 3. The 96 status samples (`map.trajectory_points` per 10 s)

`stats.txt`: 96 rows, 950 s. Columns are wall time, `map.points`,
`map.tiles`, `map.trajectory_points`, exporter `dropped` (all zero), and one
small intermittent counter whose name was not recorded with the file; it is not
used below.

| phase (wall) | trajectory points added / 10 s | map points added / 10 s |
| --- | ---: | ---: |
| 0–189 s | 44.6 | 25,469 |
| 189–380 s | 35.1 | 19,686 |
| 380–570 s | 34.9 | 14,438 |
| 570–760 s | 33.5 | 6,643 |
| 760–950 s | 38.6 | 13,735 |
| **whole run** | mean **37.3**, median **45** | — |

Trend: trajectory-point growth starts high (44.6/10 s), settles to ~35/10 s for
the middle two-thirds, and ticks back up to 38.6/10 s at the end. There is **no
monotonic degradation and no collapse**; the variation is small and consistent
with walking speed / `trajectory_min_step` rather than a resource leak.

Map-point growth falls from ~25.5k to ~10.9k per 10 s. That is the expected
voxel-dedup/area-saturation effect (revisited voxels are not new), not evidence
that processing slowed.

## 4. What cannot be computed from these samples

* **Registered scans per 10 s wall interval are not in the log.** The samples
  contain map/trajectory/DSM counters only. `trajectory_points` is a
  distance-decimated pose proxy, not a scan count.
* It is **invalid** to reconstruct per-interval throughput from `mat_pre`
  timestamps: those are bag times, and the estimator is running behind, so
  `rows with bag_time <= wall_offset` overstates early throughput (it reports
  10 Hz for the first 587 s, which is exactly the artefact the task warns
  about). Only the run total (5,874 / 955 s) is valid.
* **RSS and swap for this run were not recorded.** No `top`/`/proc` capture
  exists for 06:49–07:05, so no memory/throughput correlation can be claimed.
  (Swap pressure is known from other Nano runs but that is a different run.)

## 5. Corrections to the previous write-up

1. Power mode: **MAXN was active**, not unknown. The 6.15 Hz is a MAXN number.
2. Teardown map counters: the samples end at 1,561,473 points / 114 tiles /
   3,553 trajectory points, not 1,185,898 / 105 / 2,221 (that was a snapshot
   near t≈600 s). The conclusion (map still growing, not capped) is unchanged.

## 6. What the next benchmark must record (now automated)

`tools/nano_bench_fullbag.sh` adds exactly the missing columns:

* cumulative registered scans per 10 s → real wall-clock throughput
  (registered / wall), per interval;
* delivered frames per sample;
* `lag_s` from `/api/status` (new field);
* FAST-LIO2 `VmRSS`/`VmSwap`, system available RAM and swap;
* `nvpmodel`, `nproc`, online CPUs, governor at start;
* final total delivered/registered, wall time, backlog, max lag, peak RSS.

With those, "constant / decreasing / improving" can be answered directly
instead of through the trajectory proxy.
