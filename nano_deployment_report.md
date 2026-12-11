# Nano deployment report — shared repository update and pre-execution readiness

Date: 2026-12-11
Host: Jetson Nano (aarch64, Ubuntu 18.04.6, JetPack 4.6, ROS Melodic)
Repository: `~/sayooj/LiDARdashboard` (single shared repo, branch `main`)
Scope: inspect authentication, fast-forward from GitHub, verify the shared
`--nano` architecture, validate FAST-LIO2 / Python / network state, prepare the
future commands. **No application was started. Nothing was built, installed,
modified or committed.**

> **This file is tracked in the repository** so later sessions have the Nano
> state on record without needing SSH access. It documents the state at commit
> `3e958f1` (2026-12-11). Treat anything below as a dated snapshot: re-verify
> with `git rev-parse HEAD`, `git status --porcelain` and the check commands in
> §6 before acting on it, and append a new section (or a new dated report) when
> the Nano moves on. Related docs: `README.md` (user-facing), `context.md` /
> `AGENTS.md` (working context).
>
> **Update (same day):** §10 records the Release rebuild that was approved and
> completed after this snapshot. Read §10 before acting on §3 or §7 item 1 —
> the FAST-LIO2 build type there is now `release`, not `debug`.

---

## 1. Git update

### Authentication (inspected, nothing changed)

| Item | Result |
| --- | --- |
| Remote | `https://github.com/rajeshkavadi/LiDARdashboard.git` (HTTPS, fetch + push) |
| Credential helper | none configured |
| `~/.git-credentials`, `~/.config/git/credentials` | absent |
| `~/.ssh` directory / keys / `~/.ssh/config` | absent |
| Auth test | `git ls-remote origin main` returned rc=0 with no prompt |
| Method actually used | **anonymous HTTPS read** (repository is public) |

No token, password, key or credential was created, requested, printed or stored.
The remote URL was not changed. No commit or push was made from the Nano.

### Update

| | |
| --- | --- |
| Original HEAD | `5bdab238fcc11d5bc5abc054bab665f7065b29b8` ("10.1 done") |
| Final HEAD | `3e958f14466cd1e16fcc442762883737b1882e06` ("laptop side to nano 11.1") |
| Command | `git fetch origin` then `git merge --ff-only origin/main` |
| Fetch | `5bdab23..3e958f1  main -> origin/main`, rc=0 |
| Merge | Fast-forward `5bdab23..3e958f1`, rc=0, no conflicts |
| Change size | 13 files, +1537 / −66 |
| Branch tracking | `## main...origin/main` |
| Working tree | **clean** (`git status --porcelain` empty; no staged, no untracked) |
| Same commit as laptop | yes — laptop HEAD is also `3e958f1` |

Pre-update state was recorded outside the repository at
`~/sayooj/nano_backup_2026-12-11/pre_update_second_run.txt`
(`5bdab23`, branch `main`, 0 status lines). Because the tree was already clean,
no new backup of modifications was required; the existing
`~/sayooj/nano_backup_2026-12-11/` (tracked/staged patches,
`untracked_files.tar.gz`, `workspaces/`) is untouched.

No `reset --hard`, `clean`, `stash`, `rebase`, normal merge or force update was
used.

---

## 2. Shared architecture verification

All nine requested files exist on the Nano with the expected permissions:

| File | Mode |
| --- | --- |
| `scripts/profiles/nano.env` | 664 |
| `scripts/profiles/laptop.env` | 664 |
| `scripts/machine_profile.sh` | 775 (executable) |
| `scripts/lidar_env.sh` | 664 |
| `scripts/start_all.sh` | 775 |
| `scripts/start_slam.sh` | 775 |
| `scripts/start_live.sh` | 775 |
| `scripts/start_web.sh` | 775 |
| `scripts/start_dem.sh` | 775 |

Contents were verified, not merely existence:

* `start_all.sh` implements `--nano`, `--laptop`, `--profile <name>` and
  `--profile=<name>`.
* `start_slam.sh` sources `scripts/machine_profile.sh`, applies
  `machine_profile_apply "$HERE" "$PROFILE_REQUESTED"`, then
  `scripts/lidar_env.sh` (`lidar_env_load`).
* Precedence is CLI flag > `LIDAR_PROFILE` > platform
  (aarch64/arm64 → nano, else laptop), and environment values always override
  profile-file values.
* `start_slam.sh:127` — `BACKEND="${SLAM_BACKEND:-fastlio2}"`, i.e. **FAST-LIO2
  is the default backend**. `start_all.sh:227` also exports
  `SLAM_BACKEND="${SLAM_BACKEND:-fastlio2}"`.
* `start_slam.sh:151` — the builtin ICP backend is refused in live mode unless
  `ALLOW_BUILTIN_LIVE=1`, with an explicit error (exit 3). No silent fallback.
* Workspace resolution is strict: if no workspace qualifies, `start_slam.sh`
  exits 2 with the checked paths and build instructions rather than picking a
  different build.
* `start_all.sh:343` invokes `"$LIDAR_PYTHON3" webapp/app.py`, so the profile's
  Python 3 interpreter is used for the dashboard.

### Inert profile + resolver test (no process started)

```
[profile] nano (scripts/profiles/nano.env): FASTLIO_WS LIVOX_IFACE
          LIVOX_HOST_IP LIVOX_HOST_CIDR LIVOX_IP LIDAR_PYTHON3
profile=nano
FASTLIO_WS=/home/nvidia/mx_ws
LIVOX_IFACE=eth0   HOST=10.77.77.5/24   LIDAR=10.77.77.193
PY=/home/nvidia/venvs/mx/bin/python3  executable=yes
resolve=OK src=FASTLIO_WS ws=/home/nvidia/mx_ws
msg_pkg=livox_ros_driver2
build_type=debug
source_cmake=hardcoded-debug
```

This only sourced shell functions; no ROS node, webapp or driver was launched.

Shared-script equality with the laptop: SHA-256 of all 11 shared files
(the nine above plus `scripts/fastlio2_ws.sh` and
`patches/fast_lio_release.patch`) is identical on both machines, e.g.
`nano.env d98df127…`, `machine_profile.sh 61fcb83b…`,
`start_slam.sh 1a1d5959…`, `start_all.sh 4441bf69…`.

---

## 3. Nano FAST-LIO2 workspace (`~/mx_ws`)

| Item | State |
| --- | --- |
| Source | `~/mx_ws/src/FAST_LIO` at `7cc4175` ("Support MARSIM simulator.") |
| Local modifications | 5 files preserved: `CMakeLists.txt`, `package.xml`, `src/laserMapping.cpp`, `src/preprocess.cpp`, `src/preprocess.h` |
| Binary | `~/mx_ws/devel/lib/fast_lio/fastlio_mapping`, aarch64 ELF, 66.5 MB, 2026-12-03 11:20 |
| Build type | **Debug** — `CXX_FLAGS = -O3 … -g …`, **no** `-DNDEBUG`, `CMakeCache.txt` build type empty, source `CMakeLists.txt` hardcodes Debug |
| Message dependency | `livox_ros_driver2` (matches the patched source) |
| `devel/setup.bash` | present (`~/mx_ws/devel/setup.bash`); `~/ws_livox/devel/setup.bash` also present |
| `patches/fast_lio_release.patch` dry run | `git apply --check` → **rc=0**, applies cleanly (`Checking patch CMakeLists.txt...`) |

The patch was **not applied** and nothing was rebuilt.

**Consequence for execution:** `start_slam.sh` rejects a Debug FAST-LIO2 build
(exit 4) unless `ALLOW_DEBUG_BUILD=1`. So a Release rebuild (or an explicit
debug override for a diagnostic run) is required before the Nano can run SLAM
through the standard path.

**Exact remaining steps for the Release rebuild (needs separate approval):**

```bash
cd ~/mx_ws/src/FAST_LIO
git apply ~/sayooj/LiDARdashboard/patches/fast_lio_release.patch
cd ~/mx_ws
source /opt/ros/melodic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
# verify: grep -c -- '-DNDEBUG' build/FAST_LIO/CMakeFiles/fastlio_mapping.dir/flags.make
```

Ready-ness for that step: yes, the prerequisites are in place (patch applies,
source and 5 local mods present, ROS Melodic and catkin workspace intact, disk
13 GB free). Only the rebuild itself is outstanding.

---

## 4. Python environment

Venv: `~/venvs/mx` → Python **3.6.9**.

| Package | Installed | Required by |
| --- | --- | --- |
| Flask | 2.0.3 | backend |
| flask-sock | 0.7.0 | WebSocket endpoints |
| simple-websocket | 1.1.0 | `/ws/points`, `/ws/map`, `/ws/dem` |
| Werkzeug | 2.0.3 | Flask |
| Jinja2 | 3.0.3 | templates |
| numpy | 1.19.5 | DSM, map ingest |
| scipy | 1.5.4 | DSM/pose graph |
| tifffile | 2020.9.3 | GeoTIFF export (pinned: last 3.6-compatible) |
| websocket-client | 0.59.0 | dev/test helper |
| matplotlib | 2.1.1 | **only** `tools/eval_dsm.py` (dev tool, `Agg` backend) |

`requirements.txt` in the updated repo matches this set; no new third-party
import was introduced by `3e958f1` (new files `tools/live_check.sh` is shell,
`tools/eval_dsm.py` additions reuse numpy/scipy/matplotlib only).

ROS Python 2 side: `numpy 1.13.3`, `scipy 0.19.1` — unchanged and sufficient for
the py2 nodes.

**Missing packages: none.** Nothing was installed, upgraded or downgraded, and no
`pip install` was run.

---

## 5. Network state (read-only inspection)

| Interface | State |
| --- | --- |
| `wlan0` | UP, `192.168.1.103/16` (DHCP), default route via `192.168.1.1` |
| `eth0` | **DOWN**, no carrier, no IPv4 address |
| `10.77.77.5/24` (intended Ethernet) | **not assigned** |
| `10.77.77.193` (Livox) | ping fails |
| Other | `lo`, `docker0` (172.17.0.1), `l4tbr0`/`rndis0`/`usb0` down |

No interface was brought up/down, no address assigned, no NetworkManager or
netplan change, no connection to the LiDAR attempted.

**Live-operation readiness: NOT ready, for two independent reasons:**

1. **Physical:** `eth0` has no carrier — the MID-360S is not connected/powered on
   that port.
2. **Privilege:** live mode assigns `10.77.77.5/24`, which needs root.
   `sudo -n true` fails, so `./scripts/start_all.sh --nano --live` must be run
   as `sudo` (or after an interactive `sudo -v`) when the sensor is attached.

Bag replay does **not** depend on `eth0` and is unaffected.

---

## 6. Correct future commands (prepared, NOT executed)

### Laptop

```bash
cd ~/rviz_web_app
./scripts/start_all.sh                       # bag auto-discovery, laptop profile (auto)
./scripts/start_all.sh --bag <bag path>      # explicit bag
./scripts/start_all.sh --file <session dir>  # stitched session folder
sudo ./scripts/start_all.sh --live           # physical MID-360S
```

### Nano — bag replay (recommended first execution stage)

```bash
cd ~/sayooj/LiDARdashboard
source ~/venvs/mx/bin/activate
export OPENBLAS_CORETYPE=ARMV8               # already set automatically by the scripts on aarch64
./scripts/start_all.sh --nano --bag \
  ~/sayooj/sensor_recording/2026-12-08/recording_204159/lidar_data/livox_20261208_204159.bag
```

The bag path must be passed explicitly: `--nano` sets the FAST-LIO2/Livox/Python
values but the default bag search directory is `~/sensor_recording`, while this
recording lives under `~/sayooj/sensor_recording/`.

### Nano — live operation (only after the sensor is on `eth0`)

```bash
cd ~/sayooj/LiDARdashboard
source ~/venvs/mx/bin/activate
sudo ./scripts/start_all.sh --nano --live          # after approval + Release build
# restore normal wired behaviour afterwards:
sudo nmcli device set eth0 managed yes
```

### Nano — components only

```bash
./scripts/start_slam.sh --nano --check       # diagnostics, starts nothing
LOOP_CLOSURE=0 ./scripts/start_slam.sh --nano
./scripts/start_web.sh --nano
./scripts/start_dem.sh --nano
```

**Expected first-run behaviour:** `start_all.sh` starts Flask first, then SLAM.
With the current Debug FAST-LIO2 the dashboard will come up but SLAM will exit 4
and the log will print the "SLAM process exited during startup" error and the
dashboard will show the SLAM backend offline. That is the Release-gate working
as designed, not a deployment failure.

---

## 7. Outstanding issues and approvals needed

| # | Issue | Approval / action needed |
| --- | --- | --- |
| 1 | ~~FAST-LIO2 is a **Debug** build; `start_slam.sh` exits 4~~ | **RESOLVED 2026-12-11** — patch applied and Release rebuild done, see §10 |
| 2 | `eth0` down, no LiDAR attached | Physical: connect/power the MID-360S, then re-check `ip -br addr` |
| 3 | Live mode needs root; `sudo -n` unavailable | Run the live command with `sudo` interactively |
| 4 | Webapp/SLAM never executed on `3e958f1` (either machine) | Separate authorization for the execution stage |
| 5 | 5 local FAST-LIO2 modifications are uncommitted on `~/mx_ws` | Left as-is (preserved); decide separately whether to upstream them |
| 6 | Nano has no NFC/parity measurement on the new code | Deferred; not tested here |

---

## 8. Status summary

**Verified and completed**
* HTTPS remote, no credentials stored, anonymous fetch works (rc=0).
* Pre-update state recorded; tree was clean.
* Fast-forward `5bdab23 → 3e958f1` succeeded; Nano HEAD == laptop HEAD.
* Working tree clean; branch tracks `origin/main`.
* All 9 architecture files present; `--nano/--laptop/--profile` implemented.
* FAST-LIO2 default backend; builtin-live guard requires `ALLOW_BUILTIN_LIVE=1`.
* No silent FAST-LIO2 workspace fallback (exit 2 with the checked paths).
* Nano profile resolves `~/mx_ws`, `eth0`, `10.77.77.5/24`, `10.77.77.193`,
  `~/venvs/mx/bin/python3` (executable); resolver returns `~/mx_ws`,
  `livox_ros_driver2`.
* Shared scripts byte-identical to the laptop (SHA-256).
* Python dependencies sufficient; nothing missing.
* `patches/fast_lio_release.patch` applies cleanly (dry run rc=0).
* Ports 5000/8765/8766/11311 free; no ROS/webapp process running.
* Recording `livox_20261208_204159.bag` untouched (5,108,346,866 bytes,
  mtime 2026-12-10 09:35).

**Inspected but not modified**
* FAST-LIO2 source, 5 local modifications, existing binary.
* Venv packages and `requirements.txt`.
* `wlan0`/`eth0`/routes/NetworkManager state.
* `patches/`, launch and startup scripts.

**Pending approval**
* ~~Release rebuild of FAST-LIO2~~ — done 2026-12-11, see §10.
* Running the webapp / SLAM / bag replay / live mode at all.

**Not tested**
* Any execution of `start_all.sh` / `start_slam.sh` / webapp on the Nano.
* Real SLAM throughput, map/DSM output on aarch64 at `3e958f1`.
* Live sensor acquisition (hardware unavailable).
* Webapp reachability from the laptop to `http://192.168.1.103:5000`.

**Nothing was started, built, installed, modified in the repo, or committed.**

---

## 9. Quick re-check (read-only, safe for a later agent to run)

Run these before trusting the snapshot above; none of them start anything.

```bash
# on the Nano
cd ~/sayooj/LiDARdashboard
git rev-parse HEAD                        # expect 3e958f1 (2026-12-11 snapshot)
git status --porcelain                    # expect empty
bash -c 'source scripts/machine_profile.sh
         machine_profile_apply "$PWD" nano
         echo "$LIDAR_PROFILE $FASTLIO_WS $LIVOX_IFACE $LIVOX_HOST_CIDR"'
bash -c 'source scripts/fastlio2_ws.sh
         fastlio2_resolve "$PWD" && echo "$FASTLIO_RESOLVED_WS $(fastlio2_build_type "$FASTLIO_RESOLVED_WS")"'
ls -l ~/mx_ws/devel/lib/fast_lio/fastlio_mapping
grep -c -- -DNDEBUG ~/mx_ws/build/FAST_LIO/CMakeFiles/fastlio_mapping.dir/flags.make
~/venvs/mx/bin/pip list | grep -iE '^(Flask|flask-sock|numpy|scipy|tifffile) '
ip -br addr show eth0                     # carrier + 10.77.77.5/24 when live-ready
(ss -ltn || netstat -ltn) | grep -E ':(5000|8765|8766|11311)\b'   # expect nothing
```

If `grep -c -- -DNDEBUG` prints `0`, the Release rebuild in §3 has not been
done yet and `start_slam.sh` will exit 4.

---

## 10. Release rebuild of FAST-LIO2 — approved, completed 2026-12-11

Separate approval was given for this step only. **No application was started**
(no webapp, SLAM, ROS master, driver, bag or RViz). Only the FAST-LIO2 build
changed, in `~/mx_ws` (outside the shared repository).

### Backup taken before any change

```
~/sayooj/nano_backup_2026-12-11/fastlio_pre_release_20261211_061635/
  CMakeLists.txt.orig                       # pre-patch file
  CMakeCache.txt.orig                       # pre-build cache
  fast_lio_local_mods_before_release.patch  # the 5 local modifications
```

### Steps actually executed

```bash
cd ~/mx_ws/src/FAST_LIO
git apply --check ~/sayooj/LiDARdashboard/patches/fast_lio_release.patch  # rc=0
git apply         ~/sayooj/LiDARdashboard/patches/fast_lio_release.patch  # rc=0, clean
# rebuild (single-threaded; the Nano reports nproc=2 and ~2.3 GB available)
cd ~/mx_ws
source /opt/ros/melodic/setup.bash
source ~/ws_livox/devel/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release -j1
```

`PYTHONPATH` was unset for the build shell (same Python-3-on-PYTHONPATH hazard
documented in `AGENTS.md`); `livox_ros_driver2` resolved from
`~/ws_livox/devel` exactly as in the previous build (its `CMakeCache` entry is
unchanged).

### Result

| Check | Before | After |
| --- | --- | --- |
| `CMAKE_BUILD_TYPE` in cache | empty | `Release` |
| `flags.make` CXX flags | `-O3 … -g …` | `-O3 … -O3 -DNDEBUG` |
| `-g` in flags | present | **absent** (count 0) |
| `-DNDEBUG` | absent (count 0) | present (count 1) |
| binary | 66,547,440 B, 2026-12-03 | 885,776 B, 2026-12-11 06:23 |
| `catkin_make` rc | — | **0**, `[100%] Built target fastlio_mapping`, no errors |
| build duration | — | 7 min 14 s (06:16:45 → 06:23:59 UTC) |
| `ldd` unresolved (ROS + ws_livox sourced) | — | **0** |
| local FAST-LIO2 modifications | 5 files | preserved: same 5 + `CMakeLists.txt` patch (10 insertions, 3 deletions) |

Gate check (`./scripts/start_slam.sh --nano --check`, inert — starts nothing):

```
[slam] workspace: /home/nvidia/mx_ws (from FASTLIO_WS)
[slam] binary:    /home/nvidia/mx_ws/devel/lib/fast_lio/fastlio_mapping
[slam] build:     release (cache: Release, source: guarded)
[slam] message package: livox_ros_driver2
[slam] mode: attached; loop closure: off
[slam] --check: OK, nothing was started.        (rc=0)
```

The Debug gate (`exit 4`) is therefore satisfied without `ALLOW_DEBUG_BUILD=1`.

Build log: `/home/nvidia/release_build_20261211.log` (218 lines, outside the
repo). Process check afterwards: no `rosmaster`, `roslaunch` or
`fastlio_mapping` running.

### Effect on §3 and §7

* §3 "Build type: Debug" and its "Consequence for execution" paragraph are
  **superseded** by this section.
* §7 item 1 (Release rebuild) is **resolved**.
* §7 items 2 and 3 still stand: `eth0` has no carrier and live mode needs root,
  so live operation is still not possible.
* Item 4 still stands: nothing has been executed yet.

### Still not done

* No webapp / SLAM / bag replay / live run (needs separate authorization).
* No parity measurement of throughput, map or DSM on aarch64.
* Unchanged: 13 GB free on `/`, `eth0` down, ports 5000/8765/8766/11311 free.


