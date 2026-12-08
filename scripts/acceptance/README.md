# Acceptance tools

Checks of the whole capture chain on the robot: time base, sensor network,
services, live sensor streams and the stored dataset. Run them as
administrator from this checkout (`~/eeha/test_utils/scripts/acceptance/`).
How to read the results: [docs/acceptance.md](../../docs/acceptance.md).

| tool | what it does |
|---|---|
| `post_boot_check.sh` | PASS/WARN/FAIL for boot order, clock, PTP, sensor network, data disk and the sensor topics. Exit code = number of FAILs |
| `run_acceptance_capture.sh` | repeatable capture of the Multispectral rig with snapshots, a live probe and the dataset checks |
| `respawn_test.sh` | kills the camera nodes while recording and checks that they come back without overwriting files |
| `probe_sensors.py` | live rate, gaps, time domain and LWIR frame loss of every sensor topic (also run by the capture runner) |
| `analyze_capture.py` | health summary of a stored session (also run by the capture runner) |
| `blur_estimate.py` | offline motion-blur estimate of the visible frames of a stored session, from the stored exposure, UM7 yaw rate and odometry speed |
| `stop_capture_services.sh` | stops localization, sensors and husky_base, the services the capture runner may have started |

## Post-boot check

```sh
post_boot_check.sh
```

Run it a few minutes after boot. It reads this boot's kernel and unit logs,
asks the Ouster for its PTP state and listens 5 s to each sensor topic.

## Acceptance capture

```sh
run_acceptance_capture.sh <tag> [duration_s] [dev_ws]     # duration 300 s by default
STRETCHES=3 run_acceptance_capture.sh <tag> 300           # three recordings of 100 s, 8 s apart
```

1. snapshots the NIC error counters, the clock, chrony, phc2sys and ptp4l;
2. starts `husky_base`, `sensors` and `localization` if they are not running
   (`sudo -n systemctl restart`, allowed by the husky_manager sudoers rules);
3. runs multispectral_acquire's `cleanup_stale_nodes.py` (stale ROS master
   registrations and parameters of the previous launch) and launches
   `multispectral_launch.launch` by hand, as this user, with the session folder
   `mult_test_<tag>_<date>` (every recording has its own: with `STRETCHES` the
   next ones end in `_2`, `_3`, ...);
4. waits for both cameras, records for `duration_s` while
   `probe_sensors.py` listens to every sensor and the CPU and RAM of the OBC
   are sampled every 5 s;
5. stops recording and the launch (SIGINT), snapshots again, summarizes the
   launch log and checks every stored session with `analyze_capture.py` and,
   when the capture package has it, its `test/check_capture.py`.

Stop `multispectral_cameras.service` first: the runner starts its own
launch. `dev_ws` is a catkin workspace whose `devel/setup.bash` is sourced on
top of the production workspace, to test a development build.
`HUSKY_DATASET_ROOT` overrides the dataset root
(`/media/administrator/data/images_eeha`). The services the runner had to
start are left running; `stop_capture_services.sh` stops them.

Results in `~/acceptance/<timestamp>_<tag>/`:

| file | content |
|---|---|
| `run.log` | the runner's own log, with the result line of `check_capture.py` for each session |
| `pre.txt`, `post.txt` | snapshots before and after |
| `cameras.log` | output of the camera launch |
| `probe.txt`, `probe.json` | `probe_sensors.py` |
| `summary.txt` | counts from `cameras.log`, CPU and RAM while recording, and the NIC counter deltas |
| `resources.txt`, `top_processes.txt` | CPU, RAM and load every 5 s while recording; the heaviest processes at the end |
| `analysis.txt` | `analyze_capture.py` and the number of zero-byte files, per session |
| `check.txt` | `check_capture.py` of the capture package (PASS/FAIL per check), per session |

## Respawn test

```sh
respawn_test.sh [dev_ws]
```

Launches the Multispectral rig like the capture runner, records, and while
recording kills the Basler node with `kill -9`, the FLIR node with
`rosnode kill` and then with `kill -9`, waiting for each to come back. It then
stops the launch and checks the files. Results (`run.log`, `cameras.log`,
`result.txt`) in `~/acceptance/<timestamp>_respawn/`, session folder
`mult_test_respawn_<date>`. Stop `multispectral_cameras.service` first.

## Single tools

```sh
probe_sensors.py --duration 300 [--json out.json]   # needs the ROS environment
analyze_capture.py <session_dir> [<session_dir> ...]
blur_estimate.py <session_dir> [--depth 8] [--step 1] [--csv blur.csv]
```
