# Tests

`test_safe_shutdown.py` tests [`scripts/system/husky_safe_shutdown.sh`](../scripts/system/husky_safe_shutdown.sh) without ROS or a robot. `sudo`, `systemctl`, `rostopic`, `rosservice`, `sync` and `logger` are replaced by stubs first on `PATH` that log every call, and a temporary folder plays the dataset root. The `sudo` stub accepts only the exact commands of the husky_manager sudoers rules (`src/web_manager/sudoers.d/husky-manager`), so a command line the real sudoers would refuse fails the test. Nothing is ever stopped or powered off.

Covered: order of the steps (recording OFF through each rig's `recording_control` service, never by publishing the topic; wait for the files to settle; cameras, then sensors, `sync`, power-off), the bounded wait, sudo refused without a password prompt, ROS master down and units already stopped, `--dry-run`, a second instance, usage errors and exit codes.

`test_phone_wifi.py` tests [`scripts/system/phone_wifi.sh`](../scripts/system/phone_wifi.sh) with stubs for `nmcli`, `iptables`, `ip` and `systemctl`: the robot leaves its router only after the firewall rules are set and the hotspot is visible, and `off` cancels a waiting change.

`test_blur_estimate.py` runs [`scripts/acceptance/blur_estimate.py`](../scripts/acceptance/blur_estimate.py) on a synthetic session folder (visible, odometry and UM7 yaml, no images): per-frame blur, yaw rate from the IMU with the odometry as fallback, sub-millisecond exposures in ns, motion classes, `--depth`, `--step`, the CSV and an empty session.

`test_clock_sync.py` tests [`scripts/ptp/wait_clock_sync.sh`](../scripts/ptp/wait_clock_sync.sh) with a stub `clock_state.sh`: the PTP use goes on whatever the state and writes it; `--require` (SLAM and autonomy units) starts at once on a synchronised clock, waits for it, starts on a plausible one with a warning and refuses one years off with the fix.

Run all tests in a network-isolated Ubuntu 20.04 container:

```sh
test/run_docker.sh                                    # all tests
test/run_docker.sh test_safe_shutdown.TestSafeShutdown.test_dry_run_changes_nothing
```

Or directly on a Linux host with Python 3 (no Docker). The power-off tests are then skipped, so a stub that does not take effect can never power off the host:

```sh
cd test && python3 -m unittest -v
```
