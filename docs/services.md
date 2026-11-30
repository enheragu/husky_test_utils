# System services

The robot software runs as systemd units from
[`systemctl_services/`](../systemctl_services/). The files in
`/etc/systemd/system/` are symlinks into this repository, so the units use
absolute paths under `/home/administrator/eeha/test_utils`.
`scripts/install/install_system.sh` links and enables them (see the
[README](../README.md#system-installation)).

## Units

| unit | runs | as | at boot | restart |
|---|---|---|---|---|
| `nic_tuning` | `tune_gige_nics.sh`: RX rings, socket buffers, Ouster route ([network.md](network.md)) | root | yes (oneshot) | no |
| `ptp_phc2sys` | waits for a trusted clock, stamps both PHCs, one `phc2sys` per NIC ([time_base.md](time_base.md)) | root | yes | on failure |
| `ptp_cameras_lidar` | one `ptp4l` grandmaster per NIC | root | yes | on failure |
| `roscore` | ROS master | administrator | yes | on failure |
| `husky_base` | `husky_base base.launch` (motors, teleop, wheel odometry) | root | yes | always |
| `sensors` | husky_manager `sensors_manager.launch` (Ouster, UM7, GNSS, GNSS time to chrony, DHT22) | root | yes | always |
| `localization` | husky_manager `localization_manager.launch` (EKFs, navsat) | root | yes | always |
| `husky_web_manager` | web dashboard, port 5050 | administrator | yes | on failure |
| `multiespectral_gui`, `fisheye_gui` | camera GUIs, ports 5051 and 5052 | administrator | yes | on failure |
| `multiespectral_cameras`, `fisheye_cameras` | multiespectral_acquire's `launch_*_with_timestamp.sh` (cameras, buffer handlers, session services) | root | no, on demand | no (the nodes respawn inside the launch) |
| `husky_log_cleanup.timer` | hourly `clean_ros_logs.sh` (see Logs) | root | yes | - |
| `conky` | desktop widgets: `husky_conky_monitor.sh` waits for the X display and starts conky and the sensor checker as administrator | root | when enabled by hand | on failure |

`conky` is not handled by `install_system.sh`. It is a system unit (the
script it runs uses `sudo -u administrator`), enabled by hand with
`sudo systemctl enable /home/administrator/eeha/test_utils/systemctl_services/conky.service`.

The camera units are started from the web dashboard (through the sudoers rules
of husky_manager). The shell functions `husky_launch_multiespectral_camera`
and `husky_launch_fisheye_cameras` do not use the units: they run the same
launch script in the foreground of the terminal, as the logged-in user, so
the files they write belong to administrator instead of root.

## Boot order and dependencies

```
network ─ nic_tuning ─ ptp_phc2sys (after chrony, waits up to 90 s) ─ ptp_cameras_lidar
roscore ─ husky_base ─ sensors (after nic_tuning and PTP; waits up to 180 s for the Ouster) ─ localization
        └ husky_web_manager ─ multiespectral_gui, fisheye_gui
graphical.target ─ conky
on demand: multiespectral_cameras, fisheye_cameras (after sensors, nic_tuning and PTP; need the data disk)
```

- Drivers start after `nic_tuning` (the ring change resets the links) and
  after the PTP grandmaster: the FLIR locks to PTP reliably only when the
  grandmaster is already up, and the Ouster needs it when it initialises.
- The camera units have `RequiresMountsFor=/media/administrator/data`.
- Only `roscore` is *required* (`Requires=`). Everything else is *wanted*
  (`Wants=`) plus ordered (`After=`). With `Requires=`, systemd restarts a unit
  together with any unit it requires, also when that unit restarts on its own
  (`Restart=always`): an MCU serial glitch in `husky_base` restarted `sensors`,
  and a `sensors` restart (an Ouster drop, or "restart sensors" in the web
  manager) restarted both camera units, so the capture went on in a new
  session folder after a 30-60 s gap. With `Wants=` a restart stays in its own
  unit. A roscore restart still restarts everything: the new master has none
  of the parameters and registrations.
- `husky_base` used to be `After=`/`Wants=conky`. conky is ordered after
  `graphical.target`, which comes after the `multi-user.target` that wants
  `husky_base`: an ordering cycle, and systemd broke it by dropping
  `husky_base` and `sensors` from the boot. Nothing depends on conky now
  (`post_boot_check.sh` looks for "ordering cycle" in the boot log).

## Clean stops

Each `ExecStart` sources `husky_setup.sh` in a `bash -c` and then `exec`s
roslaunch (or roscore, or the camera launch script, which itself `exec`s
roslaunch). With `KillMode=mixed` and `KillSignal=SIGINT`, systemd sends
SIGINT to the main process only, so the main process must be roslaunch
itself: roslaunch then stops its nodes in order and the buffer handlers
finish writing. Before the `exec`, SIGINT went to bash, roslaunch never saw
it, and every stop ended in SIGKILL after `TimeoutStopSec` (7 out of 7
multiespectral_cameras stops in the journal), killing the buffers mid-write.
The camera and sensors units allow 45 s (`TimeoutStopSec=45`); a clean stop
of the multiespectral capture took about 3 s.

## Restart policies

- `husky_base`, `sensors`, `localization`: `Restart=always`, because
  roslaunch exits with status 0 when a `required` node dies (e.g. a serial
  device lost), which `on-failure` would not restart. A `systemctl stop` is
  never followed by a restart.
- The PTP units start two daemons in one `bash -c '... & ... & wait -n;
  exit 1'`: if either exits, the unit fails and systemd restarts both.
- The camera units have no `Restart=`: inside the launch the camera nodes
  respawn on their own and the session continues in the same folder
  (checked by `scripts/acceptance/respawn_test.sh`).

## The Ouster at boot

After a cold power-on the Ouster boots slower than the OBC. ouster-ros's
`os_node` failed ("Couldn't connect to server"), and since it is
`required="true"` it took the whole sensors launch down (UM7, GNSS and DHT22
too); roslaunch exited 0 and, without `Restart=always`, nothing restarted it.
This was seen at the first cold boot after the boot-order fix (2026-11-27).

`sensors.service` therefore runs `scripts/system/wait_ouster.sh` first. It
polls `http://169.254.252.240/api/v1/system/firmware` every 3 s and re-applies
the /32 route on every try. It returns as soon as the API answers, and after
180 s it logs a warning and returns anyway, so that GNSS (and with it the GNSS
time for chrony), the UM7 and the DHT22 start without the Ouster. For the
launch to survive a missing Ouster, its nodes must respawn instead of being
required (husky_manager's sensors launch).

## Serial adapters

`husky_setup.sh` finds the USB serial adapters by their `/dev/serial/by-id`
names:

| variable | device | by-id name |
|---|---|---|
| `HUSKY_PORT` | base MCU (Prolific) | `usb-Prolific_Technology_Inc._USB-Serial_Controller_D-if00-port0` |
| `IMU_PORT`, `HUSKY_IMU_PORT` | UM7 IMU (FTDI) | `usb-FTDI_TTL232R-3V3_FTCEUT0Q-if00-port0` |
| `DHT22_PORT` | DHT22 on an ESP8266 (CH340) | `usb-1a86_USB_Serial-if00-port0` |
| `HUSKY_GPS_PORT` | TS100 GNSS | `/dev/ttyS0` (on-board UART) |

A missing adapter is never replaced by another tty: that made a driver open
another device's port and change its baud rate, possibly the base MCU's. The
variable then holds the by-id path itself and a warning names the device, so
its driver fails on that path. The variables stay set because the launch files
read `HUSKY_IMU_PORT`, `DHT22_PORT` and `HUSKY_GPS_PORT` with `$(env ...)`,
which aborts the whole launch when a variable is unset.

## Safe shutdown

`scripts/system/husky_safe_shutdown.sh` ends a capture day. Its usage is in
the [services README](../systemctl_services/README.md#stopping); the design:

- Recording OFF is published latched on both rig topics, and those
  publishers stay alive until the camera units are stopped, so a buffer
  handler that (re)connects meanwhile also gets "off".
- "Files are settled" is judged from directory modification times: creating
  (or renaming into place) a file updates its folder's mtime, so the newest
  mtime of the session folders written in the last 10 min and their sensor
  subfolders says when the last file was written. The script waits for 3 s
  without a new file, at most 30 s.
- Both camera units are stopped in parallel, then `sensors`, then `sync`,
  then `shutdown -h now`.
- It runs as administrator and every privileged command goes through
  `sudo -n` with exactly the command line of a NOPASSWD rule of husky_manager's
  `src/web_manager/sudoers.d/husky-manager` (sudo matches the path and the
  arguments), so it never waits for a password.
- Every step has a timeout, a failed step is logged and the next one still
  runs, and a lock file allows one instance at a time.

Its tests are in [`test/`](../test/README.md).

## Logs

- systemd units log to the journal: `journalctl -u <unit>`. The journal is
  limited to 500 MB (50 MB files) and to 1000 messages per 30 s per service
  (`config/journald/husky.conf`), so a node stuck in an error loop can neither
  fill the disk nor bury the other services.
- roslaunch also writes per-node files to `~/.ros/log/<run id>/`: under
  `/root/.ros/log` for the root units and `/home/administrator/.ros/log` for
  roscore, the web manager, the GUIs and the shell functions.
  `husky_log_cleanup.timer` runs `scripts/system/clean_ros_logs.sh` every hour
  (and after boot if a run was missed): run folders not modified for 7 days
  are deleted, except the current one, and any `.log` file above 200 MB is
  emptied. Emptying instead of deleting frees the space even while the node
  still holds the file open.

## Battery: the emergency stop while standing still

The Husky `/status` topic shows where the battery power goes
(`rostopic echo /status`: `battery_voltage`, `mcu_and_user_port_current`,
`left_driver_current`, `right_driver_current`, `e_stop`). Measured on
2026-11-30 with the robot standing still at 27.7 V:

- e-stop released: the motor drivers draw about 33 W, the MCU and user port
  (OBC, sensors, capture) about 80 W, about 113 W in total;
- e-stop engaged: the drivers are unpowered (0 W, driver voltage about
  5.7 V) and the total drops to about 76 W, while the OBC, the sensors and the
  capture keep running.

Keep the e-stop engaged during static development and test sessions: it saves
about 30 % of the battery power for the tests in motion and prevents
accidental motion.
