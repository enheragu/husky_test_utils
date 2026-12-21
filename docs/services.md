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
| `nic_tuning` | `tune_gige_nics.sh`: RX rings, socket buffers, Ouster route; `phone_wifi.sh guard`: mobile data guard ([network.md](network.md)) | root | yes (oneshot) | no |
| `ptp_phc2sys` | waits for a trusted clock, stamps both PHCs, one `phc2sys` per NIC ([time_base.md](time_base.md)) | root | yes | on failure |
| `ptp_cameras_lidar` | one `ptp4l` grandmaster per NIC | root | yes | on failure |
| `roscore` | ROS master | administrator | yes | on failure |
| `husky_base` | `husky_base base.launch` (motors, teleop, wheel odometry) | root | yes | always |
| `sensors` | husky_manager `sensors_manager.launch` (Ouster, UM7, GNSS, GNSS time to chrony, DHT22) | root | yes | always |
| `localization` | husky_manager `localization_manager.launch` (EKFs, navsat) | root | yes | always |
| `husky_web_manager` | web manager, port 5050 | administrator | yes | on failure |
| `multispectral_gui`, `fisheye_gui` | camera GUIs, ports 5051 and 5052 | administrator | yes | on failure |
| `nav_gui` | husky_navigation's navigation GUI, port 5053 | administrator | yes, if installed | on failure |
| `slam` | husky_navigation `robot.launch mode:=localize` (LiDAR odometry, localization in the map, map session, black box) | administrator | yes | on failure |
| `autonomy` | husky_navigation `robot.launch mode:=autonomy` (route manager, planner, velocity gate) | administrator | never | no |
| `multispectral_cameras`, `fisheye_cameras` | multispectral_acquire's `launch_with_timestamp.sh multispectral` / `fisheye` (cameras, buffer handlers, session services) | administrator | no, on demand | no (the nodes respawn inside the launch) |
| `record_bag@slam`, `record_bag@calibration` | husky_navigation `deploy/record_bag.sh run <kind>`: rosbag of the raw sensor data ([below](#rosbags)) | administrator | never | on failure |
| `phone_wifi@on`, `phone_wifi@off` | `phone_wifi.sh`: WiFi to the iPhone's hotspot and back ([network.md](network.md#iphone-hotspot-for-rtk-corrections)), from the web manager | root | never | no (oneshot) |
| `husky_log_cleanup.timer` | hourly `clean_ros_logs.sh` (see Logs) | root | yes | - |
| `conky` | desktop widgets: `husky_conky_monitor.sh` waits for the X display and starts conky and the sensor checker as administrator | root | when enabled by hand | on failure |

`conky` is not handled by `install_system.sh`. It is a system unit (the
script it runs uses `sudo -u administrator`), enabled by hand with
`sudo systemctl enable /home/administrator/eeha/test_utils/systemctl_services/conky.service`.

The camera units run as administrator, so the dataset belongs to the user,
as with the shell functions below. They are started
from the web manager (through the sudoers rules of husky_manager). The shell
functions `husky_launch_multispectral_camera` and
`husky_launch_fisheye_cameras` do not use the units: they run the same launch
script in the foreground of the terminal.

## Boot order and dependencies

```
network ─ nic_tuning ─ ptp_phc2sys (after chrony, waits up to 90 s) ─ ptp_cameras_lidar
roscore ─ husky_base ─ sensors (after nic_tuning and PTP; waits up to 180 s for the Ouster) ─ localization ─ slam
        └ husky_web_manager ─ multispectral_gui, fisheye_gui, nav_gui
graphical.target ─ conky
on demand: multispectral_cameras, fisheye_cameras (after sensors, nic_tuning and PTP; need the data disk)
           autonomy (after slam)
           record_bag@slam, record_bag@calibration (after sensors; need the data disk)
```

- Drivers start after `nic_tuning` (the ring change resets the links) and
  after the PTP grandmaster: the FLIR locks to PTP reliably only when the
  grandmaster is already up, and the Ouster needs it when it initializes.
- The camera units have `RequiresMountsFor=/media/administrator/data`.
- Only `roscore` is *required* (`Requires=`). Everything else is *wanted*
  (`Wants=`) plus ordered (`After=`). systemd restarts a unit together with
  any unit it requires, also when that unit restarts on its own
  (`Restart=always`): with `Requires=`, a serial glitch of the base MCU would
  restart `sensors`, and a `sensors` restart (an Ouster drop, or "restart
  sensors" in the web manager) would restart both camera units, which would
  end the recording in course (a launch starts with recording off). With
  `Wants=` a restart stays in its own unit. A roscore restart still restarts
  everything: the new master has none of the parameters and registrations.
- Nothing depends on conky. It is ordered after `graphical.target`, which
  comes after the `multi-user.target` that wants `husky_base`, so an
  `After=`/`Wants=conky` in a boot unit makes an ordering cycle, and systemd
  breaks it by dropping units such as `husky_base` and `sensors` from the
  boot (`post_boot_check.sh` looks for "ordering cycle" in the boot log).

## Odometry, SLAM and autonomy

Three units, each usable without the next one:

- `localization` is the odometry (wheels, UM7, GNSS). It is always on: the
  captures store it and the SLAM needs its `odom → base_link`. It goes on if
  the SLAM stops or loses the LiDAR.
- `slam` places the robot in the map. It starts at boot, so the position in
  the map is there without anybody asking for it; next to a capture and the
  autonomy it leaves about 60 % of the CPU idle. Stop it in the web manager
  before running `robot.launch` by hand with another mode.
- `slam` and `autonomy` wait up to 20 s for a synchronised clock and refuse to
  start on one years off (dead CMOS battery, no NTP or GNSS yet;
  [time_base.md](time_base.md#the-rtc-problem)); the SLAM retries by itself.
- `autonomy` wants `slam` (starting it starts both) and is `PartOf=` it
  (stopping or restarting `slam` does the same to it). It has no `Restart=` and
  no `[Install]`, and starts disarmed: only the operator, in the navigation
  GUI, lets the robot move. Armed, it publishes to `/nav/cmd_vel`, the
  autonomy's own twist_mux input, below every human input. husky_base loads
  that input from husky_manager's `config/husky_control_extras.yaml` through
  `HUSKY_CONFIG_EXTRAS`, which `husky_setup.sh` exports.

The three navigation units call `husky_nav_setup` after the usual environment:
husky_navigation is a separate workspace (`HUSKY_NAV_WS`, default
`~/nav_ws`) whose Python packages go first on the path, and the capture keeps
the system ones. Without that workspace, `slam` and `autonomy` refuse to start
(`AssertPathExists=`) and `nav_gui` is skipped at boot (`ConditionPathExists=`).

## Rosbags

`record_bag@slam` and `record_bag@calibration` run husky_navigation's
`deploy/record_bag.sh`, which knows what each bag has. The web manager's
*Rosbags* switches and the script in a terminal (`record_bag.sh start|stop|status`)
control the same units. They are units, not children of the web manager,
because systemd stops a service together with all its children: a restart of
the web manager would cut the bag. The recorder gets SIGINT, closes the bag
and exits; one that dies goes on in a new folder.

## Clean stops

Each `ExecStart` sources `husky_setup.sh` in a `bash -c` and then `exec`s
roslaunch (or roscore, or the camera launch script, which itself `exec`s
roslaunch). With `KillMode=mixed` and `KillSignal=SIGINT`, systemd sends
SIGINT to the main process only, so the main process must be roslaunch
itself: roslaunch then stops its nodes in order and the buffer handlers
finish writing. Without the `exec`, SIGINT would go to bash, roslaunch would
never see it, and every stop would end in SIGKILL after `TimeoutStopSec`,
killing the buffers mid-write. The camera and sensors units allow 45 s
(`TimeoutStopSec=45`); a clean stop of the multispectral capture takes about
3 s.

## Restart policies

- `husky_base`, `sensors`, `localization`: `Restart=always`, because
  roslaunch exits with status 0 when a `required` node dies (for example a
  serial device lost), which `on-failure` would not restart. A
  `systemctl stop` is never followed by a restart.
- The PTP units start two daemons in one `bash -c '... & ... & wait -n;
  exit 1'`: if either exits, the unit fails and systemd restarts both.
- The camera units have no `Restart=`: inside the launch the camera nodes
  respawn on their own and the session continues in the same folder
  (checked by `scripts/acceptance/respawn_test.sh`).

## The Ouster at boot

After a cold power-on the Ouster boots slower than the OBC, and the Ouster
driver cannot configure a sensor that does not answer yet.
`sensors.service` therefore runs `scripts/system/wait_ouster.sh` first. It
polls `http://169.254.252.240/api/v1/system/firmware` every 3 s and re-applies
the /32 route on every try. It returns as soon as the API answers, and after
180 s it logs a warning and returns anyway, so that GNSS (and with it the GNSS
time for chrony), the UM7 and the DHT22 start without the Ouster. The launch
survives a missing Ouster because its nodes respawn instead of being required
(husky_manager `docs/ouster_driver.md`).

## Serial adapters

`husky_setup.sh` finds the USB serial adapters by their `/dev/serial/by-id`
names:

| variable | device | by-id name |
|---|---|---|
| `HUSKY_PORT` | base MCU (Prolific) | `usb-Prolific_Technology_Inc._USB-Serial_Controller_D-if00-port0` |
| `IMU_PORT`, `HUSKY_IMU_PORT` | UM7 IMU (FTDI) | `usb-FTDI_TTL232R-3V3_FTCEUT0Q-if00-port0` |
| `DHT22_PORT` | DHT22 on an ESP8266 (CH340) | `usb-1a86_USB_Serial-if00-port0` |
| `HUSKY_GPS_PORT` | TS100 GNSS | `/dev/ttyS0` (on-board UART) |

A missing adapter is never replaced by another tty: a driver would then open
another device's port and change its baud rate, possibly the base MCU's. The
variable then holds the by-id path itself and a warning names the device, so
its driver fails on that path. The variables stay set because the launch files
read `HUSKY_IMU_PORT`, `DHT22_PORT` and `HUSKY_GPS_PORT` with `$(env ...)`,
which aborts the whole launch when a variable is unset.

## Safe shutdown

`scripts/system/husky_safe_shutdown.sh` ends the day. Its usage is in
the [services README](../systemctl_services/README.md#stopping); the design:

- `autonomy` goes first, so the robot is not moving while the rest stops.
- Recording OFF is requested from each rig's recording owner, through
  `/<rig>/recording_control/set_recording` (`data: false`); the script never
  publishes the recording topics. A rig whose service is absent has nothing
  to stop.
- "Files are settled" is judged from directory modification times: creating
  (or renaming into place) a file updates its folder's mtime, so the newest
  mtime of the session folders written in the last 10 min and their sensor
  subfolders says when the last file was written. The script waits for 3 s
  without a new file, at most 30 s.
- The units that write data (both camera units and `slam`, which closes its map
  session) are stopped in parallel. Any `rosbag record` (the `record_bag@` units,
  or one started by hand) then gets SIGINT and up to 20 s: a recorder killed by the power-off leaves its
  last bag as `.active`, to be reindexed. `sensors` is next, then `sync`, then
  `shutdown -h now`.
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
  `/root/.ros/log` for the root units (`husky_base`, `sensors`,
  `localization`) and `/home/administrator/.ros/log` for roscore, the web
  manager, the GUIs, the camera and navigation units and the shell functions.
  `husky_log_cleanup.timer` runs `scripts/system/clean_ros_logs.sh` every hour
  (and after boot if a run was missed): run folders not modified for 7 days
  are deleted, except the current one, and any `.log` file above 200 MB is
  emptied. Emptying instead of deleting frees the space even while the node
  still holds the file open.

## Battery: the emergency stop while standing still

The Husky `/status` topic shows where the battery power goes
(`rostopic echo /status`: `battery_voltage`, `mcu_and_user_port_current`,
`left_driver_current`, `right_driver_current`, `e_stop`). Measured with the
robot standing still at 27.7 V:

- e-stop released: the motor drivers draw about 33 W, the MCU and user port
  (OBC, sensors, capture) about 80 W, about 113 W in total;
- e-stop engaged: the drivers are unpowered (0 W, driver voltage about
  5.7 V) and the total drops to about 76 W, while the OBC, the sensors and the
  capture keep running.

Keep the e-stop engaged during static development and test sessions: it saves
about 30 % of the battery power for the tests in motion and prevents
accidental motion.
