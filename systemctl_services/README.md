# Systemd Services

Unit files of the Husky software stack. The files in `/etc/systemd/system/`
are symlinks into this folder, so editing a unit here and running
`sudo systemctl daemon-reload` deploys it. Why the units are ordered,
connected and stopped the way they are: [docs/services.md](../docs/services.md).

## Units

| unit | starts | runs as | at boot |
|---|---|---|---|
| `nic_tuning` | RX rings, socket buffers and the Ouster route (`scripts/system/tune_gige_nics.sh`), mobile data guard (`scripts/system/phone_wifi.sh guard`) | root | yes |
| `ptp_phc2sys` | waits for a trusted clock, then keeps both sensor-NIC PHCs on the system clock | root | yes |
| `ptp_cameras_lidar` | PTP grandmaster (`ptp4l`) on enp1s0 (cameras) and enp2s0 (Ouster), configs in [`../config/ptp/`](../config/ptp/) | root | yes |
| `roscore` | ROS master | administrator | yes |
| `husky_base` | Husky drivers: motors, teleop, wheel odometry | root | yes |
| `sensors` | Ouster, UM7 IMU, GNSS (+ GNSS time to chrony), DHT22 (husky_manager `sensors_manager.launch`) | root | yes |
| `localization` | EKFs and navsat (husky_manager `localization_manager.launch`) | root | yes |
| `husky_web_manager` | web manager, port 5050 | administrator | yes |
| `multispectral_gui` | Multispectral camera GUI, port 5051 | administrator | yes |
| `fisheye_gui` | Fisheye camera GUI, port 5052 | administrator | yes |
| `nav_gui` | navigation GUI, port 5053 (husky_navigation); skipped if husky_navigation is not installed | administrator | yes |
| `slam` | LiDAR odometry, localization in the map and map session (husky_navigation `robot.launch mode:=localize`) | administrator | yes |
| `autonomy` | route manager, planner and velocity gate (husky_navigation `robot.launch mode:=autonomy`), always disarmed at the start | administrator | never |
| `multispectral_cameras` | Multispectral rig: Basler visible + FLIR LWIR, buffer handlers, session services | administrator | no, on demand |
| `fisheye_cameras` | Fisheye rig: front + rear Basler | administrator | no, on demand |
| `record_bag@slam`, `record_bag@calibration` | rosbag of the raw sensor data, the second one with the Multispectral cameras (husky_navigation `deploy/record_bag.sh`) | administrator | never |
| `phone_wifi@on`, `phone_wifi@off` | moves the robot's WiFi to the iPhone's hotspot and back (`scripts/system/phone_wifi.sh`), from the web manager | root | never |
| `husky_log_cleanup.timer` | hourly `husky_log_cleanup.service`: old and oversized ROS logs | root | yes |
| `conky` | desktop widgets (see [Conky](../README.md#conky-desktop-monitor)) | root, conky as administrator | enabled by hand |

## Installation

[`scripts/install/install_system.sh`](../scripts/install/install_system.sh)
links every unit except `conky`, enables all of them except the two camera
units, `autonomy`, `record_bag@` and `phone_wifi@` (started on demand) and `husky_log_cleanup.service` (started by its
timer), and masks the stock linuxptp `ptp4l` and `phc2sys` units (see the
[README](../README.md#system-installation) for everything else it does):

```sh
sudo bash ~/eeha/test_utils/scripts/install/install_system.sh --check   # report what differs
sudo bash ~/eeha/test_utils/scripts/install/install_system.sh           # apply it
```

`conky` is enabled by hand:

```sh
sudo systemctl enable /home/administrator/eeha/test_utils/systemctl_services/conky.service
```

## Boot order

```
nic_tuning ─ ptp_phc2sys ─ ptp_cameras_lidar
roscore ─ husky_base ─ sensors ─ localization ─ slam ─ (autonomy)
        └ husky_web_manager ─ multispectral_gui, fisheye_gui, nav_gui
```

`sensors` and the camera units start after `nic_tuning` and the PTP
grandmaster. The camera units also need the data disk
(`/media/administrator/data`).

## Starting and stopping

The camera units are started and stopped from the web manager, or with
`sudo systemctl start|stop multispectral_cameras` (or `fisheye_cameras`). A
stop is clean: the launch gets SIGINT and has up to 45 s to close the cameras
and finish writing. The shell functions `husky_launch_multispectral_camera`
and `husky_launch_fisheye_cameras` do not use the units: they run the same
launch in the terminal.

`slam` starts at boot; it and `autonomy` are started and stopped from the web
manager or the navigation GUI. Starting `autonomy` also starts `slam`; stopping
`slam` stops `autonomy`. The robot moves on its own only after the operator arms it in the
navigation GUI.

The rosbags are started and stopped with the *Rosbags* switches of the web
manager, or with `~/eeha/husky_navigation/deploy/record_bag.sh start|stop slam|calibration`.

### Stopping

To end a capture day, run as administrator:

```sh
~/eeha/test_utils/scripts/system/husky_safe_shutdown.sh                 # stop everything safely, then power off
~/eeha/test_utils/scripts/system/husky_safe_shutdown.sh --no-poweroff   # stop everything, stay on
~/eeha/test_utils/scripts/system/husky_safe_shutdown.sh --dry-run       # only report what it would do
```

It stops `autonomy` first, so the robot stands still, turns recording off on both rigs through their recording owners
(`/<rig>/recording_control/set_recording`), waits until no new file has been written for
3 s (at most 30 s), stops `multispectral_cameras`, `fisheye_cameras` and
`slam`, closes any `rosbag record` still running, stops `sensors`, runs `sync`
and powers off. It never asks for a password: it needs
the NOPASSWD rules of husky_manager's `src/web_manager/sudoers.d/husky-manager`
(installed by `install_system.sh`), including `/usr/sbin/shutdown -h now`.
`--help` lists the other options. Exit codes: 0 done, 1 usage error, 2 done
with warnings, 3 power-off refused, 4 already running. Log:
`journalctl -t husky_safe_shutdown`.

## Useful commands

```sh
# Status and logs of a unit
systemctl status sensors.service
journalctl -u sensors.service --no-pager -n 50

# PTP health (see docs/time_base.md)
journalctl -u ptp_phc2sys -n 4 --no-pager -o cat      # "sys offset" should be tens of ns
journalctl -u ptp_cameras_lidar --no-pager -o cat | tail

# Health check after boot, acceptance capture (see ../scripts/acceptance/README.md)
~/eeha/test_utils/scripts/acceptance/post_boot_check.sh
~/eeha/test_utils/scripts/acceptance/run_acceptance_capture.sh <tag> 300

# Clear the whole journal
sudo journalctl --rotate && sudo journalctl --vacuum-time=1s
```
