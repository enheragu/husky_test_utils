# Husky Test Utils

Operational infrastructure for the Clearpath Husky UGV and its multispectral capture: the system configuration of the on-board computer (time base, PTP, sensor network, systemd services, one installer), the shell environment, acceptance tools, the desktop monitor (Conky), GNSS receiver tools and URDF extras.

## Overview

| Directory | Description |
|-----------|-------------|
| [scripts/](scripts/) | Shell environment (`husky_setup.sh`: ROS setup, device addresses and serial ports, F-key shortcuts), the system installer ([install/](scripts/install/)), clock and PTP helpers ([ptp/](scripts/ptp/)), network, boot and shutdown scripts ([system/](scripts/system/)) and the [acceptance tools](scripts/acceptance/) |
| [systemctl_services/](systemctl_services/) | systemd units of the whole robot software stack |
| [config/](config/) | `ptp4l` configuration per sensor NIC, journald limits |
| [docs/](docs/) | How and why: [time base and PTP](docs/time_base.md), [sensor network](docs/network.md), [system services](docs/services.md), [reading the acceptance results](docs/acceptance.md) |
| [monitor/](monitor/) | 3 Conky desktop widgets: process status, sensor data, network traffic |
| [python/](python/) | GNSS tools: TS100 antenna configuration (GUIs and the GNSS time sentences), GPS trajectory parser |
| [test/](test/) | Tests of the safe-shutdown script and the blur estimate |
| [urdf/](urdf/) | Extra URDF frames for the Husky description: Ouster, camera mount, visible and LWIR cameras, GPS antenna, and rviz meshes |
| [rviz/](rviz/) | Preconfigured RViz layout for map visualization |

## System installation

Everything outside ROS that the capture needs is applied by one idempotent script, run on the robot:

```sh
sudo bash ~/eeha/test_utils/scripts/install/install_system.sh --check   # report what differs, change nothing
sudo bash ~/eeha/test_utils/scripts/install/install_system.sh           # apply what differs (asks first)
```

| item | what it does |
|------|--------------|
| units | links the units of [systemctl_services/](systemctl_services/) into `/etc/systemd/system`, enables them (not the camera units, which are started on demand, nor the log cleanup service, which its timer starts), removes links to units that no longer exist, reloads systemd when a linked unit file changed, masks the stock linuxptp `ptp4l` and `phc2sys` units |
| journald | journal size and rate limits |
| dhcpcd | leaves the sensor NICs enp1s0 and enp2s0 to NetworkManager |
| enp2s0 | static address 169.254.123.145/16 (the Ouster's destination) |
| nm-hook | NetworkManager hook that keeps the route to the Ouster |
| sudoers | husky_manager's NOPASSWD rules (web manager, safe shutdown), validated with `visudo` |
| chrony | GNSS time as a chrony reference clock (husky_manager), reverted if chrony does not start with it |
| ouster | Ouster static IP 169.254.252.240/16 and phase lock, both saved in the sensor |

Each apply run saves the files it changes and a generated `undo.sh` in `/root/husky_backups/install_<timestamp>/`. The dhcpcd and NetworkManager changes take effect at the next boot; restart the affected services or reboot after an apply. The reasons behind each item are in [docs/](docs/).

Assumed paths: this repository at `/home/administrator/eeha/test_utils` (the units use absolute paths), husky_manager at `/home/administrator/husky_noetic_ws/src/husky_manager`, and `/home/administrator/husky_setup.sh` loading [scripts/husky_setup.sh](scripts/husky_setup.sh) (the units and the acceptance tools source it).

Not done by the installer:
- `conky.service` is enabled by hand ([systemctl_services/README.md](systemctl_services/README.md#installation)).
- The TS100 GNSS receiver is configured once with [python/ts100_enable_time_logs.py](python/README.md#ts100_enable_time_logspy); the configuration is saved in the receiver.
- The OBC's CMOS battery is dead: until it is replaced, the clock is only right once NTP or GNSS corrects it ([docs/time_base.md](docs/time_base.md)).

## Shell Environment

The entry point is `husky_setup.sh`, sourced from `~/.bashrc` and by the systemd units. `husky_ros_setup` sources the catkin workspace, sets the ROS master, mounts the data disk and exports the device addresses and serial ports; the other functions start the parts of the robot. F-key shortcuts in an interactive terminal: F5 base, F6 sensors, F7 localization, F8 multispectral cameras, F9 fisheye cameras, F10 sensor check. All functions: [scripts/README.md](scripts/README.md).

## Systemd Services

The robot software runs as systemd units: PTP and NIC tuning, roscore, the Husky base, sensors, localization, the web manager and the GUIs at boot, and the two camera rigs, the SLAM and the autonomy on demand. Unit list, users and usage: [systemctl_services/README.md](systemctl_services/README.md); boot order, dependencies, clean stops and logs: [docs/services.md](docs/services.md).

To end the day without losing data (it stops the autonomy, the captures, the SLAM and any rosbag), run `scripts/system/husky_safe_shutdown.sh` ([usage](systemctl_services/README.md#stopping)).

## Acceptance Tools

[scripts/acceptance/](scripts/acceptance/README.md) checks the whole chain on the robot: a post-boot check of time base, PTP, sensor network and services, a repeatable acceptance capture with a live sensor probe and dataset checks, and a camera respawn test. How to read their results: [docs/acceptance.md](docs/acceptance.md).

## Conky Desktop Monitor

Three desktop widgets providing at-a-glance system status, started by `conky.service`:

| Widget | File | Position | Content |
|--------|------|----------|---------|
| **Main** | `monitor/conkyrc` | Top-right (full height) | ARVC logo, process status (5 services), sensor readings, camera status, hardware IPs, PTP offsets |
| **Shortcuts** | `monitor/conkyrc_command` | Bottom-left column | F-key reference card |
| **Network** | `monitor/conkyrc_network` | Bottom-left column | Per-interface (enp1s0/enp2s0/wlp3s0) upload/download speed with graphs |

Process status and sensor readings are generated by Lua scripts (`main.lua` → `check_processes.lua` + `process_txt.lua`) that parse live data from `check_sensors.py` output files.

<p align="center">
  <img src="media/concky_interface_view.png" width="600" alt="Conky desktop monitor" title="Conky desktop widgets showing process status, sensor data, network traffic and F-key shortcuts"/>
</p>

## GNSS Tools

| Script | Description |
|--------|-------------|
| `ts100_enable_time_logs.py` | Enables the TS100 sentences with UTC date and time (RMC, ZDA) and satellite data (GSA, GSV) that the GNSS time of the capture needs |
| `gui_antena_config_qt.py` | PyQt6 serial GUI for the Harxon TS100 Smart Antenna: send $CFG commands, configure NMEA rates, set base station position |
| `gui_antena_config.py` | Tkinter version of the antenna config GUI |
| `gps_parser_map.py` | Parse `rostopic echo /gnss/fix` dumps, compute haversine distances, project GPS trajectories with error ellipses onto a map image |

See [python/README.md](python/README.md) for usage.

<p align="center">
  <img src="media/serial_port_GPS_antenna_interface.png" width="350" alt="Tkinter antenna configuration GUI" title="Tkinter version of the Harxon TS100 antenna configuration interface"/>
  <img src="media/serial_port_GPS_antenna_interface_qt.png" width="350" alt="PyQt6 antenna configuration GUI" title="PyQt6 version of the Harxon TS100 antenna configuration interface"/>
</p>

## URDF

`urdf/husky_extras.urdf.xacro` adds fixed-joint frames to the Husky TF tree: `os_sensor` (Ouster) on `top_plate_link`, the camera mount below the Ouster with the visible and LWIR camera frames and their optical frames, and `gps_link` on `top_plate_front_link`. Frames, measurements and meshes: [urdf/README.md](urdf/README.md).

## Tests

[test/](test/README.md): the safe-shutdown script against stubbed `sudo`, `systemctl`, `rostopic` and `rosservice`, and the blur estimate on a synthetic session, run with `test/run_docker.sh`.

## Related Repositories

| Repository | Relation |
|------------|----------|
| [husky_manager](https://github.com/enheragu/husky_manager) | Launch files, web manager (port 5050), sensor checker, GNSS time to chrony, Ouster PTP guard, sudoers rules; run by the systemd units defined here |
| [multispectral_acquire](https://github.com/enheragu/multispectral_acquire) | Camera drivers, buffer sync pipeline and camera GUIs; run by the `multispectral_cameras`, `fisheye_cameras`, `multispectral_gui` and `fisheye_gui` units |
| [husky_navigation](https://github.com/enheragu/husky_navigation) | SLAM, autonomous navigation and its GUI; run by the `slam`, `autonomy` and `nav_gui` units |
| [nmea_navsat_driver](https://github.com/enheragu/nmea_navsat_driver) | GNSS driver fork that publishes the receiver's UTC time (needs the sentences enabled by `ts100_enable_time_logs.py`) |
