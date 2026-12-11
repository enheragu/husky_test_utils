# Shell Scripts

Shell environment and helper scripts for operating the Husky UGV. `husky_setup.sh` is sourced from `~/.bashrc` (interactive shells) and by the systemd units.

## Quick Start

```sh
# 1. Setup ROS environment (runs automatically on login)
husky_ros_setup

# 2. (Re)start the sensors (LiDAR, GPS, IMU, DHT22); also reports the PTP state
husky_launch_sensors

# 3. Live frequency table of the sensor topics
husky_check_sensors
```

## Main Functions

| Function | Description |
|----------|-------------|
| `husky_ros_setup` | Source the catkin workspace (`~/husky_noetic_ws`), set `ROS_MASTER_URI`/`ROS_HOSTNAME`, mount the data disk, export device addresses and serial ports, bind the F-keys |
| `husky_nav_setup` | Add the husky_navigation workspace (`HUSKY_NAV_WS`, default `~/nav_ws`) to this terminal; not part of `husky_ros_setup` |
| `husky_launch_base` | Restart `husky_base.service` (motors, teleop, odometry) |
| `husky_launch_sensors` | Report the PTP state, restart `sensors.service` |
| `husky_launch_localization` | Report the PTP state, restart `localization.service` (dual EKF + NavSat) |
| `husky_launch_multispectral_camera` | Run the Multispectral rig (Basler RGB + FLIR LWIR) in this terminal with multispectral_acquire's `launch_with_timestamp.sh` (not through `multispectral_cameras.service`). Every recording gets its own session folder, named after its start time. It follows the capture mode set in the web manager (normal or calibration) |
| `husky_launch_fisheye_cameras` | Same for the Fisheye rig (front + rear Basler) |
| `husky_multispectral_start_store` / `husky_multispectral_stop_store` | Recording on/off for the Multispectral rig (calls `/Multispectral/recording_control/set_recording`) |
| `husky_fisheye_start_store` / `husky_fisheye_stop_store` | Recording on/off for the Fisheye rig (calls `/Fisheye/recording_control/set_recording`) |
| `husky_phone_wifi add "<iPhone name>"` / `on` / `off` | Save an iPhone's hotspot, move the robot to it and back to its router, to get RTK corrections ([docs/network.md](../docs/network.md#iphone-hotspot-for-rtk-corrections)) |
| `husky_check_sensors` | Live frequency table for all sensor topics (`husky_manager check.launch`) |
| `husky_make` | Build `~/husky_noetic_ws` (Release) from any folder |

**F-key shortcuts** (interactive terminal only): F5=base, F6=sensors, F7=localization, F8=multispectral, F9=fisheye, F10=sensor check.

The PTP report (`_husky_ptp_status`) shows whether `ptp_phc2sys` and `ptp_cameras_lidar` are active, the clock state when PTP started and the Ouster's PTP port state (`SLAVE` = locked). It changes nothing.

## Environment

`husky_ros_setup` exports, among others:

| Variable | Value |
|----------|-------|
| `HUSKY_LIDAR_IP`, `HUSKY_LIDAR_IP_DEST` | Ouster address, and the enp2s0 address it sends to |
| `MULTISPECTRAL_VISIBLE_IP`, `MULTISPECTRAL_LWIR_IP`, `FRONTAL_FISHEYE_IP`, `REAR_FISHEYE_IP` | GigE camera addresses |
| `HUSKY_PORT`, `IMU_PORT` (`HUSKY_IMU_PORT`), `DHT22_PORT`, `HUSKY_GPS_PORT` | serial ports of the base MCU, the UM7 IMU, the DHT22 and the GNSS receiver |
| `HUSKY_URDF_EXTRAS`, `HUSKY_IMU_*`, `HUSKY_LIDAR_XYZ/RPY` | URDF extras and sensor poses |
| `HUSKY_CONFIG_EXTRAS` | husky_manager's `config/husky_control_extras.yaml`, loaded last by Clearpath's husky_control: the twist_mux inputs with the autonomy's `nav/cmd_vel` (not set, with a warning, if the file is missing) |

The USB serial adapters are found by their `/dev/serial/by-id` names. A missing adapter prints a warning and its variable keeps the by-id path, so its driver fails on that path instead of opening another device's port ([docs/services.md](../docs/services.md#serial-adapters)).

## Files

| File | Purpose |
|------|---------|
| `husky_setup.sh` | Main entry point: sources everything, defines the user-facing functions and F-key bindings |
| `husky_private_functions.sh` | Internal helpers: device addresses, serial ports, PTP report, URDF setup |
| `log_utils.sh` | Logging helpers with color formatting |
| `husky_conky_monitor.sh` | Launcher for the Conky desktop widgets (run by `conky.service`) |
| [install/install_system.sh](install/install_system.sh) | The system installer ([README](../README.md#system-installation)) |
| [ptp/](ptp/) | `clock_state.sh` (is the clock trustworthy?) and `wait_clock_sync.sh` (used by `ptp_phc2sys.service`), see [docs/time_base.md](../docs/time_base.md) |
| [system/](system/) | Run by units and the installer: NIC tuning, Ouster route and NetworkManager hook, Ouster wait, ROS log cleanup ([docs/network.md](../docs/network.md), [docs/services.md](../docs/services.md)); `husky_safe_shutdown.sh` to end a capture day ([usage](../systemctl_services/README.md#stopping)) |
| [acceptance/](acceptance/README.md) | Acceptance tools |

## GPS Base Station Setup

The base station coordinates are set over serial with the antenna configuration GUI of [python/](../python/README.md#gui_antena_configpy--gui_antena_config_qtpy) (on the Husky `-p /dev/ttyS0`, with `sensors.service` stopped).
