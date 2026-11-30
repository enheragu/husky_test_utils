# Python Utilities

Scripts for GPS data processing and Harxon TS100 Smart Antenna serial configuration.

## Dependencies

```sh
xargs sudo apt-get install < requirements
```

The Qt GUI also needs PyQt6 and `gps_parser_map.py` needs matplotlib, numpy and PyYAML.

On the Husky the antenna is on the on-board serial port `/dev/ttyS0` at 115200 baud. It must be free: stop `sensors.service` (its GNSS driver holds the port) before using any of these tools on it, and start it again afterwards.

## Scripts

### ts100_enable_time_logs.py

Configures the TS100 for the GNSS time of the capture. Out of the box it only sends GPGGA, which has no date. The script adds GPRMC and GPZDA (UTC date and time) and GPGSA/GPGSV (DOP, satellites in view and their signal strength, to judge a poor fix) at 1 Hz, keeps GPGGA and saves the configuration in the receiver. nmea_navsat_driver (Husky fork) then publishes the receiver's UTC time on `/time_reference`, which husky_manager passes to chrony ([docs/time_base.md](../docs/time_base.md)).

```sh
sudo systemctl stop sensors.service
python3 ts100_enable_time_logs.py --read-only     # only show which sentences the receiver sends now
python3 ts100_enable_time_logs.py --dry-run       # show the commands it would send
python3 ts100_enable_time_logs.py                 # configure and save [-p /dev/ttyS0] [-b 115200]
sudo systemctl start sensors.service
```

It prints the sentences received in a few seconds before and after, and the receiver's reply to each command. It uses the same command protocol as the GUIs (`$CFG GNSS`, `LOG <msg> ONTIME <s>`, `saveconfig`, `$CFG QUIT`); to stop a sentence again, send `$CFG GNSS`, `UNLOG <msg>`, `saveconfig`, `$CFG QUIT`, e.g. from the GUI. The Husky's receiver (PROINFO TS108PRO-V1R0, software V003.01.21) was configured with it on 2026-11-27; run it again only after a receiver reset or replacement.

### gps_parser_map.py

Parses GPS topic data (from `rostopic echo /gnss/fix` dumps), computes haversine distances between points, and projects trajectories with covariance-based error ellipses onto a map image.

### gui_antena_config.py / gui_antena_config_qt.py

Serial GUI for configuring the Harxon TS100 Smart Antenna: send `$CFG` commands, set NMEA output rates, and configure base station coordinates (latitude, longitude, altitude).

Two versions are available: Tkinter and PyQt6. On the Husky use `-p /dev/ttyS0`.

```sh
python3 gui_antena_config.py [-p PORT] [-b BAUDRATE] [-d]
python3 gui_antena_config_qt.py [-p PORT] [-b BAUDRATE] [-d]
```

| Argument | Default | Description |
|----------|---------|-------------|
| `-p PORT` | `/dev/ttyUSB0` | Serial port for the antenna |
| `-b BAUDRATE` | `115200` | Communication baud rate |
| `-d` | off | Debug mode with a dummy serial port |

<p align="center">
  <img src="../media/serial_port_GPS_antenna_interface.png" width="350" alt="Tkinter antenna configuration GUI" title="Tkinter version of the Harxon TS100 antenna configuration interface"/>
  <img src="../media/serial_port_GPS_antenna_interface_qt.png" width="350" alt="PyQt6 antenna configuration GUI" title="PyQt6 version of the Harxon TS100 antenna configuration interface"/>
</p>
