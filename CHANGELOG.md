# Changelog

Note: the version is defined in the [VERSION](VERSION) file at the root of the repository (this repository is not a ROS package, so it has no `package.xml`).

Versioning note: semantic versioning. Minor releases mark visible feature jumps; patch releases cover bugfixes and maintenance updates, including docs/help polish that does not change behavior. Renamed services, shell functions or environment variables count as breaking changes. Versions prior to 1.0.0 were reconstructed from the git history, each pinned to the last commit of its version.

## Unreleased
- Feature: the SLAM and the autonomy no longer start on a clock years off (dead CMOS battery and no NTP or GNSS yet): they wait up to 20 s and say how to set it (lab cable, outdoors, or from a PC); the SLAM then starts by itself once the clock is right, so the clock is never stepped under it. The check after booting fails on a clock that is not synchronised and on ROS services started before the clock was set. Run `sudo systemctl daemon-reload` after updating.
- Feature: services for the SLAM, the autonomous navigation and its GUI (husky_navigation). The GUI and the SLAM start at boot, the autonomy on demand and always disarmed; run the system installer again after updating.
- Feature: services for the SLAM and calibration rosbags (`record_bag@`), used by the web manager's *Rosbags* switches; run the system installer again after updating.
- Feature: the safe shutdown stops everything: first the autonomy, then the captures, the SLAM and any rosbag being recorded.
- Feature: the robot can use an iPhone's hotspot to get RTK corrections (`husky_phone_wifi`, or the web manager's Network card), without spending mobile data on anything else. The robot leaves its router only once it sees the hotspot; run the system installer again after updating.
- Breaking: the environment variables `HUSKY_CONTROLLER_TOPICS`, `HUSKY_SENSORS_TOPICS` and `HUSKY_LOCALZATION_TOPICS` are gone; nothing used them and most of their topics no longer existed. To record an outing for the SLAM, use the web manager's *Rosbags* switches or husky_navigation's `deploy/record_bag.sh`.
- Bugfix: the robot model had the GPS antenna 16 cm too far ahead and 20 cm too high, and the LiDAR 5.5 cm too high and without its small tilt (0.6 deg). Everything recorded before carries the old values ([urdf/README.md](urdf/README.md)).
- Bugfix: the desktop widgets and the web manager showed the WiFi address of an old network; they now show the current one (`HUSKY_WIFI_IP` is gone).
- Bugfix: the check after booting took any clock offset of the log, however old, and any past change of state of the PTP ports; it now looks at the last five minutes and at the present state of both ports.
- Bugfix: booted without the lab cable, the robot had no LiDAR for 5.5 minutes, because another network connection could take its network port. The system installer gives the ports of the LiDAR and the cameras to their own connections; run it again after updating.
- The acceptance capture can make several recordings and checks the session folder of each one (one folder per recording since multispectral_acquire 1.1.0).
- Feature: the autonomy drives through its own twist_mux input, below the joystick, the keyboard and the interactive markers (needs husky_manager with `config/husky_control_extras.yaml`); run the system installer again after updating and restart the base.

## [1.0.1](https://github.com/enheragu/test_utils/tree/v1.0.1) - 2026-11-30
- Feature: offline estimate of the motion blur of every visible frame from its exposure and the IMU (`blur_estimate.py`).
- Bugfix: the capture analysis printed the visible exposure in the wrong unit; it also reports the gain of every frame.
- The system installer removes an obsolete NetworkManager hook of the camera network port; run it again after updating.
- Docs: checked against the code (camera units run as the user, safe shutdown through each rig's recording owner, Ouster static IP in the installer, acceptance outputs, camera frames of the URDF) and limited to the current design.

## [1.0.0](https://github.com/enheragu/test_utils/tree/v1.0.0) - 2026-11-30
- Breaking: `multiespectral` is now `multispectral` in the camera and GUI services, the shell functions and the environment variables; run the system installer again after updating, so the old service links are removed.
- Feature: trusted time base at boot. The clock is judged against the last time it was known good, PTP starts only on a trusted clock and runs on both sensor NICs (the Ouster had no grandmaster), and the Ouster is phase-locked so its sweep crosses the camera view at mid-exposure.
- Feature: robust network and services. The Ouster route survives link changes, NIC tuning stops camera frame drops, a missing Ouster no longer stops the other sensors, an ordering cycle no longer drops services at boot, the capture services stop cleanly, run as the user and need the data disk, and logs are size-limited.
- Feature: one system installer for everything the capture needs outside ROS, with a check mode and an undo for each run.
- Feature: safe shutdown. One command stops recording on both rigs, waits for the last files, stops the capture services and powers off.
- Feature: acceptance tools: sensor probe, test capture and analysis, camera restart test and post-boot check.
- Feature: TS100 configuration tool that adds the date, time and satellite sentences GNSS time needs, and shell shortcuts to start and stop storing on each rig.
- Bugfix: the LiDAR time check of the setup functions started a second, conflicting PTP daemon; it now only reports the PTP state.

## [0.7.1](https://github.com/enheragu/test_utils/commit/cb433f4) - 2026-03-10
- Feature: script that removes the extra link-local address added to the camera NIC configured with a manual IP.
- Bugfix: a helper file of the GNSS antenna GUI was missing.
- Docs: READMEs with screenshots of every GUI.

## [0.7.0](https://github.com/enheragu/test_utils/commit/359172f) - 2026-02-10
- Feature: PTP services for the cameras and the LiDAR, with the sync state in the conky monitor.
- Feature: one system service per part of the robot (base, sensors, localization, cameras and GUIs of both rigs, web manager), and a conky panel with the commands.
- Feature: the DHT22 port is detected automatically.
- Bugfix: stopping a service gives the cameras and the LiDAR time to disconnect from the hardware.

## [0.6.0](https://github.com/enheragu/test_utils/commit/c6ff8f6) - 2025-06-04
- Feature: conky monitor on the robot desktop, started at boot, with the ROS processes, the sensors and the network interfaces.
- Feature: setup functions for the multispectral and fisheye cameras (the FLIR camera needs no setup function of its own).
- Feature: base and sensors started by system services, cameras by a launch command; updated robot and ROS network configuration.
- Bugfix: the key bindings are only set in an interactive terminal.

## [0.5.0](https://github.com/enheragu/test_utils/commit/a8e1e9e) - 2024-11-21
- Feature: Qt version of the GNSS antenna configuration GUI.
- Feature: first system services to start the base and the sensors, and updated setup functions and RViz map view.

## [0.4.1](https://github.com/enheragu/test_utils/commit/289aba7) - 2023-10-19
- Bugfix: the IMU port was not exported by the setup functions.

## [0.4.0](https://github.com/enheragu/test_utils/commit/97d0251) - 2023-01-13
- Feature: shortcut to launch the localization.
- Feature: the IMU gyros are zeroed at setup, and the robot model has the IMU at its new mounting position.
- Feature: GNSS antenna GUI with the choice of messages to output and a button to turn them off.

## [0.3.0](https://github.com/enheragu/test_utils/commit/3bd8e3a) - 2022-10-18
- Feature: Husky extras in the URDF, with corrected sensor coordinates, and IMU and LiDAR settings as in the Husky documentation.
- Feature: shortcuts for RViz (with a navigation view), cartographer SLAM, navigation, a custom EKF instead of the default one and building the base as a system service, plus a help command.
- Feature: GPS log parser with timestamps and a new graph.
- Docs: launch procedure.

## [0.2.0](https://github.com/enheragu/test_utils/commit/95fa173) - 2022-07-29
- Feature: Husky setup script with shell functions to launch the base components and record a rosbag into a test log folder.
- Feature: Husky URDF.

## [0.1.0](https://github.com/enheragu/test_utils/commit/6f67a63) - 2022-07-19
- Feature: GNSS antenna configuration GUI over serial (baud rate, GGA period, default fix coordinates, a mode without antenna).
- Feature: GPS log parser that draws the tracks and their error ellipses on a map, for several logs and maps at once.
