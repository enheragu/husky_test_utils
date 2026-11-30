# Reading the acceptance results

The tools and how to run them are in
[`scripts/acceptance/README.md`](../scripts/acceptance/README.md). A change of
the capture chain is accepted with these tools on the robot: a post-boot check
after a reboot, a 300 s acceptance capture (also in several stretches) and,
for the camera drivers, the respawn test.

## post_boot_check.sh

The exit code is the number of FAILs; 0 is a healthy boot. Each line and what
a bad result points to:

| check | bad result means |
|---|---|
| no ordering cycle | systemd dropped units from the boot to break a dependency loop ([services.md](services.md)) |
| `<unit> active`, stock `ptp4l`/`phc2sys` masked | a unit failed (`journalctl -u <unit> -b`); an unmasked stock unit starts a second ptp4l on enp1s0 |
| RTC kept time (WARN) | the RTC was reset at power-off: dead CMOS battery ([time_base.md](time_base.md)) |
| `NTP synchronised` (WARN) | no internet; expected in the field |
| `clock_state` | `invalid`: the clock is earlier than the last known-good time |
| PHC offset per NIC | the last `sys offset` of phc2sys in this boot must be below 100 µs (normally tens of ns) |
| ptp4l MASTER on both ports | at least two transitions to MASTER or GRAND_MASTER (linuxptp 1.9.2 says GRAND_MASTER) in this boot |
| Ouster PTP SLAVE, offset | FAIL: the Ouster is not locked to the grandmaster, is not reachable, or is locked but 1 s or more off (husky_manager's `ouster_ptp_guard.py` re-syncs it); WARN: locked but more than 1 ms off. Normally within ±0.25 ms ([time_base.md](time_base.md)) |
| no link-local on enp1s0, enp2s0 static, route to the Ouster, dhcpcd ignores the sensor NICs | see [network.md](network.md) |
| RX ring 4096 | `nic_tuning` did not run or failed |
| camera reachable | each camera gets up to 60 s. After a cold power-on the GigE cameras need 3-4 min to boot, so run the check a few minutes after boot before calling this a failure |
| eno1 has IPv4 (WARN) | no router connection |
| data disk mounted (WARN) | the camera units mount it when they start |
| ROS topics | the topic had no message within 5 s |

## Acceptance capture (`run_acceptance_capture.sh`)

### summary.txt

| line | expected | otherwise |
|---|---|---|
| Failed to grab | 0 | grab errors of a camera node; look at `cameras.log` around them and at the NIC counters |
| Node restarts (respawn) | 0 | a camera node died and roslaunch restarted it |
| ERROR lines | 0 | read them in `cameras.log` |
| paired / not paired per buffer handler | not paired close to 0 | each handler reports every 60 s how many master frames it paired a sample to and how many it could not (no sample within its tolerance, or its queue full); the line sums them over the run |
| last stream statistics | FLIR `incomplete=0`, no grab timeouts or errors | the camera drivers print their stream counters every 60 s; the last line of each driver holds the totals since the node started. Some Spinnaker counters do not work on the A68 and are shown as `invalid` |
| OBC while recording | (information) | CPU and RAM of the whole OBC sampled every 5 s while recording (`resources.txt`), mean and maximum, and the heaviest processes at the end (`top_processes.txt`). The OBC (8 threads, 31 GB) is shared with base control, sensors and localization: as a reference, all services without a capture use about 25 % CPU and 2.2 GB of RAM, a calibration capture on top about 47 % and 4 GB |
| NIC counter deltas | `rx_missed_errors`, `rx_fifo_errors`, `rx_dropped` 0 | the NIC dropped packets: ring or socket buffers ([network.md](network.md)) |

### probe.txt (`probe_sensors.py`)

One line per topic: message count, rate, worst gap between messages, the time
domain of `header.stamp` and `lag_med`, the median of host time at reception
minus stamp.

- `domains` must be `unix` only. `unix_pre2026` is Unix time before 2026,
  for example a PHC still on the 2024-06-17 boot clock; `uptime` is a device clock
  that is not synchronized (stamps since the device booted); `zero` is no
  stamp at all.
- The visible camera runs at the capture rate (1 Hz), the LWIR at 30 Hz, the
  Ouster at 10 Hz.
- For the camera topics: `fc_missing` and `fc_loss_pct` count frames the
  camera produced (gaps in its frame counter) that ROS never received; for
  the LWIR they must be 0. `test_pattern` counts frames without a camera
  timestamp or pixel format.
- A `lag_med` of seconds or more means that stream is not on the host clock
  (PTP not locked).

The probe reads only the header of large messages, so it does not load the
capture.

### analysis.txt (`analyze_capture.py`)

- present / missing per sensor folder over the frame index range of the
  session; with `STRETCHES` the pauses between stretches show up as missing
  runs in every folder, visible included;
- `camera_timestamp clock`: `unix-epoch` for both cameras (`camera-uptime`:
  the camera is not on PTP);
- `lwir-visible timetag delta`, `visible period`, `lidar timestamp clock`;
- DHT22, GNSS and odometry values and their stamp delta to the visible frame;
  GNSS `no position` counts frames without fix (normal indoors);
- `sync` lines: the distance of each follower sample to the master
  mid-exposure target and how many used the arrival time instead of the
  stamp (`time_source arrival`, expected 0);
- `lidar products from different scans`: must be 0 (all five LiDAR products
  of a frame come from one scan);
- `orphan follower files`: must be none (a frame is stored complete or not
  at all);
- `gnss host - GNSS UTC`: the host clock error against GNSS time, when the
  receiver has a fix;
- `zero-byte files`: must be 0.

### check.txt (`check_capture.py`)

The pairing checks of the capture package itself, one PASS/FAIL line per
check with the numbers behind it and a final `RESULT:` line (also copied into
`run.log`). The checks are defined and documented in multispectral_acquire.

## Respawn test (`respawn_test.sh`)

`run.log` shows the frame counts of the visible and LWIR folders before and
after each kill: both must keep growing after each respawn window.
`result.txt` has:

- the respawn and resume lines of `cameras.log` (`restarting process`,
  `Resuming img_name at ...`): each killed node came back and continued the
  file numbering;
- per folder (visible, lwir, lidar_pointcloud): `non-monotonic-mtime` must be
  0, i.e. no file was rewritten after a later one; `gaps` are the frames lost
  while a node was down;
- the modification time of an early visible file before and after the test,
  which must be equal (it was not overwritten);
- how long the final stop took and whether it was clean.
