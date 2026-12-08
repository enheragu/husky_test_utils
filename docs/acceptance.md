# Reading the acceptance results

The tools and how to run them are in
[`scripts/acceptance/README.md`](../scripts/acceptance/README.md). A change of
the capture chain is accepted with these tools on the robot: a post-boot check
after a reboot, a 300 s acceptance capture (also split into several recordings) and,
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
  session: every recording is a session of its own, numbered from 0, and the
  visible folder has no missing frames (it numbers them);
- `camera_timestamp clock`: `unix-epoch` for both cameras (`camera-uptime`:
  the camera is not on PTP);
- visible `exposure ms` and `gain raw` (GainSelector All, 0..95 on the
  acA1600-60gc; `unknown (-1)` counts frames without it, all of them in
  sessions recorded before multispectral_acquire stored the gain);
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
check with the numbers behind it and a final `RESULT:` line per session (also
copied into `run.log`, next to the `final:` of its summary, which must be
`true`). The checks are defined and documented in multispectral_acquire.

## Respawn test (`respawn_test.sh`)

`run.log` shows the frame counts of the visible and LWIR folders before and
after each kill: both must keep growing after each respawn window.
`result.txt` has:

- the respawn and resume lines of `cameras.log` (`restarting process`,
  `Resuming img_name at ...`): each killed node came back and continued its
  image counter;
- per folder (visible, lwir, lidar_pointcloud): `non-monotonic-mtime` must be
  0, i.e. no file was rewritten after a later one; `gaps` are the frames
  without that sensor, whose node was down. `visible` has none: no frame
  exists while its camera is down, and the numbering goes on after it;
- the modification time of an early visible file before and after the test,
  which must be equal (it was not overwritten);
- how long the final stop took and whether it was clean.

## Motion blur (`blur_estimate.py`)

Not run by the capture runner: run it on any stored session to judge the
motion blur of the visible images, e.g. at night, when the auto exposure is at
its 100 ms cap. The blur is not computed during the capture nor stored per
frame; it follows from what every frame stores:

    blur [px] = exposure x (|yaw rate| x fx + |forward speed| x 800 px / depth)

- exposure: `exposure_time` of the visible yaml (ns);
- yaw rate: `angular_velocity.z` of the frame's UM7 yaml (`imu_um7/`,
  `imu_link` is aligned with `base_link`); the odometry's
  `twist.twist.angular.z` only for a frame without a UM7 sample (sessions
  without `imu_um7/`). The output says how many frames used each;
- forward speed: `twist.twist.linear.x` of the frame's odometry yaml
  (`/odometry/combined`). It is only as good as the wheel odometry: the left
  encoder under-counts intermittently from ~6-8 min into a drive (found
  2026-11-30), and then the stored forward speed is about half the real one
  and the forward term too low by as much. The odometry's yaw rate is wrong
  then too, which is why the yaw comes from the IMU;
- fx = 3558.25 px, the intrinsic calibration of the Basler
  (`conf/visible_params.yaml` of multispectral_acquire, the camera info its
  driver publishes): 1600 px over 25.3 deg. The 25.1 deg field of view quoted
  elsewhere gives 800 / tan(12.55 deg) = 3593 px, 1 % more (`--fx` overrides);
- yaw moves the whole image sideways by fx pixels per radian; driving forward
  moves a point at `--depth` metres (8 m by default) seen at the left or right
  edge, 800 px from the centre, outwards by 800 px x distance / depth, and
  nothing at the image centre.

The output is the exposure distribution and, per motion class, the number of
frames, the median exposure, the median yaw and forward terms, the median, p90
and maximum blur and the share of frames above 2 and 5 px. Classes: `stopped`
(|forward speed| < 0.05 m/s and |yaw rate| < 0.1 rad/s), `straight` (|yaw
rate| < 0.1 rad/s) and `turning`. `--step n` uses every n-th frame; `--csv`
writes one row per frame (frame, exposure_ms, gain, speed_mps, yaw_rate_rps,
yaw_source, blur_yaw_px, blur_forward_px, blur_px, motion).

The outdoor session of 2026-11-30 (36 min from day to dusk, exposure 0.47 to
123 ms, median 5 ms): straight median 0.6 px, p90 1.8 px; turning median
4.8 px, p90 19.8 px, maximum 109 px (36 ms while turning at 0.83 rad/s). In
that session the odometry's yaw rate differs from the IMU's by a median
0.01 rad/s in the first minutes of the drive and 0.02-0.025 rad/s from
~6 min on (7-9 px at a 100 ms exposure).

Limits:
- a prediction from the motion sensors, not a measurement on the pixels; the
  IMU and odometry samples paired to the frame (20 Hz, within 25 ms of
  mid-exposure) are taken as constant during the exposure;
- yaw and forward speed only: pitch and roll on rough ground (vertical blur),
  sideways slip and moving objects are not included;
- one depth for the whole scene: the forward term doubles at half the depth;
- below 1-2 px the blur is not visible next to the lens and focus.

`test/test_blur_estimate.py` checks the formula and the output on a synthetic
session.
