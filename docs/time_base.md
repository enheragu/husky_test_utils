# Time base

Every sensor of the capture is stamped on one timescale: UTC, carried by the
system clock of the on-board computer (OBC) and distributed over PTP to the
cameras (enp1s0) and the Ouster (enp2s0). This page explains how that clock is
established at boot, how it reaches the sensors and how the Ouster sweep is
aligned with the cameras.

```
NTP (internet) ─┐
                ├─ chrony ─ CLOCK_REALTIME ─ phc2sys ─┬─ PHC enp1s0 ─ ptp4l ─ Basler, FLIR, fisheye cameras
GNSS (TS100) ───┘                                     └─ PHC enp2s0 ─ ptp4l ─ Ouster
```

## The RTC problem

The CMOS battery of the OBC (CR2032 on the AAEON MIX-H310A2 board) is dead.
At every power-off the RTC resets (dmesg: `RTC time ... 2009-01-01`) and the
system boots at systemd's build date, 2024-06-17. chrony corrects it once a
time source answers: NTP about 30 s after boot when there is internet, or the
GNSS receiver (below). Until then every timestamp is wrong by more than two
years.

Replacing the battery is the fix. `scripts/acceptance/post_boot_check.sh`
reports `RTC kept time` when the RTC survived the last power-off and warns
otherwise.

Until then the robot must not run on that clock unnoticed (2026-12-18: it
booted at 2024-06-17 without the lab cable, and chrony would have stepped
the clock 2.5 years mid-run once the GNSS time arrived):

- `slam.service` and `autonomy.service` run `wait_clock_sync.sh --require`
  first: up to 20 s for a synchronised clock, then they start on a plausible
  one (with a warning in the journal) and refuse one years off (`invalid`),
  with the fix in the journal. The SLAM retries every few seconds
  (`Restart=on-failure`), so it starts by itself once the clock is set; the
  autonomy is started again from the GUI or the web manager. chrony therefore
  steps the clock before the SLAM runs, never under it: after its first
  updates (`makestep 1 3`) it only slews.
- `post_boot_check.sh` fails on a clock that is not synchronised, and on a
  ROS unit that started before the clock was set (the realtime systemd
  recorded at its start against the one its monotonic start time gives now):
  restart the ROS services then (`sudo systemctl restart roscore`, which
  restarts every unit that requires it).
- the web manager's clock banner says what to do.

Setting the clock: the lab cable (NTP, ~30 s), outdoors (the GNSS time, a
few minutes after the receiver tracks satellites), or from a PC with the
right time, `ssh -t administrator@<robot> "sudo date -u -s @$(date +%s)"`
(within a second or two; NTP or GNSS refine it later by slewing, or with
one step of a few seconds within chrony's first updates). The sensors,
husky_base and the localization start whatever the clock (the GNSS time
itself comes through `sensors.service`).

## Is the clock trustworthy? (`scripts/ptp/clock_state.sh`)

`clock_state.sh` prints one word:

| state | meaning |
|---|---|
| `ntp_synced` | chrony is synchronized |
| `rtc_plausible` | not synchronized, but not earlier than the last time the clock was known to be good (for example in the field with a healthy RTC) |
| `invalid` | earlier than the last known-good time: the RTC was reset |

The reference is not a fixed year but the last moment chrony was synchronized
on this machine: the modification time of `/var/lib/husky/clock_last_good`,
touched whenever `clock_state.sh` runs as root while chrony is synchronized
(at every boot through `ptp_phc2sys.service`). The reference therefore moves
forward on its own. `HUSKY_CLOCK_FLOOR_DATE` (default 2026-01-01) is only used
before the mark has ever been written. Both paths can be overridden
(`HUSKY_CLOCK_LAST_GOOD`, `HUSKY_CLOCK_FLOOR_DATE`).

Users: `wait_clock_sync.sh` (below), the launch script of
multispectral_acquire (a session started with an `invalid` clock gets a
`_CLOCK-INVALID` suffix in its folder name), the session metadata of the
capture, `post_boot_check.sh` and `_husky_ptp_status`.

## Clock sources: chrony with NTP and GNSS

chrony uses NTP whenever it is reachable. Without internet it falls back to
the GNSS time of the TS100 receiver:

- the receiver sends ZDA and RMC (UTC date and time) besides GGA, configured
  once with `python/ts100_enable_time_logs.py`;
- nmea_navsat_driver publishes that time on `/time_reference` (how and when:
  its `doc/gnss_time.rst`);
- husky_manager's `gnss_time_to_chrony.py` passes each sample to chrony
  through the SOCK reference clock `/run/chrony.ttyS0.sock`
  (`config/chrony/gnss_refclock.conf` in husky_manager explains every option
  and the AppArmor restriction on the socket path).

The refclock is given a large delay, so NTP wins whenever it is reachable.
Without NTP, chrony's stock `makestep 1 3` steps a wrong boot clock from GNSS
about 50 s after the first sample. `scripts/install/install_system.sh` installs
the refclock and the `include` line, and restores chrony's previous
configuration if chrony does not start with it.

## PHCs follow the system clock (`ptp_phc2sys.service`)

Each sensor NIC has its own PTP hardware clock (PHC). `ptp_phc2sys.service`
copies the system clock into both:

1. `wait_clock_sync.sh` polls `clock_state.sh` every 2 s until it says
   `ntp_synced`, for at most 90 s (`MAX_NTP_WAIT`, counted on the uptime so
   that a clock step does not break the timeout). After the timeout it goes on
   with `rtc_plausible` or `invalid`: one common, even wrong, timescale for all
   sensors is better than each device on its own free-running clock. The
   result goes to `/run/husky_time_state` (`<state> <ISO date>`).
2. `phc_ctl enp1s0 set` and `phc_ctl enp2s0 set` stamp both PHCs with the
   system time.
3. One `phc2sys -s CLOCK_REALTIME -c <nic> -O 0 -S 1.0` per NIC keeps them
   there. `-S 1.0` steps the PHC when it is more than 1 s off, so the PHCs
   follow chrony when it steps the system clock after this unit started (for
   example the GNSS step above); without it phc2sys only slews, and a PHC that
   started on the 2024-06-17 boot clock would stay 2.4 years behind for the
   whole uptime. `-m -q` logs to the journal only; the web manager reads the
   `sys offset` lines. If either phc2sys exits, the unit fails and systemd
   restarts both.

`journalctl -u ptp_phc2sys -n 4 -o cat` should show `sys offset` values of
tens of ns; `post_boot_check.sh` fails above 100 µs.

## PTP grandmaster on both NICs (`ptp_cameras_lidar.service`)

`ptp_cameras_lidar.service` starts after `ptp_phc2sys.service`, so the PHCs
already hold the trusted time when they start announcing themselves as
grandmaster. In the other order the devices lock onto the boot clock first and
then only slew towards the right time (HITOS, the ROS 2 platform, uses the
same order). The unit also waits 3 s for phc2sys's first corrections.

It runs one `ptp4l` per NIC, because enp1s0 and enp2s0 have separate PHCs:
`config/ptp/ptp4l_enp1s0.conf` (cameras) and `config/ptp/ptp4l_enp2s0.conf`
(Ouster), with hardware time stamping and separate UDS sockets. linuxptp 1.9.2
has no `masterOnly`, so `priority1 10` (the devices use 128) makes the OBC win
the best-master election. If either ptp4l exits, the unit fails and both
restart.

The stock `ptp4l.service` and `phc2sys.service` stay masked
(`install_system.sh`): `ptp4l.service` would start a second ptp4l on enp1s0
with the same socket. The shell helper `_husky_ptp_status` (run by
`husky_launch_sensors` and `husky_launch_localization`) only reports the PTP
state; it never restarts a PTP daemon.

Check the Ouster with
`curl -s http://169.254.252.240/api/v1/time/ptp` (`"port_state": "SLAVE"`).
After a late clock step the Ouster may need to re-synchronize; husky_manager's
`ouster_ptp_guard.py` watches its time offset and triggers that.

Expect `offset_from_master` to swing between about ±220 µs: it falls about
105 µs per second and jumps back every 4–5 s, and the Ouster data stamps show
the same sawtooth against the arrival time. Ouster states that sensors older
than REV7 oscillate between ±250 µs. This is the sensor, not the grandmaster:
the enp2s0 PHC follows the system clock within ±200 ns. It is negligible next
to the 100 ms sweep. `post_boot_check.sh` passes the Ouster under 1 ms, warns
under 1 s and fails above.

## Timescale: the PHCs hold UTC

PTP normally carries TAI (UTC + 37 s). Here `phc2sys -O 0` keeps the PHCs on
UTC, because the 2022 ouster-ros driver used on the Husky has no
`ptp_utc_tai_offset` parameter: with UTC on the wire the Ouster stamps are UTC
without any correction. The FLIR driver of multispectral_acquire probes the
camera clock and removes a 37 s TAI offset if the camera reports one (its time
domain is then `ptp_tai_corrected` instead of `ptp_utc`).

## Ouster phase lock

At 10 Hz the Ouster sweep repeats every 100 ms. Free-running, the moment it
crosses the camera field of view drifts by about 19 µs/s against the PTP
second, so the delay between a camera frame and the LiDAR scan paired with it
changes between 0 and 50 ms from one capture to the next.

The sensor is therefore phase-locked to PTP time (`phase_lock_enable true`,
`phase_lock_offset 174600`, saved in the sensor). `phase_lock_offset` is the
angle, in millidegrees, at which the sensor is locked to the start of every
PTP second, and at 10 Hz to every 100 ms. The sweep turns 360000 mdeg per
100 ms, i.e. 3600 mdeg/ms, and the value that puts the center of the camera
crop at phase 0 is

    phase_lock_offset = (100 ms - scan_offset) x 3600 mdeg/ms

where `scan_offset` is the time from the scan start (the point cloud stamp) to
the moment the sweep crosses the center of the camera FOV crop
(`fov_h_min_deg` -8.5 to `fov_h_max_deg` 19 in multispectral_acquire's
`multispectral_launch.launch`).

The numbers:

- `scan_offset` measured on the Husky with that crop: 51.36 ms (the buffer
  handlers store the offset of every scan as `scan_offset_measured_ns`);
- the sensor is configured with 51.5 ms: (100 - 51.5) x 3600 = 174600. With
  51.36 ms it would be 175104, 0.14 ms later;
- measured with the phase lock on: the crop center is crossed at phase
  0.00 ms of each 100 ms (circular mean of the cloud stamps + 51.36 ms),
  spread 0.2 ms. The 0.14 ms between the two values is below that spread, so
  the offset was not refined;
- multispectral_acquire's synthetic tests use 51.37 ms, the center of the
  crop columns 487 to 565 of 1024. That is a test value, not a measurement.

The visible camera of multispectral_acquire is triggered so that its
mid-exposure falls on whole seconds of the same clock (any multiple of 0.1 s
would do), so the paired scan crosses the camera FOV at the camera's
mid-exposure. Nothing in the code couples the two: both follow the
synchronized clock.

**If the `fov_*` crop parameters change**, the offset must change too: take the
median `scan_offset_measured_ns` of a capture with the new crop, compute the
offset with the formula, set `PHASE_LOCK_OFFSET` in
`scripts/install/install_system.sh` and run it. Its `[ouster]` item reads the
staged `phase_lock_enable`/`phase_lock_offset` over the sensor's TCP API
(port 7501) and, only when they differ, sets them, reinitializes the sensor
and saves the configuration. It skips the item when the Ouster is not
reachable.
