# Sensor network

The OBC has two NICs for sensors, each with its own PTP hardware clock
(see [time_base.md](time_base.md)):

| NIC | devices | host address |
|---|---|---|
| enp1s0 | GigE cameras through a switch: Basler visible 192.168.4.5, FLIR LWIR 192.168.4.6, fisheye front 192.168.4.7 and rear 192.168.4.8 | static, managed by NetworkManager |
| enp2s0 | Ouster LiDAR 169.254.252.240 | 169.254.123.145/16, static in NetworkManager (the Ouster's UDP destination) |

eno1 goes to the router and wlp3s0 is the WiFi; neither is touched by this
repository. The addresses are exported by `husky_setup.sh` (`HUSKY_LIDAR_IP`,
`MULTIESPECTRAL_VISIBLE_IP`, ...).

The Ouster's 169.254.252.240 is a static IP saved in the sensor (its API
`/api/v1/system/network/ipv4/override`). Without it the Ouster takes a
link-local address, which can change at a cold boot: on 2026-11-30 it came up
at 169.254.206.13 and nothing could reach it. `install_system.sh` checks the
override and, if the Ouster is not at its address, finds it on enp2s0 through
mDNS (`avahi-browse -rpt _roger._tcp`) and sets it.

## Only NetworkManager manages the sensor NICs

dhcpcd ran next to NetworkManager and gave both enp1s0 and enp2s0 an IPv4
link-local address (169.254.x.x/16). Two 169.254.0.0/16 routes then competed by
metric, and after a link flap of enp2s0 (for example the RX ring change below)
the enp1s0 route won: the Ouster became unreachable. The stray link-local
address on enp1s0 also made the FLIR show up on the wrong subnet.

`scripts/install/install_system.sh` therefore:

- adds `denyinterfaces enp1s0 enp2s0` to `/etc/dhcpcd.conf` (effective at the
  next boot; dhcpcd is not restarted, so eno1 and the WiFi are not disturbed);
- sets the NetworkManager connection of enp2s0 to the static address
  169.254.123.145/16 with `ipv4.never-default` (the address it had before, so
  the Ouster's UDP destination did not change);
- installs the dispatcher hook below.

`post_boot_check.sh` verifies that enp1s0 has no link-local address, that
enp2s0 has the static one, that the route to the Ouster goes through enp2s0
and that dhcpcd logged nothing for enp1s0/enp2s0 in this boot.

## A /32 route to the Ouster

`scripts/system/ouster_route.sh` sets `169.254.252.240/32 dev enp2s0`. A host
route is more specific than any 169.254.0.0/16 route, so the Ouster stays
reachable whatever link-local routes exist. The script waits up to 15 s for the
link to come back after a reset, takes enp2s0's link-scope IPv4 address as the
source (without one it logs that and sets no route) and is idempotent. It
runs from:

- `nic_tuning.service`, after the RX ring change;
- `wait_ouster.sh`, on every try while `sensors.service` waits for the Ouster;
- the NetworkManager dispatcher hook `98-husky-ouster-route`, whenever enp2s0
  comes up again. The hook is installed as a root-owned copy in
  `/etc/NetworkManager/dispatcher.d/`, because the dispatcher only runs
  scripts owned by root, so a symlink to this repository would not work.

To check on the robot: `ip route get 169.254.252.240` and `ip route | grep
169.254.252.240`; the hook logs with the tag `husky-ouster-route`.

## NIC tuning (`nic_tuning.service`)

`scripts/system/tune_gige_nics.sh` runs once at boot, before PTP and every
driver:

- **RX rings 4096** (or the NIC maximum) on enp1s0 and enp2s0. The ring of
  enp1s0 was 256 descriptors while the 1 Hz Basler burst (3.8 MB per frame) and
  the 30 Hz FLIR stream share the link: the ring overflowed and the FLIR lost
  packets ("Failed to grab image", incomplete frames). Changing the ring resets
  the igb link for about 2 s, which is why the unit is ordered before
  `ptp_phc2sys`, `ptp_cameras_lidar`, `sensors` and the camera units.
- **Socket buffers**: `net.core.rmem_default` 25 MiB, `rmem_max` at least that
  (it is already 32 MiB on this OBC) and `netdev_max_backlog` 5000. These are
  the values multiespectral_acquire's former `setup_gige_network.sh`
  intended; this unit replaced it. Note that `rmem_default` applies to every socket of
  the system, not only to the camera streams.

`post_boot_check.sh` checks the ring sizes; the acceptance capture records
the NIC error counters (`rx_missed_errors`, `rx_fifo_errors`, ...) before and
after the capture.

## History: `scripts/99-remove-linklocal-enp1s0`

This older NetworkManager dispatcher hook removes any 169.254.x.x address
from enp1s0 when the link comes up. It was written for the stray link-local
address described above, assuming NetworkManager added it. The analysis of the
competing routes showed that dhcpcd added it, and with `denyinterfaces` the
address is no longer created. `install_system.sh` does not install the hook,
and its own install comment (a symlink to this repository) would not work,
because the dispatcher only runs root-owned scripts.
