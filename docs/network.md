# Sensor network

The OBC has two NICs for sensors, each with its own PTP hardware clock
(see [time_base.md](time_base.md)):

| NIC | devices | host address |
|---|---|---|
| enp1s0 | GigE cameras through a switch: Basler visible 192.168.4.5, FLIR LWIR 192.168.4.6, fisheye front 192.168.4.7 and rear 192.168.4.8 | static, managed by NetworkManager |
| enp2s0 | Ouster LiDAR 169.254.252.240 | 169.254.123.145/16, static in NetworkManager (the Ouster's UDP destination) |

eno1 goes to the router and wlp3s0 is the WiFi; this repository only adds an
optional second WiFi network (last section). The addresses are exported by `husky_setup.sh` (`HUSKY_LIDAR_IP`,
`MULTISPECTRAL_VISIBLE_IP`, ...).

The Ouster's 169.254.252.240 is a static IP saved in the sensor (its API
`/api/v1/system/network/ipv4/override`). Without it the Ouster takes a
link-local address, which can change at a cold boot, and then nothing that
expects 169.254.252.240 reaches it. `install_system.sh` checks the override
and, if the Ouster is not at its address, finds it on enp2s0 through mDNS
(`avahi-browse -rpt _roger._tcp`) and sets it.

## Only NetworkManager manages the sensor NICs

If dhcpcd runs next to NetworkManager on enp1s0 and enp2s0, it gives both an
IPv4 link-local address (169.254.x.x/16). Two 169.254.0.0/16 routes then
compete by metric, and after a link flap of enp2s0 (for example the RX ring
change below) the enp1s0 route can win: the Ouster becomes unreachable. The
stray link-local address on enp1s0 also makes the FLIR show up on the wrong
subnet.

`scripts/install/install_system.sh` therefore:

- adds `denyinterfaces enp1s0 enp2s0` to `/etc/dhcpcd.conf` (effective at the
  next boot; dhcpcd is not restarted, so eno1 and the WiFi are not disturbed);
- sets the NetworkManager connection of enp2s0 to the static address
  169.254.123.145/16 with `ipv4.never-default` (the Ouster's UDP
  destination);
- gives the connections of enp1s0 and enp2s0 autoconnect priority 10;
- installs the dispatcher hook below.

Without that priority, a connection that is not tied to any NIC (here
«Ethernet», DHCP, the one eno1 uses for the lab cable) competes for the sensor
NICs. On 2026-12-21 the robot booted without the lab cable: «Ethernet» found
eno1 free of carrier and took enp2s0, and the LiDAR only answered 5.5 min later,
after four DHCP timeouts of 45 s, with the sensors, the odometry and the SLAM
waiting for it.

`post_boot_check.sh` verifies that enp1s0 has no link-local address, that
enp2s0 has the static one, that the route to the Ouster goes through enp2s0
and that dhcpcd logged nothing for enp1s0/enp2s0 in this boot.

`install_system.sh` removes an older dispatcher hook,
`/etc/NetworkManager/dispatcher.d/99-remove-linklocal-enp1s0`, which deleted
a 169.254.x.x address from enp1s0 when the link came up. That address came
from dhcpcd; with `denyinterfaces` it is not created, and `post_boot_check.sh`
reports it if it ever appears again.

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

- **RX rings 4096** (or the NIC maximum) on enp1s0 and enp2s0. With the
  256 descriptors the enp1s0 ring has before tuning, the 1 Hz Basler burst
  (3.8 MB per frame) and the 30 Hz FLIR stream that share the link overflow it, and the FLIR loses
  packets ("Failed to grab image", incomplete frames). Changing the ring
  resets the igb link for about 2 s, which is why the unit is ordered before
  `ptp_phc2sys`, `ptp_cameras_lidar`, `sensors` and the camera units.
- **Socket buffers**: `net.core.rmem_default` 25 MiB, `rmem_max` at least that
  (it is already 32 MiB on this OBC) and `netdev_max_backlog` 5000. Note that
  `rmem_default` applies to every socket of the system, not only to the camera
  streams.

`post_boot_check.sh` checks the ring sizes; the acceptance capture records
the NIC error counters (`rx_missed_errors`, `rx_fifo_errors`, ...) before and
after the capture.

## iPhone hotspot for RTK corrections

The robot's own WiFi (Husky5G) has no internet, and the RTK corrections
(`ntrip_client` of nmea_navsat_driver) come from a server of the IGN. With an
iPhone's Personal Hotspot as second network, the same phone gives the internet
access and shows the GUIs.

```sh
husky_phone_wifi add "<iPhone name>"   # once; asks for the hotspot's password
husky_phone_wifi on                    # prints the robot's address for the phone's browser
husky_phone_wifi off                   # back to Husky5G
```

The *iPhone* and *Router* buttons of the web manager's Network card do the same
(`phone_wifi@on.service`, `phone_wifi@off.service`). From the phone:

1. Connected to Husky5G, open `http://cpr-gnr107.local:5050/` and tap *iPhone*.
2. Within 2 minutes, turn the Personal Hotspot on and stay on its screen. The
   phone leaves Husky5G to do it, so the robot waits on Husky5G until it sees
   the hotspot; if it does not appear, the robot stays there.
3. When the phone shows a connected device, reload the same address, or open
   `http://172.20.10.2:5050/` (sometimes `.3`) if the name does not resolve.

To go back tap *Router*, or turn the hotspot off.

- The robot joins the hotspot by itself only when Husky5G is off. If the phone
  leaves, NetworkManager returns to Husky5G, so leave the router on.
- Only 5 GHz is accepted (iPhone 12 or later, *Maximize Compatibility* off):
  the WiFi and the controller's Bluetooth share a card, and at 2.4 GHz the
  controller stutters.
- **No mobile data for anything else.** `phone_wifi.sh guard` (at boot, from
  `nic_tuning.service`, and again in `on`) sets firewall rules: from an address
  of the iPhone's network (always 172.20.10.0/28) the robot only reaches that
  network and the IGN's caster (192.148.213.42, port 2101). System updates
  fail there at once. The rules do not depend on the routes, because dhcpcd
  also manages the WiFi and could add a default one. A phone that uses another
  network is disconnected by `on`.
- A laptop on the same hotspot is not covered.

To check on the robot: `sudo iptables -nvL HUSKY_PHONE` (the REJECT counter is
what the guard stopped).
