#!/usr/bin/env bash
# WiFi of an iPhone (Personal Hotspot) as a second network of the robot, only to
# fetch RTK corrections from the IGN (docs/network.md). Run as root:
#
#   phone_wifi.sh add "<iPhone name>"   save the network (asks for its password)
#   phone_wifi.sh on                    move the robot from its router to the iPhone
#   phone_wifi.sh off                   back to the router
#   phone_wifi.sh guard                 only the firewall rules (nic_tuning.service, at boot)
#
# The guard keeps the robot from spending mobile data: from an address of the
# iPhone's network it only reaches that network and the IGN's caster. It looks at
# the source address, so it holds whoever sets the routes (NetworkManager, dhcpcd)
# and does not touch other networks. IPv6 over the WiFi stays local, on any network
# (nothing to do when the kernel has no IPv6, as on the Husky: ipv6.disable=1).
set -u
CON=husky_phone
NIC=${WIFI_NIC:-wlp3s0}
PHONE_NET=172.20.10.0/28     # every iPhone hotspot uses this network
CASTER=192.148.213.42        # ergnss-tr.ign.es, port 2101
CASTER_PORT=2101

say() { echo "[phone_wifi] $*"; }
die() { say "ERROR: $*"; exit 1; }

# fill <iptables|ip6tables> <match in OUTPUT> -- <allowed destination>...
fill() {
    local ipt=$1 match=$2 dst; shift 3
    $ipt -w -N HUSKY_PHONE 2>/dev/null || $ipt -w -F HUSKY_PHONE || return 1
    for dst in "$@"; do $ipt -w -A HUSKY_PHONE -d $dst -j RETURN || return 1; done
    $ipt -w -A HUSKY_PHONE -j REJECT || return 1
    $ipt -w -C OUTPUT $match -j HUSKY_PHONE 2>/dev/null || $ipt -w -I OUTPUT $match -j HUSKY_PHONE
}
guard() {
    fill iptables "-s $PHONE_NET" -- "$PHONE_NET" 224.0.0.0/4 255.255.255.255 "$CASTER -p tcp --dport $CASTER_PORT" \
        || return 1
    [ -d /proc/sys/net/ipv6 ] || return 0      # no IPv6 in the kernel: no IPv6 traffic to keep local
    fill ip6tables "-o $NIC" -- fe80::/10 ff00::/8
}

[ "$(id -u)" -eq 0 ] || die "run with sudo"
case "${1:-}" in
guard)
    guard || die "firewall rules not set: do not connect the robot to the phone"
    say "mobile data guard set" ;;
add)
    [ -n "${2:-}" ] || die "usage: phone_wifi.sh add \"<iPhone name>\""
    read -rsp "Password of the hotspot «$2»: " psk; echo
    nmcli -t -f NAME con show | grep -qx "$CON" && nmcli -t con delete "$CON" > /dev/null
    # 5 GHz only: at 2.4 GHz the WiFi disturbs the controller's Bluetooth (same card).
    # Lowest priority: alone, the robot only joins it when its router is off.
    nmcli con add type wifi con-name "$CON" ifname "$NIC" ssid "$2" 802-11-wireless.band a \
        wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$psk" connection.autoconnect-priority -10 \
        connection.metered yes ipv6.method disabled > /dev/null || die "network not saved"
    say "«$2» saved; turn the hotspot on and run: phone_wifi.sh on" ;;
on)
    trap '' HUP     # an ssh session through the router ends here
    guard || die "firewall rules not set, staying on the current network"
    nmcli -w 45 con up "$CON" || die "not connected. Is the Personal Hotspot screen open and «Maximize Compatibility» off?"
    ip=$(ip -4 -o addr show dev "$NIC" | awk '{print $4}' | grep '^172\.20\.10\.' | cut -d/ -f1 | head -1)
    [ -n "$ip" ] || { nmcli con down "$CON"; die "not an iPhone hotspot: the guard does not cover it, disconnected"; }
    say "on the iPhone's network: navigation http://$ip:5053/" ;;
off)
    nmcli con down "$CON" ;;
*)
    sed -n '2,10p' "$0"; exit 1 ;;
esac
