#!/usr/bin/env bash
# Post-boot health check of the time base, sensor network and service startup.
# Run as administrator a few minutes after boot:  post_boot_check.sh
# Prints PASS/WARN/FAIL per check; exit code = number of FAILs.
# Addresses from the environment of husky_setup.sh when it is loaded.
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
OUSTER_IP=${HUSKY_LIDAR_IP:-169.254.252.240}
CAMERA_IPS="${MULTISPECTRAL_VISIBLE_IP:-192.168.4.5} ${MULTISPECTRAL_LWIR_IP:-192.168.4.6}"
fails=0
pass() { printf '  PASS  %s\n' "$*"; }
warn() { printf '  WARN  %s\n' "$*"; }
fail() { printf '  FAIL  %s\n' "$*"; fails=$((fails + 1)); }

echo "== boot $(uptime -s), now $(date -Is)"
echo "== systemd"
KMSG=$(dmesg 2>/dev/null || journalctl -b -k --no-pager -o cat 2>/dev/null)
if echo "$KMSG" | grep -q "ordering cycle"; then
    fail "ordering cycle in this boot: $(echo "$KMSG" | grep -m1 'deleted to break' | sed 's/.*: //')"
else pass "no ordering cycle"; fi
for u in roscore nic_tuning ptp_phc2sys ptp_cameras_lidar husky_base sensors localization husky_web_manager; do
    s=$(systemctl is-active "$u"); [ "$s" = active ] && pass "$u active" || fail "$u $s"
done
for u in ptp4l phc2sys; do
    [ "$(systemctl is-enabled $u 2>/dev/null)" = masked ] && pass "stock $u masked" || fail "stock $u not masked"
done

echo "== clock"
rtc=$(echo "$KMSG" | grep -m1 "RTC time" | sed 's/^\[[^]]*\] //')
case "$rtc" in *2009-01-01*) warn "RTC was reset at power-off ($rtc): replace CMOS battery";; "") warn "no RTC line";; *) pass "RTC kept time ($rtc)";; esac
st=$(cat /run/husky_time_state 2>/dev/null); echo "  info  PTP started with clock state: ${st:-?}"
[ "$(timedatectl show -p NTPSynchronized --value)" = yes ] && pass "NTP synchronised" || warn "NTP not synchronised"
cs=$("$HERE/../ptp/clock_state.sh"); [ "$cs" = invalid ] && fail "clock_state=$cs" || pass "clock_state=$cs"

echo "== PTP"
for nic in enp1s0 enp2s0; do
    off=$(journalctl -u ptp_phc2sys -b --since "-5min" --no-pager -o cat | grep "$nic sys offset" | tail -1 | awk '{for (i=1;i<NF;i++) if ($i=="offset") {print $(i+1); exit}}')
    if [ -n "$off" ] && [ "${off#-}" -lt 100000 ]; then pass "$nic PHC offset ${off} ns"; else fail "$nic PHC offset '${off:-none in the last 5 min}' ns"; fi
done
for port in 1 2; do     # the last state change of each port (linuxptp: "port 1: LISTENING to MASTER on ...")
    state=$(journalctl -u ptp_cameras_lidar -b --no-pager -o cat | grep -oE "port $port[: (].* to [A-Z_]+" | tail -1 | awk '{print $NF}')
    case "$state" in MASTER|GRAND_MASTER) pass "ptp4l port $port is $state";; *) fail "ptp4l port $port is '${state:-unknown}'";; esac
done
# Port state and offset from the grandmaster: SLAVE alone also covers "locked but
# far" (the Ouster did not step after a late clock step, see ouster_ptp_guard)
read -r op ooff < <(curl -s -m 3 "http://$OUSTER_IP/api/v1/time/ptp" | python3 -c '
import json, sys
try:
    d = json.load(sys.stdin); print(d["port_data_set"]["port_state"], int(d["current_data_set"]["offset_from_master"]))
except Exception: print("unreachable", 0)')
if [ "$op" != SLAVE ]; then fail "Ouster PTP state '${op:-unreachable}'"
elif [ "${ooff#-}" -lt 1000000 ]; then pass "Ouster PTP SLAVE, offset ${ooff} ns"
elif [ "${ooff#-}" -lt 1000000000 ]; then warn "Ouster PTP SLAVE but offset ${ooff} ns"
else fail "Ouster PTP SLAVE but ${ooff} ns from the grandmaster (ouster_ptp_guard should resync it)"; fi

echo "== network"
ll=$(ip -4 -o addr show dev enp1s0 | grep -c "169\.254\.")
[ "$ll" -eq 0 ] && pass "no link-local on enp1s0" || fail "link-local still on enp1s0: $(ip -4 -o addr show dev enp1s0 | grep 169.254 | awk '{print $4}')"
ip -4 -o addr show dev enp2s0 | grep -q "169.254.123.145/16" && pass "enp2s0 static 169.254.123.145/16" || fail "enp2s0 address: $(ip -4 -o addr show dev enp2s0 | awk '{print $4}')"
ip route get "$OUSTER_IP" | grep -q "dev enp2s0" && pass "route to Ouster via enp2s0" || fail "route to Ouster: $(ip route get "$OUSTER_IP" | head -1)"
journalctl -u dhcpcd -b --no-pager -o cat | grep -qE "^(enp1s0|enp2s0):" && fail "dhcpcd still touching enp1s0/enp2s0" || pass "dhcpcd ignores enp1s0/enp2s0"
for nic in enp1s0 enp2s0; do
    r=$(ethtool -g $nic 2>/dev/null | awk '/Current/{f=1} f&&/^RX:/{print $2; exit}'); [ "$r" = 4096 ] && pass "$nic RX ring 4096" || fail "$nic RX ring $r"
done
# The GigE cameras boot slowly after a cold power-on (docs/acceptance.md): up to 60 s each
for ip in $CAMERA_IPS; do
    up=0; for _ in $(seq 1 12); do ping -c1 -W1 $ip >/dev/null && { up=1; break; }; sleep 5; done
    [ "$up" = 1 ] && pass "camera $ip reachable" || fail "camera $ip unreachable after 60 s"
done
ip -4 -o addr show dev eno1 | grep -q inet && pass "eno1 has IPv4 ($(ip -4 -o addr show dev eno1 | awk '{print $4}' | paste -sd' '))" || warn "eno1 without IPv4"

echo "== data disk"
findmnt -n /media/administrator/data >/dev/null && pass "data disk mounted" || warn "data disk not mounted (camera units mount it on start)"

echo "== ROS topics (5 s)"
source "$HOME/husky_setup.sh" >/dev/null 2>&1; _husky_check_setup >/dev/null 2>&1
for t in /ouster/points /ouster/imu /imu/data /gnss/fix /dht22/data /odometry/combined; do
    n=$(timeout 6 rostopic hz -w 5 "$t" 2>/dev/null | awk '/average rate/{print $3; exit}')
    [ -n "$n" ] && pass "$t ${n} Hz" || fail "$t not publishing"
done
echo "== result: $fails FAIL(s)"
exit "$fails"
