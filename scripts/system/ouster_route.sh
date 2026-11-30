#!/usr/bin/env bash
# Keep the Ouster reachable through enp2s0 with a /32 host route: it is more
# specific than any 169.254.0.0/16 route (docs/network.md).
# Idempotent. Called by tune_gige_nics.sh, wait_ouster.sh and the NM dispatcher hook.
OUSTER_IP=${OUSTER_IP:-169.254.252.240}
NIC=${OUSTER_NIC:-enp2s0}

src=""
for _ in $(seq 1 15); do  # the link may still be coming back after a reset
    src=$(ip -4 -o addr show dev "$NIC" scope link 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1)
    [ -n "$src" ] && [ "$(cat /sys/class/net/$NIC/carrier 2>/dev/null)" = 1 ] && break
    sleep 1
done
if [ -z "$src" ]; then
    echo "[ouster_route] no IPv4 link-local address on $NIC, route not set"
    exit 0
fi
if ip route replace "$OUSTER_IP/32" dev "$NIC" src "$src" metric 10; then
    echo "[ouster_route] $OUSTER_IP/32 -> $NIC (src $src)"
else
    echo "[ouster_route] WARNING: could not set route to $OUSTER_IP"
fi
