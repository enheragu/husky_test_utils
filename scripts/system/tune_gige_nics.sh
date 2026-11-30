#!/usr/bin/env bash
# Network tuning for the GigE Vision cameras (enp1s0) and the Ouster (enp2s0),
# run by nic_tuning.service (docs/network.md): RX rings, socket buffers and
# backlog, then the Ouster /32 route. Changing a ring resets the link for ~2 s,
# so this runs before PTP and the drivers.
# Idempotent: only changes what differs. Prints before/after values.
set -u
RING=${RING:-4096}
NICS=${NICS:-"enp1s0 enp2s0"}

for nic in $NICS; do
    [ -e "/sys/class/net/$nic" ] || { echo "[tune_gige_nics] $nic not present, skipping"; continue; }
    cur=$(ethtool -g "$nic" 2>/dev/null | awk '/Current hardware settings/{f=1} f&&/^RX:/{print $2; exit}')
    max=$(ethtool -g "$nic" 2>/dev/null | awk '/Pre-set maximums/{f=1} f&&/^RX:/{print $2; exit}')
    want=$RING; [ -n "$max" ] && [ "$max" -lt "$want" ] && want=$max
    if [ "$cur" != "$want" ]; then
        ethtool -G "$nic" rx "$want" && echo "[tune_gige_nics] $nic RX ring $cur -> $want" \
            || echo "[tune_gige_nics] WARNING: could not set $nic RX ring"
    else
        echo "[tune_gige_nics] $nic RX ring already $cur"
    fi
done

sysctl -q -w net.core.rmem_default=26214400
[ "$(sysctl -n net.core.rmem_max)" -lt 26214400 ] && sysctl -q -w net.core.rmem_max=26214400
sysctl -q -w net.core.netdev_max_backlog=5000
echo "[tune_gige_nics] rmem_default=$(sysctl -n net.core.rmem_default) rmem_max=$(sysctl -n net.core.rmem_max) netdev_max_backlog=$(sysctl -n net.core.netdev_max_backlog)"

# The ring change flaps the links; make sure the Ouster stays reachable.
"$(dirname "$0")/ouster_route.sh"
