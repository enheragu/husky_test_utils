#!/usr/bin/env bash
# Wait until the Ouster HTTP API answers before sensors.service starts roslaunch:
# after a cold power-on the Ouster boots slower than the OBC (docs/services.md).
#
# Re-applies the /32 route on every try. Exits 0 as soon as the API answers,
# and also after WAIT_S with a warning: without the Ouster, GNSS, IMU and DHT22
# must still start.
OUSTER_IP=${OUSTER_IP:-169.254.252.240}
WAIT_S=${WAIT_S:-180}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

start=$(cut -d. -f1 /proc/uptime)
while :; do
    "$HERE/ouster_route.sh" >/dev/null 2>&1
    if curl -sf -m 2 -o /dev/null "http://$OUSTER_IP/api/v1/system/firmware"; then
        echo "[wait_ouster] Ouster API up after $(( $(cut -d. -f1 /proc/uptime) - start )) s"
        exit 0
    fi
    if [ $(( $(cut -d. -f1 /proc/uptime) - start )) -ge "$WAIT_S" ]; then
        echo "[wait_ouster] WARNING: Ouster API not reachable after ${WAIT_S} s; starting the sensors without it"
        exit 0
    fi
    sleep 3
done
