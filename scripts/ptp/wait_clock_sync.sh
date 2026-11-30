#!/usr/bin/env bash
# Wait until CLOCK_REALTIME can be trusted before ptp_phc2sys.service copies it
# into the PHCs of the PTP grandmaster (why: docs/time_base.md).
#
# Polls clock_state.sh every 2 s for up to MAX_NTP_WAIT seconds (uptime based,
# so a clock step during the wait does not break the timeout) until
# "ntp_synced"; after the timeout it continues with "rtc_plausible" or
# "invalid", it never blocks forever. The state goes to $STATE_FILE.
MAX_NTP_WAIT=${MAX_NTP_WAIT:-90}
STATE_FILE=${STATE_FILE:-/run/husky_time_state}
CLOCK_STATE="$(dirname "$0")/clock_state.sh"

uptime_s() { cut -d. -f1 /proc/uptime; }
write_state() { echo "$1 $(date -Is)" > "$STATE_FILE" 2>/dev/null; echo "[wait_clock_sync] state=$1 clock=$(date -Is) ($2)"; }

start=$(uptime_s)
while :; do
    state=$("$CLOCK_STATE")
    if [ "$state" = "ntp_synced" ]; then
        write_state ntp_synced "chrony synchronised after $(( $(uptime_s) - start )) s"
        exit 0
    fi
    if [ $(( $(uptime_s) - start )) -ge "$MAX_NTP_WAIT" ]; then
        if [ "$state" = "invalid" ]; then
            write_state invalid "no NTP after ${MAX_NTP_WAIT}s and clock earlier than last known-good time: RTC battery? captures will be mis-dated"
        else
            write_state "$state" "no NTP after ${MAX_NTP_WAIT}s, trusting RTC"
        fi
        exit 0
    fi
    sleep 2
done
