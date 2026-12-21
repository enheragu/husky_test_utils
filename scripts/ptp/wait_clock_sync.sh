#!/usr/bin/env bash
# Wait until CLOCK_REALTIME can be trusted (why: docs/time_base.md).
#
#   wait_clock_sync.sh            ptp_phc2sys.service, before it copies the clock into the PHCs of the PTP grandmaster:
#                                 waits up to MAX_NTP_WAIT s (90) for "ntp_synced", then goes on with "rtc_plausible"
#                                 or "invalid" (it never blocks forever); the state goes to $STATE_FILE.
#   wait_clock_sync.sh --require  slam.service / autonomy.service: waits up to REQUIRE_WAIT s (20) for "ntp_synced";
#                                 then starts with "rtc_plausible" (warning: NTP or GNSS may still correct it by a few
#                                 seconds) and REFUSES with "invalid" (exit 1, the fix in the journal): a run on a clock
#                                 years off is mis-dated, and chrony steps it by years when NTP or GNSS appear. The unit
#                                 restarts on failure, so the SLAM starts by itself once the clock is set.
#
# Polls clock_state.sh every 2 s; the timeouts count on the uptime, so a clock step during the wait does not break them.
REQUIRE=0
[ "$1" = "--require" ] && REQUIRE=1
MAX_NTP_WAIT=${MAX_NTP_WAIT:-90}
REQUIRE_WAIT=${REQUIRE_WAIT:-20}
STATE_FILE=${STATE_FILE:-/run/husky_time_state}
CLOCK_STATE="$(dirname "$0")/clock_state.sh"

uptime_s() { cut -d. -f1 /proc/uptime; }
write_state() { echo "$1 $(date -Is)" > "$STATE_FILE" 2>/dev/null; echo "[wait_clock_sync] state=$1 clock=$(date -Is) ($2)"; }

start=$(uptime_s)
max=$MAX_NTP_WAIT; [ "$REQUIRE" = 1 ] && max=$REQUIRE_WAIT
while :; do
    state=$("$CLOCK_STATE")
    if [ "$state" = "ntp_synced" ]; then
        if [ "$REQUIRE" = 1 ]; then echo "[wait_clock_sync] clock synchronised ($(date -Is))"
        else write_state ntp_synced "chrony synchronised after $(( $(uptime_s) - start )) s"; fi
        exit 0
    fi
    if [ $(( $(uptime_s) - start )) -ge "$max" ]; then
        if [ "$REQUIRE" = 1 ]; then
            if [ "$state" = "invalid" ]; then
                echo "[wait_clock_sync] CLOCK NOT SET ($(date -Is), earlier than the last time it was known good:" \
                     "CMOS battery): not starting. Set it: lab cable (NTP), outdoors (GNSS time, a few minutes)," \
                     "or from a PC with the right time: ssh -t administrator@<robot> \"sudo date -u -s @\$(date +%s)\"." \
                     "Retried every few seconds; docs/time_base.md"
                exit 1
            fi
            echo "[wait_clock_sync] WARNING: clock not synchronised after ${max} s ($state, $(date -Is)): starting;" \
                 "NTP or GNSS may still correct it by seconds"
            exit 0
        fi
        if [ "$state" = "invalid" ]; then
            write_state invalid "no NTP after ${MAX_NTP_WAIT}s and clock earlier than last known-good time: RTC battery? captures will be mis-dated"
        else
            write_state "$state" "no NTP after ${MAX_NTP_WAIT}s, trusting RTC"
        fi
        exit 0
    fi
    sleep 2
done
