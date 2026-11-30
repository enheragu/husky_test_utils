#!/usr/bin/env bash
# Classify how trustworthy CLOCK_REALTIME is. Prints one word and exits:
#   ntp_synced    (0)  chrony is synchronised; also refreshes the last-good mark
#   rtc_plausible (0)  not synchronised, but not earlier than the last time the
#                      clock was known good
#   invalid       (1)  earlier than the last known-good time: the RTC was reset
#
# The last known-good time is the mtime of $LAST_GOOD, refreshed only by a
# caller that can write it (root, through the systemd units). FLOOR_DATE only
# matters before the mark exists (fresh install). Why: docs/time_base.md.
LAST_GOOD=${HUSKY_CLOCK_LAST_GOOD:-/var/lib/husky/clock_last_good}
FLOOR_DATE=${HUSKY_CLOCK_FLOOR_DATE:-2026-01-01}

now=$(date +%s)
if chronyc -n waitsync 1 0.5 >/dev/null 2>&1 \
   || [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = "yes" ]; then
    { mkdir -p "$(dirname "$LAST_GOOD")" && touch "$LAST_GOOD"; } 2>/dev/null
    echo ntp_synced
    exit 0
fi

floor=$(date -d "$FLOOR_DATE" +%s)
if [ -f "$LAST_GOOD" ]; then
    last_good=$(stat -c %Y "$LAST_GOOD")
    [ "$last_good" -gt "$floor" ] && floor=$last_good
fi
if [ "$now" -lt "$floor" ]; then
    echo invalid
    exit 1
fi
echo rtc_plausible
exit 0
