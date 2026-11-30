#!/usr/bin/env bash
# Cleanup of the ROS 1 log folders, run hourly as root by husky_log_cleanup.timer
# (docs/services.md, "Logs"):
#   - run folders (one per roscore session) not modified for KEEP_DAYS days are
#     deleted, except the current one ('latest');
#   - a .log file above MAX_MB is emptied: only a node in an error loop writes
#     that much, and emptying it frees the space even while the node holds the
#     file open (deleting it would not).
# Env: ROS_LOG_DIRS, KEEP_DAYS (7), MAX_MB (200).
set -u
LOG_DIRS=${ROS_LOG_DIRS:-"/home/administrator/.ros/log /root/.ros/log"}
KEEP_DAYS=${KEEP_DAYS:-7}
MAX_MB=${MAX_MB:-200}

for d in $LOG_DIRS; do
    [ -d "$d" ] || continue
    current=$(readlink -f "$d/latest" 2>/dev/null)
    old=0
    while IFS= read -r -d '' run; do
        [ "$run" = "$current" ] && continue
        rm -rf -- "$run" && old=$((old + 1))
    done < <(find "$d" -mindepth 1 -maxdepth 1 -type d -mtime +"$KEEP_DAYS" -print0)
    big=0
    while IFS= read -r -d '' f; do
        echo "[clean_ros_logs] $f: $(( $(stat -c %s "$f") / 1048576 )) MB, emptied"
        truncate -s 0 -- "$f" && big=$((big + 1))
    done < <(find "$d" -type f -name '*.log' -size +"$MAX_MB"M -print0)
    echo "[clean_ros_logs] $d: $old old run folder(s) deleted, $big oversized log(s) emptied, $(du -sh "$d" | cut -f1) left"
done
