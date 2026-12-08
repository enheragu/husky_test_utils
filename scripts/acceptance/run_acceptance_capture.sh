#!/usr/bin/env bash
# Acceptance capture for the Husky multispectral chain.
#
#   run_acceptance_capture.sh <tag> [duration_s] [dev_ws]
#
# 1. snapshots NIC error counters, NTP and PTP state
# 2. makes sure husky_base / sensors / localization are running (systemd)
# 3. launches the multispectral cameras by hand (as this user, so logs are
#    readable) with session folder "mult_test_<tag>_<date>"; if [dev_ws] is given
#    its devel/setup.bash is sourced on top of the production workspace
# 4. records for [duration_s] while probe_sensors.py listens to every sensor;
#    STRETCHES=N splits that time into N recordings, each in its own session
#    folder (..._2, _3 from the second one on)
# 5. stops recording and the camera launch cleanly, snapshots again, counts
#    the camera and pairing problems in the launch log and checks every stored
#    session with analyze_capture.py and, when the capture package has it,
#    its test/check_capture.py (PASS/FAIL per pairing check)
#
# Results go to ~/acceptance/<timestamp>_<tag>/. The services it had to start
# are left running; stop them with stop_capture_services.sh when done.
TAG=${1:?usage: $0 <tag> [duration_s] [dev_ws]}
DUR=${2:-300}
DEV_WS=${3:-}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

# ROS/catkin env scripts reference unset variables: source them before set -u
source "$HOME/husky_setup.sh" >/dev/null 2>&1
_husky_check_setup >/dev/null 2>&1
if [ -n "$DEV_WS" ]; then
    # shellcheck disable=SC1090
    source "$DEV_WS/devel/setup.bash"
fi
command -v roslaunch >/dev/null || { echo "ERROR: ROS environment not loaded"; exit 1; }
set -u

STAMP=$(date +%Y%m%d_%H%M%S)
OUT="$HOME/acceptance/${STAMP}_${TAG}"
mkdir -p "$OUT"
SESSION="test_${TAG}_$(date +'%d-%m-%Y_%Hh%Mm')"
DATA_ROOT=${HUSKY_DATASET_ROOT:-/media/administrator/data/images_eeha}
log() { echo "[$(date +%T)] $*" | tee -a "$OUT/run.log"; }

snapshot() {
    for i in enp1s0 enp2s0; do
        for c in rx_packets rx_dropped rx_missed_errors rx_fifo_errors rx_errors rx_crc_errors rx_length_errors; do
            printf '%s %s %s\n' "$i" "$c" "$(cat /sys/class/net/$i/statistics/$c 2>/dev/null)"
        done
    done
    echo "--- time"; timedatectl show -p NTPSynchronized -p TimeUSec 2>/dev/null
    chronyc tracking 2>/dev/null | sed -n '1,5p'
    echo "--- phc2sys (last lines)"; journalctl -u ptp_phc2sys -n 4 --no-pager -o cat 2>/dev/null
    echo "--- ptp4l (last lines)"; journalctl -u ptp_cameras_lidar -n 4 --no-pager -o cat 2>/dev/null
    echo "--- git"; git -C "$MA_PKG/.." log -1 --oneline 2>/dev/null
}

MA_PKG=$(rospack find multispectral_acquire 2>/dev/null)
log "tag=$TAG duration=${DUR}s dev_ws=${DEV_WS:-<none>} session=$SESSION"
log "multispectral_acquire from: ${MA_PKG:-<not found>}"
snapshot > "$OUT/pre.txt"

for s in husky_base sensors localization; do
    if ! systemctl is-active -q "$s"; then
        log "starting $s.service"
        sudo -n systemctl restart "$s.service" || { log "ERROR: could not start $s"; exit 1; }
        sleep 15
    fi
done

log "launching cameras"
CLEANUP="$MA_PKG/scripts/cleanup_stale_nodes.py"
[ -f "$CLEANUP" ] && python3 "$CLEANUP" /Multispectral 2>&1 | tee -a "$OUT/run.log"
setsid roslaunch multispectral_acquire multispectral_launch.launch \
    dataset_output_path:="$DATA_ROOT" session_folder:="$SESSION" > "$OUT/cameras.log" 2>&1 &
LPID=$!

ready=0
for _ in $(seq 1 60); do
    if timeout 3 rostopic echo -n 1 /Multispectral/visible_camera/image_with_metadata/metadata/frame_counter >/dev/null 2>&1 \
       && timeout 3 rostopic echo -n 1 /Multispectral/lwir_camera/image_with_metadata/metadata/frame_counter >/dev/null 2>&1; then
        ready=1; break
    fi
    sleep 2
done
if [ "$ready" -ne 1 ]; then
    log "ERROR: cameras not publishing after ~5 min, aborting"
    kill -INT -- -"$LPID" 2>/dev/null; sleep 20; kill -9 -- -"$LPID" 2>/dev/null
    exit 1
fi
log "cameras up; warm-up 20 s"
sleep 20

python3 "$HERE/probe_sensors.py" --duration "$DUR" --json "$OUT/probe.json" > "$OUT/probe.txt" 2>&1 &
PPID_PROBE=$!  # probe runs for DUR; with STRETCHES>1 it ends during the last stretch
# CPU and RAM of the whole OBC while recording (it is shared with base control,
# sensors, localization and the GUIs): one sample every 5 s.
sample_resources() {
    local prev cur a b c d e f g h
    read -r _ a b c d e f g h _ < /proc/stat; prev="$((a+b+c+d+e+f+g+h)) $((d+e))"
    while sleep 5; do
        read -r _ a b c d e f g h _ < /proc/stat; cur="$((a+b+c+d+e+f+g+h)) $((d+e))"
        set -- $prev $cur
        echo "$(date +%T) cpu_pct=$(( 100 * (($3 - $1) - ($4 - $2)) / ($3 - $1) )) mem_used_gb=$(awk '/MemTotal/{t=$2} /MemAvailable/{a=$2} END{printf "%.1f", (t-a)/1048576}' /proc/meminfo) load1=$(cut -d' ' -f1 /proc/loadavg)"
        prev=$cur
    done
}
sample_resources > "$OUT/resources.txt" &
RPID=$!
sleep 1
# N recordings separated by 8 s pauses (exercises the start/stop edges: every
# frame must be complete or absent, and in the folder of its recording).
STRETCHES=${STRETCHES:-1}
for k in $(seq 1 "$STRETCHES"); do
    log "recording ON ($k/$STRETCHES)"
    rosservice call /Multispectral/recording_control/set_recording "data: true" >/dev/null
    sleep $(( DUR / STRETCHES ))
    log "recording OFF"
    rosservice call /Multispectral/recording_control/set_recording "data: false" >/dev/null
    [ "$k" -lt "$STRETCHES" ] && sleep 8
done
wait "$PPID_PROBE"
ps -eo pcpu,rss,args --sort=-pcpu | head -n 13 | cut -c1-160 > "$OUT/top_processes.txt"
kill "$RPID" 2>/dev/null
sleep 5

log "stopping camera launch"
kill -INT -- -"$LPID" 2>/dev/null
for _ in $(seq 1 45); do kill -0 "$LPID" 2>/dev/null || break; sleep 1; done
kill -0 "$LPID" 2>/dev/null && { log "WARN: launch still alive, SIGKILL"; kill -9 -- -"$LPID" 2>/dev/null; }
sync

snapshot > "$OUT/post.txt"
clog() { sed 's/\x1b\[[0-9;]*m//g' "$OUT/cameras.log"; }  # launch log without colour codes
{
    echo "Failed to grab:           $(clog | grep -ac 'Failed to grab')"
    echo "Node restarts (respawn):  $(clog | grep -ac 'restarting process')"
    echo "ERROR lines:              $(clog | grep -ac '\[ERROR\]')"
    echo "--- pairing per buffer handler (sum of its 60 s reports)"
    clog | sed -nE 's/.*\[BufferHandler::([^]]*)\] Last 60 s: paired ([0-9]+), not paired ([0-9]+).*/\1 \2 \3/p' \
        | awk '{p[$1] += $2; n[$1] += $3} END {for (t in p) printf "%-58s paired %6d  not paired %d\n", t, p[t], n[t]}' | sort
    echo "--- last stream statistics of each camera driver (counters since the node started)"
    for a in BaslerAdapter FlirAdapter; do
        clog | grep -a "\[$a::[^]]*\]\[STREAM-STATS\]" | tail -n 1 | grep . || echo "$a: no [STREAM-STATS] line"
    done
    echo "--- OBC while recording ($(nproc) threads, $(awk '/MemTotal/{printf "%.0f", $2/1048576}' /proc/meminfo) GB; samples every 5 s, heaviest processes in top_processes.txt)"
    awk '{for (i = 2; i <= 4; i++) {split($i, kv, "="); s[kv[1]] += kv[2]; if (kv[2] > m[kv[1]]) m[kv[1]] = kv[2]} n++}
         END {if (n) printf "CPU %% mean %.0f max %.0f | RAM used GB mean %.1f max %.1f | load1 max %.2f (n=%d)\n",
                  s["cpu_pct"]/n, m["cpu_pct"], s["mem_used_gb"]/n, m["mem_used_gb"], m["load1"], n}' "$OUT/resources.txt"
    echo "--- NIC counter deltas"
    paste <(head -14 "$OUT/pre.txt") <(head -14 "$OUT/post.txt") | awk '{printf "%s %-18s %d\n", $1, $2, $6-$3}'
} > "$OUT/summary.txt"

# One session folder per recording: mult_$SESSION, mult_${SESSION}_2, ...
mapfile -t SESSION_DIRS < <(find "$DATA_ROOT" -maxdepth 1 -type d \
    \( -name "mult_$SESSION" -o -name "mult_${SESSION}_[0-9]*" \) | sort -V)
[ "${#SESSION_DIRS[@]}" -eq "$STRETCHES" ] \
    || log "WARN: ${#SESSION_DIRS[@]} session folder(s) mult_$SESSION* for $STRETCHES recording(s)"
# The pairing checks live next to the dataset format, in the capture package.
CHECKER="$MA_PKG/test/check_capture.py"
[ -n "$MA_PKG" ] && [ -f "$CHECKER" ] \
    || { CHECKER=""; log "check_capture.py not found in the capture package, pairing checks skipped"; }
for dir in "${SESSION_DIRS[@]}"; do
    name=$(basename "$dir")
    {
        python3 "$HERE/analyze_capture.py" "$dir"
        echo "zero-byte files: $(find "$dir" -type f -size 0 | wc -l)"
    } >> "$OUT/analysis.txt" 2>&1
    log "$name: summary $(grep -m 1 '^final:' "$dir/session_summary.yaml" 2>/dev/null || echo missing)"
    if [ -n "$CHECKER" ]; then
        echo "== $name" >> "$OUT/check.txt"
        python3 "$CHECKER" "$dir" >> "$OUT/check.txt" 2>&1
        log "$name: check_capture.py $(tail -n 1 "$OUT/check.txt")"
    fi
done
log "done -> $OUT"
cat "$OUT/summary.txt" "$OUT/probe.txt" "$OUT/analysis.txt" "$OUT/check.txt" 2>/dev/null
