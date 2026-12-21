#!/usr/bin/env bash
# Stop everything that moves the robot or writes data, then power the robot off.
#
#   husky_safe_shutdown.sh [--no-poweroff] [--dry-run] [options]
#
#   1. stop autonomy: the robot stops before anything else does;
#   2. recording OFF: ask each rig's recording owner through
#      /<rig>/recording_control/set_recording (data: false); the recording
#      topics are never published here;
#   3. wait until the session folders written in the last RECENT_MIN minutes
#      have had no new file for QUIET_S seconds (at most MAX_WAIT_S);
#   4. stop multispectral_cameras + fisheye_cameras + slam (together; slam closes
#      its map session), then any `rosbag record` still running (SIGINT, so the
#      bag is closed), then sensors;
#   5. sync;
#   6. power off (skipped with --no-poweroff).
#
# Runs as administrator: the stop/poweroff commands go through `sudo -n` with
# the exact NOPASSWD rules of husky_manager/src/web_manager/sudoers.d/husky-manager
# (so never a password prompt). Every step has a timeout: the script never hangs,
# and a failed step is logged and the next one still runs.
# Log: stdout and the journal (`journalctl -t husky_safe_shutdown`).
#
# Options:
#   --no-poweroff        do steps 1-5 only (stop everything safely)
#   --dry-run            only report what would be done (implies --no-poweroff)
#   --dataset-root DIR   default /media/administrator/data/images_eeha
#   --rigs "R1 R2"       rig namespaces whose recording owner is asked to stop
#                        (default "Multispectral Fisheye")
#   --quiet-secs N       no new file for N s (default 3)
#   --max-wait N         bound of the wait in step 3 [s] (default 30)
#   --recent-min N       session folders written in the last N min (default 10)
#
# Exit codes: 0 done; 1 usage; 2 done with warnings (see log); 3 power-off
# command failed; 4 another instance is running.
set -u
# Decimal point in awk/printf whatever the system locale (es_ES writes "0,3")
export LC_ALL=C

PROG=husky_safe_shutdown
DATASET_ROOT=${HUSKY_DATASET_ROOT:-/media/administrator/data/images_eeha}
RIGS=${HUSKY_RECORDING_RIGS:-"Multispectral Fisheye"}
FIRST_UNITS="autonomy.service"
WRITER_UNITS="multispectral_cameras.service fisheye_cameras.service slam.service"   # stopped together
LATER_UNITS="sensors.service"                                           # after everything that reads them
ROSBAG_PATTERN=${ROSBAG_PATTERN:-'/rosbag/record( |$)'}                 # pgrep -f: record_bag@ units, a terminal
BAG_TIMEOUT=${BAG_TIMEOUT:-20}                                          # to close the bags [s]
QUIET_S=3
MAX_WAIT_S=30
RECENT_MIN=10
STOP_TIMEOUT=${STOP_TIMEOUT:-60}     # per unit; the units have TimeoutStopSec=45
SYNC_TIMEOUT=${SYNC_TIMEOUT:-60}
ROS_TIMEOUT=${ROS_TIMEOUT:-10}
HUSKY_SETUP_SH=${HUSKY_SETUP_SH:-/home/administrator/husky_setup.sh}
LOCK_FILE=${LOCK_FILE:-/tmp/husky_safe_shutdown.lock}
# Exact paths of the sudoers rules (sudo matches the command path and arguments).
SYSTEMCTL=/usr/bin/systemctl
SHUTDOWN=/usr/sbin/shutdown

POWEROFF=1
DRY_RUN=0
warnings=0

usage() { sed -n '2,/^set -u/p' "$0" | sed '$d; s/^# \{0,1\}//'; }

log() {  # log LEVEL message...
    local level=$1 prio
    shift
    printf '%s [%s] %s\n' "$(date '+%F %T')" "$level" "$*"
    case $level in INFO|STEP) prio=info ;; WARN) prio=warning ;; *) prio=err ;; esac
    command -v logger >/dev/null 2>&1 && logger -t "$PROG" -p "user.$prio" -- "$level: $*" 2>/dev/null
    return 0
}
step() { log STEP "$*"; }   # start of a step: the web manager shows them as a checklist
warn() { log WARN "$*"; warnings=$((warnings + 1)); }
uptime_s() { cut -d' ' -f1 /proc/uptime; }
elapsed() { awk -v a="$1" -v b="$(uptime_s)" 'BEGIN { printf "%.1f", b - a }'; }

while [ $# -gt 0 ]; do
    case $1 in
        --no-poweroff) POWEROFF=0 ;;
        --dry-run) DRY_RUN=1; POWEROFF=0 ;;
        --dataset-root) DATASET_ROOT=${2:?}; shift ;;
        --rigs) RIGS=${2:?}; shift ;;
        --quiet-secs) QUIET_S=${2:?}; shift ;;
        --max-wait) MAX_WAIT_S=${2:?}; shift ;;
        --recent-min) RECENT_MIN=${2:?}; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "$PROG: unknown option '$1' (see --help)" >&2; exit 1 ;;
    esac
    shift
done
for v in "$QUIET_S" "$MAX_WAIT_S" "$RECENT_MIN"; do
    [[ $v =~ ^[0-9]+$ ]] || { echo "$PROG: '$v' is not a whole number of seconds/minutes" >&2; exit 1; }
done

# One instance at a time (e.g. a double click in a GUI).
if { exec 9>>"$LOCK_FILE"; } 2>/dev/null; then
    if command -v flock >/dev/null 2>&1 && ! flock -n 9; then
        log ERROR "another $PROG is running (lock $LOCK_FILE)"
        exit 4
    fi
else
    log WARN "cannot open lock file $LOCK_FILE, running without lock"
fi

trap 'log WARN "interrupted"; exit 2' INT TERM

# ---- 2. recording OFF ---------------------------------------------------------
ros_ready() {  # 0 ready, 1 not reachable (warned), 2 skipped by --dry-run
    if ! command -v rostopic >/dev/null 2>&1 || [ -z "${ROS_MASTER_URI:-}" ]; then
        # Same environment as the systemd units. Not in a dry run: husky_ros_setup
        # also mounts the data disk.
        if [ "$DRY_RUN" = 1 ]; then
            log INFO "[dry-run] no ROS environment; would source $HUSKY_SETUP_SH and ask the recording owners to stop"
            return 2
        fi
        # shellcheck disable=SC1090
        [ -f "$HUSKY_SETUP_SH" ] && { source "$HUSKY_SETUP_SH" && _husky_check_setup; } >/dev/null 2>&1
    fi
    command -v rostopic >/dev/null 2>&1 || { warn "rostopic not found (ROS environment missing)"; return 1; }
    timeout -k 2 "$ROS_TIMEOUT" rostopic list >/dev/null 2>&1 \
        || { warn "ROS master ${ROS_MASTER_URI:-?} not reachable"; return 1; }
}

recording_off() {
    # The rig's recording_control node is the only publisher of
    # /<rig>/recording_enabled; it is asked through its service, never by
    # publishing the topic (a second latched publisher could win on reconnect).
    local rig srv rc out
    ros_ready
    rc=$?
    [ $rc -eq 2 ] && return
    if [ $rc -ne 0 ]; then
        log WARN "recording owners not reachable; the capture nodes stop with their services anyway"
        return
    fi
    for rig in $RIGS; do
        srv=/$rig/recording_control/set_recording
        if ! timeout -k 2 "$ROS_TIMEOUT" rosservice list 2>/dev/null | grep -qx "$srv"; then
            log INFO "$rig: no recording owner running ($srv absent), nothing to stop"
            continue
        fi
        if [ "$DRY_RUN" = 1 ]; then
            log INFO "[dry-run] would call $srv false"
            continue
        fi
        if out=$(timeout -k 2 "$ROS_TIMEOUT" rosservice call "$srv" "data: false" 2>&1) \
           && grep -q "success: True" <<<"$out"; then
            log INFO "$rig: recording stopped ($srv)"
        else
            warn "$rig: $srv did not confirm the stop: $(tr '\n' ' ' <<<"$out")"
        fi
    done
}

# ---- 3. wait until no new files -------------------------------------------------
# A file created (or renamed into place) in a folder updates the folder's mtime,
# so the newest mtime of the session folders and their sensor subfolders tells
# when the buffer handlers wrote their last file.
recent_dirs() {  # timeout: a stalled disk must not block the shutdown
    timeout -k 1 10 find "$DATASET_ROOT" -mindepth 1 -maxdepth 2 -type d -mmin "-$RECENT_MIN" \
        -printf "$1" 2>/dev/null
}

wait_quiet() {
    local active t0 now newest age
    if ! timeout -k 1 5 test -d "$DATASET_ROOT"; then
        warn "dataset root $DATASET_ROOT not found (disk not mounted?): nothing to wait for"
        return
    fi
    active=$(recent_dirs '%P\n' | cut -d/ -f1 | sort -u | paste -sd' ')
    if [ -z "$active" ]; then
        log INFO "no session folder written in the last $RECENT_MIN min"
        return
    fi
    if [ "$DRY_RUN" = 1 ]; then
        log INFO "[dry-run] would wait for ${QUIET_S}s without new files (max ${MAX_WAIT_S}s) in: $active"
        return
    fi
    log INFO "waiting for ${QUIET_S}s without new files (max ${MAX_WAIT_S}s) in: $active"
    t0=$(uptime_s)
    while :; do
        now=$(date +%s.%N)
        newest=$(recent_dirs '%T@\n' | sort -n | tail -1)
        age=$(awk -v n="$now" -v m="${newest:-0}" 'BEGIN { printf "%.1f", n - m }')
        if awk -v a="$age" -v q="$QUIET_S" 'BEGIN { exit !(a >= q) }'; then
            log INFO "no new files for ${age}s (waited $(elapsed "$t0")s)"
            return
        fi
        if awk -v e="$(elapsed "$t0")" -v m="$MAX_WAIT_S" 'BEGIN { exit !(e >= m) }'; then
            warn "files still being written after ${MAX_WAIT_S}s (last ${age}s ago): stopping anyway"
            return
        fi
        sleep 0.5
    done
}

# ---- 1, 4. stop the services and the recorders ---------------------------------------
stop_unit() {  # returns 1 on a problem (runs in a subshell for the parallel stop)
    local u=$1 state out rc t0
    state=$(systemctl is-active "$u" 2>/dev/null)
    case $state in
        inactive|failed|unknown)
            log INFO "$u is $state, nothing to stop"
            return 0 ;;
    esac
    if [ "$DRY_RUN" = 1 ]; then
        log INFO "[dry-run] would run: sudo -n $SYSTEMCTL stop $u (now ${state:-?})"
        return 0
    fi
    log INFO "stopping $u (${state:-state unknown})"
    t0=$(uptime_s)
    out=$(timeout -k 5 "$STOP_TIMEOUT" sudo -n "$SYSTEMCTL" stop "$u" 2>&1)
    rc=$?
    if [ $rc -eq 0 ]; then
        log INFO "$u stopped in $(elapsed "$t0")s"
        return 0
    elif [ $rc -eq 124 ] || [ $rc -eq 137 ]; then
        log WARN "$u: stop not finished after ${STOP_TIMEOUT}s"
    else
        log WARN "$u: stop failed (exit $rc): ${out:-no output}"
    fi
    return 1
}

stop_rosbags() {  # husky_navigation's record_bag@ units or a terminal: SIGINT is a clean end for both
    local pids pid t0
    pids=$(pgrep -f "$ROSBAG_PATTERN" | paste -sd' ')
    if [ -z "$pids" ]; then
        log INFO "no rosbag being recorded"
        return
    fi
    if [ "$DRY_RUN" = 1 ]; then
        log INFO "[dry-run] would close the rosbag recorders with SIGINT: $pids"
        return
    fi
    log INFO "closing the rosbag recorders: $pids"
    for pid in $pids; do
        kill -INT "$pid" 2>/dev/null || warn "rosbag recorder $pid: cannot signal it (another user's?)"
    done
    t0=$(uptime_s)
    while pgrep -f "$ROSBAG_PATTERN" >/dev/null; do
        if awk -v e="$(elapsed "$t0")" -v m="$BAG_TIMEOUT" 'BEGIN { exit !(e >= m) }'; then
            warn "rosbag still recording after ${BAG_TIMEOUT}s: its last bag may stay as .active (rosbag reindex)"
            return
        fi
        sleep 0.5
    done
    log INFO "rosbags closed in $(elapsed "$t0")s"
}

stop_services() {
    local u pids=() pid
    step "Stop the cameras and the SLAM"
    for u in $WRITER_UNITS; do
        stop_unit "$u" &
        pids+=($!)
    done
    for pid in "${pids[@]}"; do
        wait "$pid" || warnings=$((warnings + 1))
    done
    step "Close the rosbags"
    stop_rosbags
    step "Stop the sensors"
    for u in $LATER_UNITS; do
        stop_unit "$u" || warnings=$((warnings + 1))
    done
}

# ---- main ---------------------------------------------------------------------------
T_START=$(uptime_s)
log INFO "safe shutdown started (poweroff=$POWEROFF dry_run=$DRY_RUN user=$(id -un) dataset=$DATASET_ROOT)"
step "Stop the autonomy"
for u in $FIRST_UNITS; do
    stop_unit "$u" || warnings=$((warnings + 1))
done
step "Recording off"
recording_off
step "Wait for the last files"
wait_quiet
stop_services
step "Write everything to disk"

if [ "$DRY_RUN" = 1 ]; then
    log INFO "[dry-run] would run: sync"
else
    log INFO "sync"
    timeout -k 5 "$SYNC_TIMEOUT" sync || warn "sync did not finish in ${SYNC_TIMEOUT}s (disk I/O stalled?)"
fi

if [ "$POWEROFF" = 1 ]; then
    step "Power off"
    if [ "$warnings" -gt 0 ]; then
        log WARN "safe stop done in $(elapsed "$T_START")s with $warnings warning(s); powering off" \
            "(systemd stops whatever is still running)"
    else
        log INFO "everything stopped cleanly in $(elapsed "$T_START")s; powering off"
    fi
    out=$(timeout -k 5 30 sudo -n "$SHUTDOWN" -h now 2>&1)
    rc=$?
    if [ $rc -ne 0 ]; then
        log ERROR "power-off failed (exit $rc): ${out:-no output}. Is the sudoers rule for '$SHUTDOWN -h now' installed?"
        exit 3
    fi
    exit 0
fi

for u in $FIRST_UNITS $WRITER_UNITS $LATER_UNITS; do
    log INFO "$u: $(systemctl is-active "$u" 2>/dev/null)"
done
if [ "$warnings" -gt 0 ]; then
    log WARN "safe stop done in $(elapsed "$T_START")s with $warnings warning(s), not powering off"
    exit 2
fi
log INFO "everything stopped cleanly in $(elapsed "$T_START")s, not powering off"
exit 0
