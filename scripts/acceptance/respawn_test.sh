#!/usr/bin/env bash
# Camera self-recovery test while recording.
#   respawn_test.sh [dev_ws]
# Kills the camera nodes in three ways while recording and checks that they
# respawn, that img_name numbering continues and that no earlier file is
# overwritten (file mtimes must be monotonic with the frame index).
TAG=respawn
DEV_WS=${1:-}
source "$HOME/husky_setup.sh" >/dev/null 2>&1
_husky_check_setup >/dev/null 2>&1
[ -n "$DEV_WS" ] && source "$DEV_WS/devel/setup.bash"
set -u
OUT="$HOME/acceptance/$(date +%Y%m%d_%H%M%S)_$TAG"; mkdir -p "$OUT"
SESSION="test_${TAG}_$(date +'%d-%m-%Y_%Hh%Mm')"
DATA_ROOT=${HUSKY_DATASET_ROOT:-/media/administrator/data/images_eeha}
S=$DATA_ROOT/mult_$SESSION
log() { echo "[$(date +%T)] $*" | tee -a "$OUT/run.log"; }
count() { ls "$S/$1" 2>/dev/null | grep -c '\.yaml$'; }

python3 "$(rospack find multiespectral_acquire)/scripts/cleanup_stale_nodes.py" /Multiespectral | tee -a "$OUT/run.log"
setsid roslaunch multiespectral_acquire multiespectral_launch.launch dataset_output_path:="$DATA_ROOT" \
    session_folder:="$SESSION" > "$OUT/cameras.log" 2>&1 &
LPID=$!
for _ in $(seq 1 90); do
    timeout 3 rostopic echo -n 1 /Multiespectral/lwir_camera/image_with_metadata/metadata/frame_counter >/dev/null 2>&1 \
      && timeout 3 rostopic echo -n 1 /Multiespectral/visible_camera/image_with_metadata/metadata/frame_counter >/dev/null 2>&1 && break
    sleep 2
done
log "cameras up"
rosservice call /Multiespectral/recording_control/set_recording "data: true" >/dev/null
sleep 25
log "visible=$(count visible) lwir=$(count lwir) before kill -9 basler"
ref=$(ls "$S/visible" | grep png | head -5 | tail -1); ref_mtime=$(stat -c %Y "$S/visible/$ref" 2>/dev/null)
pkill -9 -f basler_camera_handler && log "killed -9 basler_camera_handler (ref file $ref)"
sleep 60
log "visible=$(count visible) lwir=$(count lwir) after basler respawn window"
rosnode kill /Multiespectral/lwir_camera >/dev/null 2>&1 && log "rosnode kill lwir_camera"
sleep 40
log "visible=$(count visible) lwir=$(count lwir) after lwir soft kill"
pkill -9 -f flir_camera_handler && log "killed -9 flir_camera_handler"
sleep 45
log "visible=$(count visible) lwir=$(count lwir) after lwir kill -9"
rosservice call /Multiespectral/recording_control/set_recording "data: false" >/dev/null
sleep 3
t0=$(date +%s.%N)
kill -INT -- -"$LPID"
for _ in $(seq 1 60); do kill -0 "$LPID" 2>/dev/null || break; sleep 0.5; done
log "launch stop took $(echo "$(date +%s.%N) - $t0" | bc) s ($(kill -0 "$LPID" 2>/dev/null && echo STILL ALIVE || echo clean))"
sync

{
    echo "== respawn / resume lines"
    grep -aE "Resuming img_name|restarting process|process has died|finished cleanly|exit code" "$OUT/cameras.log" | sed 's/\x1b\[[0-9;]*m//g' | cut -c1-160
    echo "== overwrite check (mtime must grow with index)"
    for sdir in visible lwir lidar_pointcloud; do
        python3 - "$S/$sdir" <<'PY'
import os, sys
d = sys.argv[1]
fs = sorted(f for f in os.listdir(d) if f.endswith('.yaml'))
idx = [int(f[:-5]) for f in fs]
mt = [os.stat(os.path.join(d, f)).st_mtime for f in fs]
bad = sum(1 for a, b in zip(mt, mt[1:]) if b < a - 0.5)
gaps = [(a, b) for a, b in zip(idx, idx[1:]) if b != a + 1]
print("%-18s files=%d range=%d..%d non-monotonic-mtime=%d gaps=%s" % (os.path.basename(d), len(fs), idx[0], idx[-1], bad, gaps[:6]))
PY
    done
    echo "ref $ref mtime before=$ref_mtime after=$(stat -c %Y "$S/visible/$ref" 2>/dev/null)"
} | tee "$OUT/result.txt"
log "done -> $OUT"
