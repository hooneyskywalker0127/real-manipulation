#!/bin/bash
# Offline: would the box step still find an arm path if the robot had stood closer to or farther from the box, and
# does leaving the hand orientation free matter? Replans a finished box step from its saved capture. Nothing is sent.
#   bash tools/put_in_box_sweep.sh BOX_RUN "l:PICK_RUN" "r:PICK_RUN" [OUT_DIR]
# BOX_RUN: the box folder of a run (BOX_RUN/l/capture, BOX_RUN/r/capture, as tools/put_in_box.sh left them).
# PICK_RUN: the run that picked the object that arm holds.
#   MAP_POSE="x y yaw_deg"   the robot's map pose in that run (the lidar match line of BOX_RUN/box.log); without it
#                            only the no-go box behind the base is used instead of the map boxes
#   SHIFTS="-0.15 -0.10 -0.05 0 0.05 0.10"   m, + = closer to the box
#   MODES="free grasped"     free: every hand of tools/aiw_put_in_box.py; grasped: only the hand as it grasped
# One line per condition: the near wall's distance, what the planner said, and the verdict of tools/aiw_check_traj.py.
# One planner run per condition. Like the real step, it rewrites the arm's robot yaml for the body as it stood
# (tools/build_aiw_curobo.py --carve-only).
R=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
GG=${GG:-/home/sehoon/miniconda3/envs/graspgenx/bin/python}
B=$(readlink -f "$1"); shift
SPECS=(); while [ $# -gt 0 ] && [[ "$1" == [lr]:* ]]; do SPECS+=("$1"); shift; done
OUT=${1:-$B/sweep}; mkdir -p "$OUT"
[ ${#SPECS[@]} -gt 0 ] || { echo "usage: bash tools/put_in_box_sweep.sh BOX_RUN \"l:PICK_RUN\" [\"r:PICK_RUN\"] [OUT_DIR]"; exit 2; }
for spec in "${SPECS[@]}"; do
  A=${spec%%:*}; PICK=$(readlink -f "${spec#*:}")
  [ -f "$B/$A/capture/joints.json" ] || { echo "no capture for the $A arm in $B"; continue; }
  SIDE=$A CUDA_VISIBLE_DEVICES="" $GG "$R/tools/build_aiw_curobo.py" --carve-only --frozen "$B/$A/capture/joints.json" > "$OUT/carve_$A.log" 2>&1
  for SH in ${SHIFTS:--0.15 -0.10 -0.05 0 0.05 0.10}; do for MODE in ${MODES:-free grasped}; do
    D=$OUT/${A}_${SH}_${MODE}; rm -rf "$D"; mkdir -p "$D"; ln -sfn "$B/$A/capture" "$D/capture"
    SIDE=$A SHIFT_X=$SH MAP_POSE="$MAP_POSE" HANDS_ONLY=$MODE $GG "$R/tools/aiw_put_in_box.py" "$D" --pick-run "$PICK" > "$D/put.log" 2>&1
    V="-"
    [ -f "$D/trajectory.json" ] && V=$(SIDE=$A CUDA_VISIBLE_DEVICES="" $GG "$R/tools/aiw_check_traj.py" "$D" 2>&1 | grep -a -E "^\[check\] (clear of every box|JOINT NEAR|THROUGH AN)" | head -1 | cut -c9-70)
    echo "$A arm, near wall $(grep -a -o 'BOXFACE [0-9.-]*' "$D/put.log" | head -1 | cut -d' ' -f2) m, $MODE | $(grep -a -E '^\[put\] (planned|NO PLAN|REFUSED)' "$D/put.log" | head -1 | sed -E 's/^\[put\] //; s/; object.*//' | cut -c1-50) | $V"
  done; done
done | tee "$OUT/sweep.txt"
