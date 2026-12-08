#!/bin/bash
# The robot stands in front of the box holding objects: put each into the box, one arm after the other.
#   bash tools/put_in_box.sh RUN "r:PICK_RUN" ["l:PICK_RUN"]      plans only;  SEND=1 sends (SLOW=3: a third of the speed)
# RUN: a new folder; PICK_RUN: the run that picked what that arm holds. Steps, each printed as it starts:
#   look at the box (head camera, C-RADIO BOX_QUERY) -> turn/close in until its near wall is at BOX_AT (x, and the box's middle at y) in front of the base
#   (fetch_nav.py --align; ALIGN=0 skips) -> lidar pose for the map boxes -> per arm: picture, cuRobo plan with the held
#   object attached (tools/aiw_put_in_box.py), tools/aiw_check_traj.py, send (tools/aiw_ros_execute.py --plain).
# Do not edit while a run is going.
set -uo pipefail
R=$(cd "$(dirname "$0")/.." && pwd); RUN=${1:?run folder}; shift
ROBOT_SSH=${ROBOT_SSH:-ssh -p 2222 robotis@localhost}; SEND=${SEND:-0}; SLOW=${SLOW:-3}
BOX_QUERY=${BOX_QUERY:-cardboard box}; BOX_AT=${BOX_AT:-0.62 0.0}; ALIGN=${ALIGN:-1}
export GGX=${GGX:-/home/sehoon/Projects/GraspGenX}; G1=${G1:-/home/sehoon/Documents/GitHub/g1-factory-tidy}
GG=${GG:-/home/sehoon/miniconda3/envs/graspgenx/bin/python}
export ZENOH_SESSION_CONFIG_URI=${ZENOH_SESSION_CONFIG_URI:-$R/config/aiw_nav/zenoh_pc_client.json5}
mkdir -p "$RUN"
robot() { $ROBOT_SSH "docker exec ai_worker bash -c 'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=30; $*'"; }
pc_ros() { ( set +u; source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=30; "$@" ); }
say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$RUN/box.log"; }
look() {   # $1 = folder: one head-camera frame taken on the robot, prepared, the box found in it -> "FOUND obj_bin n x y z"
  rm -rf "$1"; mkdir -p "$1/capture"
  robot "rm -rf /tmp/cap; python3 /workspace/aiw_ros_capture.py /tmp/cap --ns /zed/zed_node 1>&2 && tar -C /tmp/cap -czf - ." 2>> "$1/cap.err" | tar -C "$1/capture" -xzf - || return 1
  CUDA_VISIBLE_DEVICES="" $GG "$R/tools/aiw_prepare_capture.py" "$1/capture" >> "$1/find.log" 2>&1 || return 1
  $GG "$G1/grasp/find_by_text.py" "$1/capture" "$BOX_QUERY" --on table --label obj_bin --reach 1.4 --grow-radius 0.25 --pad-px 10 2>&1 | grep -a "^\[text\]\|^FOUND\|^NOT" >> "$1/find.log"
  grep -q "^FOUND obj_bin" "$1/find.log" || return 1
  FACE_ONLY=1 CUDA_VISIBLE_DEVICES="" $GG "$R/tools/aiw_put_in_box.py" "$1" --pick-run none 2>/dev/null | grep "^BOXFACE"; }   # "BOXFACE x y": the near wall, the middle across

if [ "$ALIGN" = 1 ]; then
  read -r TX TY <<< "$BOX_AT"
  for i in 1 2 3; do
    say "[box 1] look $i: where the box's near wall is in front of the robot (wanted $TX, $TY)"
    read -r _ FX FY < <(look "$RUN/look$i") || true
    [ -n "${FX:-}" ] || { say "    STOP: the box is not seen from here"; exit 2; }
    say "    near wall seen at $FX, $FY"
    python3 -c "import sys,math;fx,fy,tx,ty=map(float,sys.argv[1:]);sys.exit(0 if abs(math.hypot(fx,fy)-math.hypot(tx,ty))<0.04 and abs(math.atan2(fy,fx)-math.atan2(ty,tx))<0.07 else 1)" $FX $FY $TX $TY && { say "    close enough"; break; }
    [ $i = 3 ] && break
    if [ "$SEND" != 1 ]; then say "    plan only (SEND=0): not driving"; break; fi
    say "    base correction: turn and close in"
    robot "python3 /workspace/fetch_nav.py --align $FX $FY $TX $TY --go" | tee "$RUN/align$i.log" | grep -E "ALIGN|robot|align|ARRIVED|too large|blocked|turning only" | tee -a "$RUN/box.log" || true
    grep -q ARRIVED "$RUN/align$i.log" || { say "    correction did not finish; planning from here"; break; }
    unset FX FY
  done
fi
say "[box 2] where the lidar says the robot stands (for the map boxes)"
robot "timeout 90 python3 /workspace/aiw_grab_scan.py" | grep '^{"frame"' | tail -1 > "$RUN/scan.json"
read -r _ MX MY MYAW MSCORE < <(python3 "$R/tools/aiw_lidar_match.py" "$RUN/scan.json" | grep ^POSE) || true
say "    lidar match: (${MX:-?}, ${MY:-?}, ${MYAW:-?} deg) score ${MSCORE:-?}"
MAPP=""; python3 -c "import sys;sys.exit(0 if float(sys.argv[1])>=0.75 else 1)" "${MSCORE:-0}" 2>/dev/null && MAPP="$MX $MY $MYAW" || say "    score below 0.75: planning with the box and its table only"

rc=0
for spec in "$@"; do
  S=${spec%%:*}; PICK=${spec#*:}; A=$([ "$S" = l ] && echo left || echo right); D="$RUN/$S"
  say "[box 3] $A arm: picture, then the plan over the box with the held object attached"
  look "$D" > /dev/null || true
  grep -q "^FOUND obj_bin" "$D/find.log" 2>/dev/null || { say "    STOP: the box is not seen"; rc=2; break; }
  SIDE=$S CUDA_VISIBLE_DEVICES="" $GG "$R/tools/build_aiw_curobo.py" --carve-only --frozen "$D/capture/joints.json" > "$D/carve.log" 2>&1
  SIDE=$S MAP_POSE="$MAPP" $GG "$R/tools/aiw_put_in_box.py" "$D" --pick-run "$PICK" > "$D/put.log" 2>&1 || true
  grep -a "^\[put\]" "$D/put.log" | tee -a "$RUN/box.log"
  [ -f "$D/trajectory.json" ] || { say "    STOP: no plan for the $A arm; nothing sent"; rc=3; break; }
  SIDE=$S CUDA_VISIBLE_DEVICES="" $GG "$R/tools/aiw_check_traj.py" "$D" 2>&1 | grep -a "^\[check\]" | tee "$D/check.log" | tee -a "$RUN/box.log" || true
  grep -q "^\[check\] clear of every box" "$D/check.log" || { say "    STOP: the check refused the plan; nothing sent"; rc=5; break; }
  say "[box 4] $A arm: $([ "$SEND" = 1 ] && echo "SENDING: over the box, open, fold back (speed 1/$SLOW)" || echo "plan only (SEND=1 sends)")"
  SIDE=$S pc_ros python3 "$R/tools/aiw_ros_execute.py" "$D/trajectory.json" --plain --slow "$SLOW" $([ "$SEND" = 1 ] && echo --send) 2>&1 | tee "$D/exec.log" | tee -a "$RUN/box.log"
  if [ "$SEND" = 1 ]; then grep -q "all rows: .* error_code 0" "$D/exec.log" || { say "    STOP: the arm did not finish"; rc=4; break; }; say "    $A arm: in the box, arm folded back"; fi
done
say "[box] done (exit $rc)"
exit $rc
