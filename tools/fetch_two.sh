#!/bin/bash
# Two objects in one trip, one in each hand:  bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"
# Each "<scene-graph name>:<arm r|l>" is one tools/fetch_plan.sh run (same switches: GO=1 SEND=1 HORIZ_DEG= SLOW=3
# MINPX=1000 HOME_POSE="x y yaw" ROBOT_SSH=...). The first stays at the desk holding its object (STAY=1); the second
# starts from there (SKIP_INIT=1), picks with the other arm, drives back and holds its object out; then the first arm
# holds out too. If the first pick fails its run has already driven back: nothing more is done. If the second fails its
# run drives back with the first object still in the hand.
#   BOX=1 HOME_POSE="x y yaw" ...  the waiting place is a stand about 0.8 m in front of a box on a table: at the end
#   both objects are put into the box (tools/put_in_box.sh) instead of being held out.
set -uo pipefail
R=$(cd "$(dirname "$0")/.." && pwd); A=${1:?first "name:side"}; B=${2:?second "name:side"}
RUN=${RUN:-$R/work/aiw/fetch2_$(date +%m%d_%H%M%S)}
[ "${A##*:}" != "${B##*:}" ] || { echo "the two objects need different arms"; exit 1; }
echo "[$(date +%H:%M:%S)] [A] first object: ${A%%:*}, ${A##*:} arm"
BOX= STAY=1 SIDE=${A##*:} RUN=${RUN}_1 bash "$R/tools/fetch_plan.sh" "${A%%:*}" || { echo "[$(date +%H:%M:%S)] STOP: the first object was not picked (exit $?)"; exit 1; }
grep -q "staying at the desk" "${RUN}_1/fetch.log" || { echo "[$(date +%H:%M:%S)] STOP: the first run did not end holding at the desk"; exit 1; }
echo "[$(date +%H:%M:%S)] [B] second object: ${B%%:*}, ${B##*:} arm"
# BOX=1: the waiting place (HOME_POSE) is in front of a box; the second run puts both objects into it at the end
# (tools/put_in_box.sh; its own arm first, then the first arm) instead of holding them out
[ "${BOX:-0}" = 1 ] && export BOX="${B##*:}:${RUN}_2 ${A##*:}:${RUN}_1" || unset BOX
ALSO_PRESENT=${A##*:} SKIP_INIT=1 SIDE=${B##*:} RUN=${RUN}_2 bash "$R/tools/fetch_plan.sh" "${B%%:*}"; rc=$?
# the second run holds both out itself (inside its recording). Only when it came home without picking the second object
# does the first arm still have to be held out here.
if grep -q "^ARRIVED" "${RUN}_2/back.log" 2>/dev/null && ! grep -q "hold the first object out too\|put into the box" "${RUN}_2/fetch.log" && [ "${PRESENT:-1}" = 1 ] && [ "${SEND:-0}" = 1 ]; then
  echo "[$(date +%H:%M:%S)] [5] hold the first object out too (${A##*:} arm)"
  ( set +u; source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=30 SIDE=${A##*:}
    export ZENOH_SESSION_CONFIG_URI=${ZENOH_SESSION_CONFIG_URI:-$R/config/aiw_nav/zenoh_pc_client.json5}; python3 "$R/tools/aiw_present.py" --send )
fi
exit $rc
