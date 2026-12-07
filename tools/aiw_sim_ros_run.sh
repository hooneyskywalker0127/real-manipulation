#!/bin/bash
# The whole task the way it will run on the real AI Worker, with Isaac Sim standing in for the robot behind ROS 2:
#   zenoh router  +  Isaac robot (tools/aiw_isaac.py robot)  +  its ROS 2 face (tools/aiw_sim_ros.py)
#   then  SOURCE=real tools/aiw_pick_place.sh  -- the pipeline exactly as on the robot: start pose over the controllers'
#   actions, one ZED frame + /joint_states over topics, plan, the plan to arm_r_controller over its action.
# Only ROBOT_HOST differs on the real robot (here: this PC's own zenoh router).
#
#   RUN=work/aiw/ros_bottle bash tools/aiw_sim_ros_run.sh                          bottle back on the desk
#   SCENE=warehouse_ffw_sg2_task_box.usda QUERY="cardboard box" TASK=pick_and_place_in_bin RUN=... bash ...
#   NAV=1 ...   the robot starts at NAV_START ("x,y,yaw", default -7.0,3.5,0.0) and Nav2 drives it to NAV_GOAL (default the
#               spot the scene puts it at, -2.68 -2.87 0.0) first; what Nav2 saw goes to $RUN/nav_log.jsonl and the drive to
#               $RUN/nav_viz.mp4 (needs the Nav2 packages: docs/nav2_interface.md)
set -uo pipefail
R=${R:-$(cd "$(dirname "$0")/.." && pwd)}
ISAAC=${ISAAC:-/home/sehoon/miniconda3/envs/env_isaaclab/bin/python}
RUN=$(realpath -m "${RUN:?set RUN=<output dir>}"); PORT=${PORT:-6017}
mkdir -p "$RUN"
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=30
export NAV=${NAV:-0} NAV_START=${NAV_START:--7.0,3.5,0.0}
NAV_GOAL=${NAV_GOAL:--2.68 -2.87 0.0}
rosenv() { set +u; source /opt/ros/jazzy/setup.bash; set -u; }
pids=()
nav_stop() { [ -n "${NAV_PID:-}" ] && { kill -INT -- -$NAV_PID 2>/dev/null; sleep 6; kill -KILL -- -$NAV_PID 2>/dev/null; NAV_PID=; }; }   # ros2 launch leaves its nodes behind unless the whole group goes
cleanup() { nav_stop; for p in "${pids[@]}"; do kill "$p" 2>/dev/null; done; }
trap cleanup EXIT

( rosenv; exec ros2 run rmw_zenoh_cpp rmw_zenohd ) > "$RUN/zenohd.log" 2>&1 & pids+=($!)
"$ISAAC" "$R/tools/aiw_isaac.py" robot "$RUN/robot" "$PORT" > "$RUN/isaac.log" 2>&1 & ISAAC_PID=$!
( rosenv; exec python3 "$R/tools/aiw_sim_ros.py" "$RUN/robot" --port "$PORT" ) > "$RUN/sim_ros.log" 2>&1 & ROS_PID=$!
until grep -q "aiw_sim_ros\] up" "$RUN/sim_ros.log" 2>/dev/null; do
  kill -0 $ISAAC_PID 2>/dev/null || { echo "Isaac died"; tail -5 "$RUN/isaac.log"; exit 1; }; sleep 2
done
sleep 3
# the ROS 2 graph the pipeline sees, for the record (and the video)
( rosenv; { echo "## nodes"; ros2 node list; echo "## topics"; ros2 topic list -t; echo "## actions"; ros2 action list -t; } ) \
  > "$RUN/ros_graph.txt" 2>&1
if [ "$NAV" = 1 ]; then
  for try in 1 2 3; do                    # Nav2's lifecycle manager sometimes asks docking_server before it is up: "Failed to bring up"
    ( rosenv; exec setsid ros2 launch "$R/tools/aiw_nav2.launch.py" ) > "$RUN/nav2.log" 2>&1 & NAV_PID=$!
    until [ "$(grep -c "Managed nodes are active" "$RUN/nav2.log" 2>/dev/null)" -ge 2 ] || grep -q "Failed to bring up" "$RUN/nav2.log"; do
      kill -0 $ISAAC_PID 2>/dev/null || { echo "Isaac died"; tail -5 "$RUN/isaac.log"; exit 1; }
      kill -0 $ROS_PID 2>/dev/null || { echo "the ROS node died"; tail -5 "$RUN/sim_ros.log"; exit 1; }; sleep 2
    done
    grep -q "Failed to bring up" "$RUN/nav2.log" || break
    echo "Nav2 bringup failed (try $try), starting it again"; nav_stop
  done
  ( rosenv; exec python3 "$R/tools/aiw_nav_record.py" "$RUN/nav_log.jsonl" ) > "$RUN/nav_record.log" 2>&1 & REC_PID=$!
  sleep 2
  ( rosenv; python3 "$R/tools/aiw_nav_goal.py" --map-goal $NAV_GOAL --send ) 2>&1 | tee "$RUN/nav_goal.log"
  nav_rc=${PIPESTATUS[0]}
  sleep 2; kill $REC_PID 2>/dev/null
  [ "$nav_rc" = 0 ] || { echo "Nav2 did not get there (exit $nav_rc): see $RUN/nav2.log, $RUN/isaac.log"; exit 1; }
  python3 "$R/tools/aiw_nav_video.py" "$RUN/nav_log.jsonl" "$RUN/nav_viz.mp4" $NAV_GOAL
fi
# up to TRIES looks: aiw_ros_execute exits 3 when the gripper closed on nothing (it has already backed the arm out);
# the next try captures and plans again from where things now are. The last try's files end up in $RUN.
for k in $(seq 1 ${TRIES:-3}); do
  T="$RUN/try$k"; mkdir -p "$T"
  SOURCE=real ROBOT_HOST=127.0.0.1 POSE=$([ $k = 1 ] && echo 1 || echo 0) SEND=1 RUN="$T" \
    bash "$R/tools/aiw_pick_place.sh" > "$T/stdout.log" 2>&1
  rc=$?; echo "try $k: pipeline exit $rc" | tee -a "$RUN/tries.log"
  cp -r "$T"/* "$RUN/" 2>/dev/null
  [ $rc = 3 ] || break
done
sleep 3
kill $ROS_PID 2>/dev/null; sleep 5; kill -9 $ROS_PID 2>/dev/null   # Isaac sees the socket close, writes the video
wait $ISAAC_PID
cp "$RUN/robot/full.mp4" "$RUN/robot/result.json" "$RUN/" 2>/dev/null
cat "$RUN/tries.log"; grep -a "robot:" "$RUN/isaac.log" | tail -2
