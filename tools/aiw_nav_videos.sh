#!/bin/bash
# The four videos of 261103 (bottle, bottle_bin, box, box_bin), each now starting with Nav2 driving the robot to the desk:
# NAV=1 sim run (tools/aiw_sim_ros_run.sh) -> explained video (tools/aiw_explain_video.py) in work/aiw/nav_videos/<name>/.
# One spec can be run alone:  ONLY=box_bin bash tools/aiw_nav_videos.sh     A failed run is logged and the next one still runs.
cd "$(dirname "$0")/.."
ISAAC=${ISAAC:-/home/sehoon/miniconda3/envs/env_isaaclab/bin/python}
T="ROBOTIS AI Worker | ROS 2 | Nav2 + C-RADIO + GraspGenX + cuRobo"
for spec in "bottle|warehouse_ffw_sg2_task.usda|bottle|pick_and_place_back|Pick up the bottle on the desk and put it back down.|drives to the desk with Nav2, picks up a bottle and puts it back" \
            "bottle_bin|warehouse_ffw_sg2_task_bin.usda|bottle|pick_and_place_in_bin|Pick up the bottle on the desk and put it in the purple bin.|drives to the desk with Nav2 and puts a bottle in a bin" \
            "box|warehouse_ffw_sg2_task_box.usda|cardboard box|pick_and_place_back|Pick up the cardboard box on the desk and put it back down.|drives to the desk with Nav2, picks up a cardboard box and puts it back" \
            "box_bin|warehouse_ffw_sg2_task_box_bin.usda|cardboard box|pick_and_place_in_bin|Pick up the cardboard box on the desk and put it in the purple bin.|drives to the desk with Nav2 and puts a cardboard box in a bin"; do
  IFS='|' read -r d sc q tk sentence what <<< "$spec"
  [ -n "${ONLY:-}" ] && [ "$ONLY" != "$d" ] && continue
  RUN=work/aiw/nav_$d; rm -rf "$RUN"; mkdir -p "$RUN"
  NAV=1 SCENE=$sc QUERY="$q" TASK=$tk RUN=$RUN bash tools/aiw_sim_ros_run.sh > "$RUN/driver.log" 2>&1
  if [ ! -f "$RUN/result.json" ] || [ ! -f "$RUN/nav_viz.mp4" ]; then echo "$d: run failed, see $RUN/driver.log"; continue; fi
  mkdir -p work/aiw/nav_videos/$d
  "$ISAAC" tools/aiw_explain_video.py "$RUN" "$sentence" work/aiw/nav_videos/$d "AI Worker $what from one sentence | $T" \
    > "$RUN/explain.log" 2>&1 && echo "$d: done" || echo "$d: video failed, see $RUN/explain.log"
done
