#!/bin/bash
# Same real3 object data, observed scene cropped to a ball of radius R around the object. Moves nothing.
cd /workspace/aiw/GraspGenX; SUM=/workspace/aiw/radius_summary.log; : > $SUM
for R in 0.4 0.6 0.8 1.0; do
  NEAR_R=$R PYOPENGL_PLATFORM=egl PYGLET_HEADLESS=true timeout 200 /workspace/aiw/venv/bin/python end2end/e2e_near.py \
    --robot_config end2end/robots/ffw_sg2_right_arm.yaml --env_config /workspace/aiw/real-manipulation/work/aiw/real3/env.yaml \
    --mesh_file /workspace/aiw/real-manipulation/work/aiw/real3/object_seen.obj --capture_dir /workspace/aiw/real-manipulation/work/aiw/real3/capture \
    --capture_object obj_lang --start-joints /workspace/aiw/real-manipulation/work/aiw/real3/capture/joints.json --task pick_and_place_back \
    --playback_mode kinematic --no-viser --num_grasps 200 --topk 80 --grasp_threshold 0.7 --planner graspmoe --hold_after_close_frames 150 --seed 0 \
    --rank_grasps_by_confidence --export-grasps /workspace/aiw/r_grasps.json --export-trajectory /workspace/aiw/r_traj_$R.json > /workspace/aiw/radius_$R.log 2>&1
  L=/workspace/aiw/radius_$R.log
  echo "R=$R: kept=$(grep -a 'NEAR TEST' $L | grep -v 'e2e - ' | sed 's/.*kept \([0-9]*\).*/\1/') success=$(grep -a '\[E2E\]   grasp idx=' $L | grep -c 'success=True') fail=$(grep -a '\[E2E\]   grasp idx=' $L | grep -c 'success=False')" >> $SUM
done
echo DONE >> $SUM
