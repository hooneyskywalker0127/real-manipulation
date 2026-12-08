#!/bin/bash
# Offline lift sweep: same object (base_link coords from work/aiw/real2), right-arm cuRobo model rebuilt with the lift frozen at each height.
# Moves nothing. The original model is backed up and restored at the end.
cd /workspace/aiw/real-manipulation || exit 1
GG=/workspace/aiw/venv/bin/python; export GGX=/workspace/aiw/GraspGenX
CUR=assets/robots/FFW/curobo; SRC=work/aiw/real2; SUM=/workspace/aiw/sweep_summary.log; : > $SUM
[ -d ${CUR}_orig ] || cp -a $CUR ${CUR}_orig
for L in 0.0 -0.1 -0.2 -0.3 -0.4 -0.5; do
  D=work/aiw/sweep_$L; rm -rf $D; mkdir -p $D
  cp $SRC/env.yaml $SRC/object_seen.obj $D/; cp -r $SRC/capture $D/capture
  $GG - <<EOF
import json
f = json.load(open("${CUR}_orig/frozen_joints.json")); f["lift_joint"] = $L
json.dump(f, open("$D/frozen.json", "w"))
q = json.load(open("$D/capture/joints.json")); q["lift_joint"] = $L
json.dump(q, open("$D/capture/joints.json", "w"))
EOF
  $GG tools/build_aiw_curobo.py --frozen $D/frozen.json > $D/build.log 2>&1
  ( cd $GGX && PYOPENGL_PLATFORM=egl PYGLET_HEADLESS=true timeout 240 $GG end2end/e2e_grasp_demo.py \
      --robot_config end2end/robots/ffw_sg2_right_arm.yaml --env_config /workspace/aiw/real-manipulation/$D/env.yaml \
      --mesh_file /workspace/aiw/real-manipulation/$D/object_seen.obj --capture_dir /workspace/aiw/real-manipulation/$D/capture \
      --capture_object obj_lang --start-joints /workspace/aiw/real-manipulation/$D/capture/joints.json \
      --task pick_and_place_back --playback_mode kinematic --no-viser --num_grasps 200 --topk 80 --grasp_threshold 0.7 \
      --planner graspmoe --hold_after_close_frames 150 --seed 0 --rank_grasps_by_confidence \
      --export-grasps /workspace/aiw/real-manipulation/$D/grasps.json --export-trajectory /workspace/aiw/real-manipulation/$D/trajectory.json \
      > /workspace/aiw/real-manipulation/$D/e2e.log 2>&1 )
  T=$([ -f $D/trajectory.json ] && echo PLAN_FOUND || echo no_plan)
  echo "lift $L: $T  (False attempts: $(grep -a '\[E2E\]   grasp idx=' $D/e2e.log | grep -c 'success=False'))" >> $SUM
done
rm -rf $CUR && mv ${CUR}_orig $CUR
echo "DONE (original model restored)" >> $SUM
