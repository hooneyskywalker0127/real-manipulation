source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash
export GG=/workspace/aiw/venv/bin/python GGX=/workspace/aiw/GraspGenX
R=/workspace/aiw/real-manipulation; RUN=$R/work/aiw/real10; CAP=$RUN/capture
cd $GGX
E2E_IK_PROBE=1 E2E_PROBE_NOSCENE=1 PYOPENGL_PLATFORM=egl PYGLET_HEADLESS=true $GG end2end/e2e_grasp_demo.py \
  --robot_config end2end/robots/ffw_sg2_right_arm.yaml --env_config "$RUN/env.yaml" --mesh_file "$RUN/object_seen.obj" \
  --capture_dir "$CAP" --capture_object obj_lang --start-joints "$CAP/joints.json" \
  --task pick_and_place_in_bin --playback_mode kinematic --no-viser \
  --num_grasps 200 --topk 80 --grasp_threshold 0.7 --planner graspmoe --hold_after_close_frames 150 --seed 0 --rank_grasps_by_confidence \
  --export-grasps "$RUN/grasps_probe2.json" --export-trajectory "$RUN/trajectory_probe2.json" > "$RUN/e2e_probe2.log" 2>&1
