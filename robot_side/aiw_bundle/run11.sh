source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=30
cd /workspace/aiw/real-manipulation
export GG=/workspace/aiw/venv/bin/python GGX=/workspace/aiw/GraspGenX G1=/workspace/aiw/g1-factory-tidy R=/workspace/aiw/real-manipulation
E2E_IK_PROBE=1 SOURCE=real RUN=work/aiw/real11 RMW=rmw_fastrtps_cpp SEND=0 MINPX=500 TASK=pick_and_place_in_bin BIN='cardboard box' QUERY='red pringles can' ON='table' bash tools/aiw_pick_place.sh
