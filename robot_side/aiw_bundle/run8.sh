source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=30
cd /workspace/aiw/real-manipulation
export GG=/workspace/aiw/venv/bin/python GGX=/workspace/aiw/GraspGenX G1=/workspace/aiw/g1-factory-tidy R=/workspace/aiw/real-manipulation
SOURCE=real RUN=work/aiw/real8 RMW=rmw_fastrtps_cpp SEND=0 MINPX=500 YMAX=-0.05 QUERY='red pringles can' ON='black foam' bash tools/aiw_pick_place.sh
