source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=30 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
cd /workspace/aiw/real-manipulation
python3 tools/aiw_ros_execute.py work/aiw/real15/trajectory.json --slow 2 --send
