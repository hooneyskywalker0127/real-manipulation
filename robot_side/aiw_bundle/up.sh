#!/bin/bash
# ZED depth on (idempotent), then follower bringup
sed -i "68s/'NONE'/'ULTRA'/" /root/ros2_ws/src/ai_worker/ffw_bringup/config/common/common_stereo.yaml
grep -n "depth_mode:" /root/ros2_ws/src/ai_worker/ffw_bringup/config/common/common_stereo.yaml | cut -c1-50
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=30 RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 launch ffw_bringup ffw_sg2_follower_ai.launch.py
