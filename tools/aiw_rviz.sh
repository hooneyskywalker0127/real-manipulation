#!/bin/bash
# RViz2 on this PC for the robot's SLAM / Nav2, following the ROBOTIS manual
# (External ROS 2 Communication + Navigation): Zenoh client -> robot router on :7447.
# usage: bash tools/aiw_rviz.sh map     # mapping.rviz  (SLAM Toolbox panel, /map, /scan)
#        bash tools/aiw_rviz.sh nav     # navigation.rviz (2D Pose Estimate / 2D Goal Pose)
# ZENOH_ENDPOINT: where the robot's router is reachable from this PC.
#   default localhost:7447 = the reverse tunnel (-R 7447:<robot ip>:7447) opened from a laptop on the robot's network.
set -e
MODE=${1:-map}
ZENOH_ENDPOINT=${ZENOH_ENDPOINT:-localhost:7447}
CFG=${CFG:-/home/sehoon/Documents/GitHub/_ref/ai_worker/ffw_navigation/rviz}
case "$MODE" in
  map) RVIZ=$CFG/mapping.rviz ;;
  nav) RVIZ=$CFG/navigation.rviz ;;
  *) echo "map or nav"; exit 1 ;;
esac
RVIZ=${RVIZ_FILE:-$RVIZ}     # RVIZ_FILE: custom .rviz (e.g. a full-map view for videos)
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=30
export ZENOH_CONFIG_OVERRIDE="transport/shared_memory/enabled=true;mode=\"client\";connect/endpoints=[\"tcp/$ZENOH_ENDPOINT\"]"
ros2 daemon stop >/dev/null 2>&1 || true
echo "topics seen through the router (should list /scan, /joint_states ...):"
timeout 15 ros2 topic list | head -20
exec rviz2 -d "$RVIZ"
