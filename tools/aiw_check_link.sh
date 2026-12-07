#!/bin/bash
# One look at the robot over ROS 2 (docs/run_modes.md, AIW_현장_체크리스트.txt [2]-[4]): what is there and what is missing.
# Moves nothing.   ROBOT_HOST=<robot ip, or its Tailscale 100.x ip> bash tools/aiw_check_link.sh
#                  NAV=1 ...   also what Nav2 needs: /scan and /odom rates, TF odom -> base_link, map -> odom, Nav2's nodes active
set -uo pipefail
: "${ROBOT_HOST:?set ROBOT_HOST=<robot ip>}"
ZED_NS=${ZED_NS:-/zed/zed_node}
set +u; source /opt/ros/jazzy/setup.bash; set -u
export RMW_IMPLEMENTATION=${RMW:-rmw_zenoh_cpp} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
export ZENOH_CONFIG_OVERRIDE="connect/endpoints=[\"tcp/$ROBOT_HOST:7447\"]"
ok() { echo "OK      $1"; }; no() { echo "MISSING $1"; bad=1; }; bad=0
T=$(timeout 15 ros2 topic list 2>/dev/null | grep -vxE "/rosout|/parameter_events"); A=$(timeout 15 ros2 action list 2>/dev/null)
echo "$T" | grep -qx /joint_states || { no "robot not reachable (no /joint_states): robot IP, port 7447, zenoh router on the robot, ROS_DOMAIN_ID, bringup"; exit 1; }
for t in /joint_states $ZED_NS/left/image_rect_color $ZED_NS/depth/depth_registered $ZED_NS/left/camera_info /scan /odom; do
  echo "$T" | grep -qx "$t" && ok "topic  $t" || no "topic  $t"; done
for a in arm_l arm_r head lift; do
  echo "$A" | grep -qx "/${a}_controller/follow_joint_trajectory" && ok "action /${a}_controller/follow_joint_trajectory" || no "action /${a}_controller/follow_joint_trajectory"; done
echo "$T" | grep -qx /joint_states && { timeout 10 ros2 topic echo /joint_states --once 2>/dev/null | grep -E "arm_r_joint1|gripper_r_joint1|head_joint1|lift_joint" | sort -u | head -4 | sed 's/^/        /'; }
echo "$T" | grep -qx $ZED_NS/depth/depth_registered && { echo -n "        depth Hz: "; timeout 8 ros2 topic hz $ZED_NS/depth/depth_registered 2>&1 | grep -m1 "average rate" || echo "no messages"; }
for t in left/image_rect_color depth/depth_registered; do   # simulation: bgra8 / 32FC1, frame zed_left_camera_optical_frame
  echo "$T" | grep -qx $ZED_NS/$t && echo "        $t: $(timeout 10 ros2 topic echo $ZED_NS/$t --once --no-arr 2>/dev/null | grep -E "^ *(frame_id|encoding):" | tr -s ' \n' ' ')"; done
info=$(timeout 10 ros2 topic echo $ZED_NS/left/camera_info --once 2>/dev/null | grep -E "^(height|width):" | tr '\n' ' ')
[ -n "$info" ] && echo "        camera_info $info (672x376 in the simulation; K is read from here either way)"
if [ "${NAV:-0}" = 1 ]; then
  for t in /scan /odom; do echo -n "        $t Hz: "; timeout 8 ros2 topic hz $t 2>&1 | grep -m1 "average rate" || { echo "no messages"; bad=1; }; done
  for f in "odom base_link" "map odom"; do
    timeout 8 ros2 run tf2_ros tf2_echo $f 2>&1 | grep -q "Translation" && ok "TF $f" || no "TF $f$([ "$f" = "map odom" ] && echo " (Nav2 + AMCL running? /initialpose given?)")"; done
  for n in controller_server planner_server bt_navigator amcl; do
    s=$(timeout 8 ros2 lifecycle get /$n 2>&1 | head -1); echo "$s" | grep -q "active" && ok "Nav2 /$n active" || no "Nav2 /$n: ${s:-not there}"; done
fi
[ $bad = 0 ] && echo "all there" || echo "something is missing (/scan and /odom only if Nav2 is wanted)"
