#!/bin/bash
# ON the robot (its Orin container, or the Jetson host), AIW_현장_체크리스트.txt [2] and "[현장에서 같이 알아볼 것]": the Jetson, zenoh, bringup.
# Moves nothing.   bash aiw_check_robot.sh       (tools/aiw_check_robot.sh is in ~/jetson_bundle/real-manipulation/)
set -uo pipefail
bad=0; ok() { echo "OK      $1"; }; no() { echo "MISSING $1"; bad=1; }
echo "## Jetson"; cat /etc/nv_tegra_release 2>/dev/null | head -1 || echo "(no /etc/nv_tegra_release: inside the container?)"
cat /proc/device-tree/model 2>/dev/null; echo; free -h | sed -n 1,2p; df -h / | sed -n 2p; nvidia-smi 2>/dev/null | grep -m1 -i "MiB" || tegrastats --interval 500 2>/dev/null | head -1
echo "## network"; hostname -I; command -v tailscale >/dev/null && { tailscale ip -4 2>/dev/null | sed 's/^/tailscale /'; } || echo "tailscale not installed (curl -fsSL https://tailscale.com/install.sh | sh ; sudo tailscale up)"
echo "## ROS 2"; echo "RMW=${RMW_IMPLEMENTATION:-unset} DOMAIN=${ROS_DOMAIN_ID:-unset}   (want rmw_zenoh_cpp, 30)"
[ "${RMW_IMPLEMENTATION:-}" = rmw_zenoh_cpp ] && ok "RMW" || no "RMW_IMPLEMENTATION is not rmw_zenoh_cpp"; [ "${ROS_DOMAIN_ID:-}" = 30 ] && ok "ROS_DOMAIN_ID 30" || no "ROS_DOMAIN_ID is not 30"
ps -eo cmd | grep -v grep | grep -q rmw_zenohd && ok "zenoh router running" || no "zenoh router: ros2 run rmw_zenoh_cpp rmw_zenohd"
ss -ltn 2>/dev/null | grep -q ":7447" && ok "port 7447 listening" || no "port 7447 not listening"
T=$(timeout 15 ros2 topic list 2>/dev/null); A=$(timeout 15 ros2 action list 2>/dev/null)
for t in /joint_states /scan /odom; do echo "$T" | grep -qx $t && ok "topic $t" || no "topic $t"; done
for a in arm_l arm_r head lift; do echo "$A" | grep -qx "/${a}_controller/follow_joint_trajectory" && ok "action ${a}_controller" || no "action ${a}_controller (bringup: ffw_sg2_follower_ai)"; done
echo "$T" | grep -q "^/zed/" && ok "ZED topics" || no "ZED: ros2 launch ffw_bringup camera_zed.launch.py camera_model:=zedm ros_params_override_path:=<config/zed_depth.yaml>"
[ $bad = 0 ] && echo "robot ready" || echo "fix the MISSING ones first"
