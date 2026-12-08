#!/bin/bash
# The robot-side half of this repo, for a robot that comes back clean (docs/aiw_restore.md).
#   bash tools/aiw_robot_setup.sh             check only: what on the robot matches this repo (reads, changes nothing)
#   APPLY=1 bash tools/aiw_robot_setup.sh     copy the files, apply the two ai_worker changes, install the keyboard teleop
# ROBOT_SSH: how to reach the robot's host (default: the reverse tunnel, ssh -p 2222 robotis@localhost). The container is
# ai_worker; its /workspace is ~/ai_worker/docker/workspace on the host. APPLY=1 keeps a .orig of what it replaces in
# the ai_worker repo. Not in this repo (site data, kept locally): maps/aiw_261202, scene_graph_261202.
set -uo pipefail
R=$(cd "$(dirname "$0")/.." && pwd); ROBOT_SSH=${ROBOT_SSH:-ssh -p 2222 robotis@localhost}; APPLY=${APPLY:-0}
WS='~/ai_worker/docker/workspace'; AW='~/ai_worker'
# local file -> path under the robot's workspace
FILES=(tools/fetch_nav.py:fetch_nav.py tools/posture.py:posture.py tools/aiw_grab_scan.py:aiw_grab_scan.py
       tools/aiw_ros_capture.py:aiw_ros_capture.py tools/aiw_bag_extract.py:aiw_bag_extract.py
       tools/aiw_arm_to.py:aiw_arm_to.py tools/cam_page.py:cam_page.py
       config/aiw_nav/navigation_zed_layer.yaml:navigation_zed_layer.yaml
       maps/aiw_261202/map_glim_desk.pgm:worker_map_glim_desk_261202/map_glim_desk.pgm
       maps/aiw_261202/map_glim_desk.yaml:worker_map_glim_desk_261202/map_glim_desk.yaml
       scene_graph_261202/dsg_tabletop_inventory.json:scene_graph/dsg_tabletop_inventory.json)
for f in "${FILES[@]}"; do
  src=$R/${f%%:*}; dst=${f##*:}
  [ -f "$src" ] || { echo "MISSING HERE  ${f%%:*}"; continue; }
  if [ "$APPLY" = 1 ]; then
    $ROBOT_SSH "mkdir -p $WS/$(dirname "$dst") && cat > $WS/$dst" < "$src" && echo "copied  $dst"
  else
    there=$($ROBOT_SSH "md5sum $WS/$dst 2>/dev/null | cut -c1-32"); here=$(md5sum "$src" | cut -c1-32)
    [ "$there" = "$here" ] && echo "same     $dst" || echo "$([ -z "$there" ] && echo "absent  " || echo "differs ") $dst"
  fi
done
# the two changes to ROBOTIS's ai_worker repo on the robot (robot_patches/ai_worker): ZED depth on, ZED frames on the head
echo "ai_worker repo: $($ROBOT_SSH "cd $AW && git log -1 --format=%h && git status --short | tr '\n' ' '")"
echo "ZED depth_mode: $($ROBOT_SSH "grep -m1 -o \"depth_mode: '[A-Z_]*'\" $AW/ffw_bringup/config/common/common_stereo.yaml")  (wanted ULTRA)"
echo "camera.launch.py has the head-mount TF: $($ROBOT_SSH "grep -c zed_mount_tf $AW/ffw_bringup/launch/camera.launch.py")  (wanted 2)"
echo "keyboard teleop in the container: $($ROBOT_SSH "docker exec ai_worker dpkg -l ros-jazzy-teleop-twist-keyboard 2>/dev/null | grep -c ^ii")  (wanted 1)"
if [ "$APPLY" = 1 ]; then
  $ROBOT_SSH "cd $AW/ffw_bringup && cp -n config/common/common_stereo.yaml config/common/common_stereo.yaml.orig && sed -i \"s/depth_mode: 'NONE'/depth_mode: 'ULTRA'/\" config/common/common_stereo.yaml && cp -n launch/camera.launch.py launch/camera.launch.py.orig"
  $ROBOT_SSH "cat > $AW/ffw_bringup/launch/camera.launch.py" < "$R/robot_patches/ai_worker/camera.launch.py.patched"
  $ROBOT_SSH "docker exec ai_worker bash -c 'apt-get update -qq && apt-get install -y --no-install-recommends ros-jazzy-teleop-twist-keyboard'" | tail -1
  echo "applied. The bringup must be restarted for the camera changes (and rebuilt if ffw_bringup is installed without symlinks)."
fi
