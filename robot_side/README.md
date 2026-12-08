# robot_side

로봇(ROBOTIS AI Worker FFW-SG2) 안에만 있던 스크립트와 설정을 2026-12-08 반납 전에 그대로 옮겨 온 것입니다.
그때그때 확인용으로 쓴 일회성 파일이 대부분이고, 이후 손보지 않았습니다. 계속 쓰는 로봇 쪽 파일
(`fetch_nav.py`, `posture.py`, `aiw_grab_scan.py`, `aiw_ros_capture.py`, `aiw_bag_extract.py`, `aiw_arm_to.py`,
`cam_page.py`, `navigation_zed_layer.yaml`)은 여기가 아니라 `tools/`와 `config/aiw_nav/`에 있고,
`tools/aiw_robot_setup.sh`가 로봇에 넣습니다 (`docs/aiw_restore.md`).

아래 설명은 각 파일의 첫 주석 줄입니다. 주석이 없는 파일은 비워 뒀습니다.

## workspace

로봇의 `/workspace` (11/24 ~ 12/08)

| 파일 | 첫 주석 줄 |
|---|---|
| `aiw_lidar.py` |  |
| `bagview.py` |  |
| `extract.py` |  |
| `floor.py` |  |
| `imucheck.py` |  |
| `js.py` |  |
| `nav_start.sh` | Nav2 on the saved map without the footprint collision monitor (its radius-0.4 circle contains the robot's own  |
| `navigation_no_footprint_monitor.yaml` |  |
| `navigation_zed_cloud.yaml` |  |
| `patch_wind.py` |  |
| `plan_only.py` | 2D Goal Pose(/goal_pose_disabled) -> planner only (ComputePathToPose). Never sends NavigateToPose/cmd_vel. |
| `retract.py` | Send the first 181 frames of the plan (zero pose -> pre-grasp pose) in reverse, at half speed, to arm_r_contro |
| `revcheck.py` |  |
| `run4.sh` |  |
| `run5.sh` |  |
| `run6.sh` |  |
| `scan_accum.py` | Read-only: accumulate /scan endpoints in the map frame + robot path. Publishes nothing. |

## aiw_bundle

로봇의 `/workspace/aiw` (11/23 ~ 11/26, Jetson에서 전부 돌려 보던 때)

| 파일 | 첫 주석 줄 |
|---|---|
| `back13.py` | Send the whole real13 plan in reverse with the gripper held open, at half speed, to arm_r_controller. |
| `back15.py` | Send the whole real15 plan in reverse with the gripper held open, at half speed, to arm_r_controller. |
| `bag2mp4.py` |  |
| `constraints.txt` |  |
| `exec13.sh` |  |
| `exec15.sh` |  |
| `extract_map.py` |  |
| `ffw_sg2_joint_states_names.txt` |  |
| `head.py` |  |
| `lift.py` |  |
| `ls.py` |  |
| `ls2.py` |  |
| `mkparams.py` |  |
| `near.py` |  |
| `pd1.sh` |  |
| `pd2.sh` |  |
| `pd3.sh` |  |
| `probe.sh` |  |
| `probe2.sh` |  |
| `probe3.sh` |  |
| `radius.sh` | Same real3 object data, observed scene cropped to a ball of radius R around the object. Moves nothing. |
| `run10.sh` |  |
| `run11.sh` |  |
| `run12.sh` |  |
| `run13.sh` |  |
| `run14.sh` |  |
| `run15.sh` |  |
| `run7.sh` |  |
| `run8.sh` |  |
| `run9.sh` |  |
| `scan_near.py` |  |
| `shell.py` |  |
| `snap.py` |  |
| `spheres.py` | Which robot collision spheres touch the camera-seen scene at the captured joint state? CPU only, moves nothing |
| `sweep.sh` | Offline lift sweep: same object (base_link coords from work/aiw/real2), right-arm cuRobo model rebuilt with th |
| `topic_sizes.py` |  |
| `up.sh` | ZED depth on (idempotent), then follower bringup |
| `view.py` | Latest head-camera frame (ZED left, already JPEG on the compressed topic) -> /workspace/aiw/view/latest.jpg. R |
| `wh.py` |  |
