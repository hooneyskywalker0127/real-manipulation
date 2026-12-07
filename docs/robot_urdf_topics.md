# AI Worker SG2: URDF와 토픽 대조 (2026-12-01, 실물에서 읽음)

로봇(`ai_worker` 컨테이너)이 브링업된 상태에서 `/robot_description`, `/joint_states`, `/tf`, 컨트롤러 상태, 센서 `frame_id`를 직접 읽어 대조했다.

## 파일

| 파일 | 내용 |
|---|---|
| `assets/robots/FFW/ffw_sg2_follower_robot_description_20261201.urdf` | 로봇이 `/robot_description`으로 낸 원본 (수정 안 함) |
| `assets/robots/FFW/ffw_sg2_follower_robot_description_20261201_clean.urdf` | 고아 링크 1개만 제거한 복사본 |

로봇 이름 `ffw_sg2_follower`. 링크 50개(정리본), 관절 49개, 루트 `base_link` 하나.

## 일치하는 것

- `/joint_states`의 관절 25개는 전부 URDF에 있다.
- 컨트롤러 관절이 URDF와 같다.

| 컨트롤러 | 관절 |
|---|---|
| `arm_l_controller` | `arm_l_joint1`~`7`, `gripper_l_joint1` |
| `arm_r_controller` | `arm_r_joint1`~`7`, `gripper_r_joint1` |
| `head_controller` | `head_joint1`, `head_joint2` |
| `lift_controller` | `lift_joint` |

- 센서 `frame_id`는 TF와 같다.

| 토픽 | 타입 | frame_id |
|---|---|---|
| `/scan_left` | LaserScan | `lidar_l_link` |
| `/scan_right` | LaserScan | `lidar_r_link` |
| `/scan` | LaserScan | `base_link` |
| `/odom` | Odometry | `odom` |
| `/zed/zed_node/left/image_rect_color/compressed` | CompressedImage | `zed_left_camera_optical_frame` |
| `/zed/zed_node/right/image_rect_color/compressed` | CompressedImage | `zed_right_camera_optical_frame` |
| `/camera_left/camera_left/color/image_rect_raw/compressed` | CompressedImage | `camera_left_color_optical_frame` |
| `/camera_right/camera_right/color/image_rect_raw/compressed` | CompressedImage | `camera_right_color_optical_frame` |
| `/zed/zed_node/imu/data` | Imu | `zed_imu_link` |

- 명령 토픽 (읽어서 확인)

| 대상 | 토픽 | 타입 |
|---|---|---|
| 머리 | `/leader/joystick_controller_left/joint_trajectory` | JointTrajectory |
| 리프트 | `/leader/joystick_controller_right/joint_trajectory` | JointTrajectory |
| 왼팔/오른팔 | `/leader/joint_trajectory_command_broadcaster_left` / `_right` `/joint_trajectory` | JointTrajectory |
| 베이스 | `/cmd_vel` | Twist |
| 액션 | `/{arm_l,arm_r,head,lift}_controller/follow_joint_trajectory` | FollowJointTrajectory |

## 다른 것 (원본 URDF 기준)

1. **고아 링크**: 원본에 `$(arg prefix)lidar_r_link`라는 링크가 하나 더 있다. xacro 변수가 풀리지 않은 것이고 어떤 관절도 쓰지 않는다. 실제 오른쪽 라이다는 `lidar_r_link`. 정리본은 이 링크를 뺐다.
2. **`/joint_states`에 없는 관절**: `gripper_l_joint2~4`, `gripper_r_joint2~4` (URDF에는 움직이는 관절로 있음). 그리퍼 연동 관절로 보이나 확인하지 않았다.
3. **URDF에 없는 TF 프레임**: `odom`, `map`, `camera_*` (RealSense 드라이버 프레임), `zed_*` (ZED 드라이버 프레임), `lidar_l_link_calibrated`, `lidar_r_link_calibrated`. 센서 드라이버와 보정이 따로 내는 프레임이라 URDF에는 원래 없다.
4. 메쉬 경로는 `package://...` 형식이라 `ffw_description` 패키지의 `meshes`가 있어야 모델이 보인다.

## 미확인

- `gripper_*_joint2~4`가 mimic 관절인지.
- 시뮬레이션(Isaac 등)에서 이 URDF를 불러오면 위 TF 프레임이 필요한지.
