# Nav2 인터페이스 (AI Worker FFW-SG2)

출처: ROBOTIS `ai_worker` main 759fd94 (`ffw_navigation`, `ffw_bringup`), docs.robotis.com.
실물과 Isaac Sim이 **같은 인터페이스**를 내야 Nav2를 그대로 쓴다. 아래가 그 규격이다.

## 프레임 / TF
| 항목 | 값 | 누가 발행 |
|---|---|---|
| `map` → `odom` | AMCL (또는 SLAM Toolbox) | Nav2 |
| `odom` → `base_link` | `enable_odom_tf: true` | swerve_drive_controller (Isaac: 우리가 발행) |
| `base_link` → 센서 링크들 | URDF | robot_state_publisher |

## 토픽
| 토픽 | 방향 | 비고 |
|---|---|---|
| `/scan_left`, `/scan_right` | 로봇 → | LakiBeam 1 x2, 270°, 25 m, 센서 프레임 |
| `/scan` | 로봇 → Nav2 | `dual_laser_merger` 가 합침: `target_frame: base_link`, -π~π, increment 0.006545 rad, 0.1 s, range 0.05~20 m |
| `/odom` | 로봇 → Nav2 | `odom_source: feedback` (바퀴 피드백) |
| `/cmd_vel` | Nav2 → 로봇 | swerve_drive_controller 입력, 타임아웃 1.0 s, 속도 모드 |
| `/joint_states` | 로봇 → | 기존 파이프라인과 동일 |

Nav2 안의 속도 경로: 컨트롤러 → `cmd_vel_smoothed` → collision_monitor → `/cmd_vel`.

## Nav2 설정 (`ffw_navigation/config/navigation.yaml`)
- 맵: `ffw_navigation/maps/map.yaml` (기본은 Gazebo 맵), 위치 추정 AMCL (`scan_topic: /scan`).
- `robot_radius: 0.4`, inflation 0.70, obstacle 최대 5.0 m (local) / raytrace 11.0 m.
- 플래너 NavFn, 컨트롤러 Regulated Pure Pursuit (`desired_linear_vel 0.5`, lookahead 0.4~0.6, `allow_reversing: false`).
- velocity_smoother: `max_velocity [0.5, 0.0, 1.5]` — **vy=0**, 하드웨어는 전방향이지만 설정은 차동구동처럼 쓴다.
- goal 허용오차: xy 0.25 m, yaw 0.05 rad.
- 대안: `navigation_mppi.yaml` (MPPI).
- collision_monitor 의 `FootprintApproach` 는 `enabled: False`, `scan` 소스만 켜짐.

## 실행 (로봇의 Orin 컨테이너)
```
ffw_sg2_follower_ai                                        # bringup
ros2 launch ffw_navigation navigation.launch.py            # 저장된 맵 + AMCL
ros2 launch ffw_navigation navigation.launch.py use_slam:=true   # 매핑
```
시뮬은 `use_sim_time:=true` + `/clock` 이 필요하다 (ROBOTIS Gazebo 는 `gz_bridge.yaml` 로 `clock`, `scan_left`, `scan_right` 를 연결).

## 통신 (PC ↔ 로봇)
- `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, `ROS_DOMAIN_ID=30` (arm64 Dockerfile).
- 로봇에서 `ros2 run rmw_zenoh_cpp rmw_zenohd`, PC는 `ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/<로봇IP>:7447"]'` (포트 7447).

## Isaac Sim 이 내야 하는 것 (아직 없음)
`/clock`, `/scan_left` + `/scan_right` (→ `/scan`), `/odom`, TF `odom→base_link`, `/cmd_vel` 구독.
현재 `tools/aiw_sim_ros.py` 는 `/joint_states`, 팔·머리·리프트 액션, ZED 만 낸다.

## 확인 안 된 것
- 라이다 센서 프레임 이름과 마운트 위치 (URDF에서 확인 필요; USD 프림은 `ffw_sg2_follower/world/lidar_{l,r}_link/lidar_{l,r}`).
- 바닥에서 라이다 높이 (collision_monitor 의 `min_height 0.15`, costmap 장애물 높이와 맞는지).
- 실제 주행 시 팔을 든 자세가 라이다 시야를 가리는지.
