# Isaac Sim 에서 Nav2 로 주행시키기: 설계 (소켓 방식)

상태 (2026-11-12): **Isaac 에서 돌아간다.** 4개 영상 (bottle, bottle_bin, box, box_bin) 이 `tools/aiw_nav_videos.sh` 로 만들어졌다 (`work/aiw/nav_videos/<이름>/`). 목표 도착 오차 0.2~0.3 cm, 이어서 pick-place 성공 (bottle 은 첫 시도 빈손 후 재시도로 성공).
- 쓴 것: `tools/aiw_isaac.py` (`NAV=1`: 베이스 이동, 오도메트리, 시뮬 시간, RTX 라이다 2개, 따라다니는 카메라), `tools/aiw_sim_ros.py`, `tools/aiw_sim_ros_run.sh` (`NAV=1`), `tools/aiw_nav_record.py`, `tools/aiw_nav_video.py`, `tools/aiw_nav_videos.sh`, `tools/aiw_explain_video.py` (앞에 주행 구간).
- Isaac 에서 알아낸 것:
  - `rep.orchestrator.step` 을 부르면 RTX 라이다가 멈춘다 → NAV 에서는 안 쓴다 (`sim.step` 만, capture_on_play 기본값).
  - USD 의 라이다 프림은 빔 1개짜리 뼈대라 점이 안 나온다. 로봇 계층 안에 프림을 더하거나 끄면 PhysX 가 articulation 을 다시 읽어 죽는다 → 센서를 스테이지 루트에 만들고 매 프레임 베이스를 따라 옮긴다 (`place_lidars`).
  - `SICK_tim781` 같은 설정 이름은 이 Isaac 에서 지원 목록에 없어 기본 패턴이 쓰인다. 높이각 ±1° 의 점만 2D 스캔으로 쓴다.
  - 책상 근처에서 AMCL 이 0.2~0.3 m 어긋난다 (책상·팔·물체가 맵에 없음) → AMCL 의 `tf_broadcast` 를 끄고 `map→odom` 을 시작 자세로 고정 (시뮬 오도메트리는 정확). AMCL 은 추정만 한다.
  - pick-place 가 닿는 범위가 몇 cm 라서 목표 허용 오차를 xy 0.02 m, yaw 0.03 rad 로 줄이고, 도착 뒤 3초 기다려 위치·방향을 다시 읽어 어긋나면 같은 목표를 다시 보낸다 (`tools/aiw_nav_goal.py`).
  - `ros2 launch` 는 종료 신호를 받아도 노드를 남긴다 → 자기 프로세스 그룹으로 띄워 그룹째 종료한다 (남은 노드가 다음 실행의 기동을 실패시켰다). 기동 경합(`docking_server`)은 다시 띄운다.
- 가짜 Isaac 시험 (GPU 없이) 은 `tools/aiw_nav_goal.py --self-test` 와 같은 소켓 메시지로 했고, 위 결과와 별개로 남겨 둔다.

## 구조
기존 `aiw_sim_ros_run.sh` 의 구조(Isaac ⇄ localhost 소켓 ⇄ 시스템 python ROS 노드)에 센서와 바퀴 신호만 더한다.

```
Isaac (tools/aiw_isaac.py robot)                 소켓 (127.0.0.1:6017)        ROS 노드 (tools/aiw_sim_ros.py)             Nav2
  RTX 라이다 x2 ──("scan", 두 라이다 방위각/거리)──────────────────────▶ 합쳐서 /scan  ────────────────────────▶  costmap, AMCL
  베이스 자세 적분 ──("odom", x, y, yaw, vx, vy, wz)───────────────────▶ /odom, TF odom→base_link ──────────────▶  AMCL, controller
  시뮬 시간 ───────("clock", t)──────────────────────────────────────────▶ /clock                                    use_sim_time
  베이스 이동 ◀──("vel", vx, vy, wz)─────────────────────────────────────  /cmd_vel 구독 ◀──────────────────────────  collision_monitor 출력
  (기존) ("js"/"img"/"traj"/"done") ← 그대로
```
`/joint_states` 는 이미 나간다. `base_link → 센서 링크` TF 는 `robot_state_publisher` 에 URDF(`assets/robots/FFW/ffw_description/urdf/ffw_sg2_follower.urdf`)를 주고 `/joint_states` 로 만든다.

## Isaac 쪽에 더할 것 (`aiw_isaac.py robot`)
1. **베이스 이동.** 지금은 `robot_physics()` 가 `FixedJoint` 를 켜서 몸통을 땅에 박아 둔다. 주행 모드에서는:
   - 방식 A (먼저): FixedJoint 를 끄고(로봇은 이미 중력 0), 매 스텝 루트 자세를 `cmd_vel` 적분값으로 직접 세운다 (articulation 루트 `set_world_poses`).
   - 방식 B (A 가 팔 구동과 충돌하면): FixedJoint 는 켜 두고 그 월드 쪽 앵커(`localPos0/localRot0`)를 매 스텝 옮긴다.
   - 바퀴·swerve 물리는 만들지 않는다 (Nav2 는 `cmd_vel` 과 `odom` 만 본다). 대신 **벽·선반과 부딪히지 않는다** — 막는 것은 Nav2 costmap 과 collision_monitor 뿐. 기본 속도 한계 0.5 m/s 로 둔다.
   - `cmd_vel` 이 1.0 s 안 오면 정지 (실제 컨트롤러의 `cmd_vel_timeout`).
2. **오도메트리.** 적분한 자세를 시작 자세 기준으로 `odom` 으로 보낸다. 오차는 처음엔 0 (완벽), 필요하면 잡음 추가.
3. **라이다.** USD 에 이미 RTX 라이다 2개가 있다 (`.../world/lidar_{l,r}_link/lidar_{l,r}`, 30 Hz, 25 m, 360° 패턴). 실제 센서처럼 ±135° 만 남기고(`cyclo_lab rtx_lidar.py` 가 하는 방식) 방위각/거리 배열을 보낸다. 주의: RTX 라이다 annotator 의 정확한 이름과 출력 형식은 Isaac 5.1 에서 확인해야 한다.
4. **시뮬 시간.** 스텝마다 `("clock", simt)`. 실제 Isaac 은 실시간보다 느릴 수 있어서 Nav2 는 `use_sim_time:=true` 로 돌리고 모든 발행 메시지의 stamp 를 이 시간으로 한다.
5. 렌더링: 주행 모드에서는 head/side 카메라 영상 녹화를 끌 수 있게 한다 (GPU 부하).

## ROS 노드 쪽에 더할 것 (`aiw_sim_ros.py`)
- `("scan")` 을 받아 두 라이다를 `base_link` 기준 하나로 합쳐 `/scan` (LaserScan) 발행. 파라미터는 실제 `dual_laser_merger` 와 같게: -π~π, increment 0.006545 rad, range 0.05~20 m, frame `base_link`.
- `("odom")` → `/odom` 과 TF `odom → base_link`. `("clock")` → `/clock`.
- `/cmd_vel` 구독 → `("vel", ...)` 로 Isaac 에 전달.
- 팔 관련 액션 서버는 그대로. 기존 `aiw_ros_*` 스크립트는 안 바뀐다.

## Nav2 쪽
- 이 PC 에는 **Nav2 가 설치돼 있지 않다** (`/opt/ros/jazzy` 에 `nav2_*` 없음, `robot_state_publisher` 와 `tf2_ros` 만 있음). `sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup` 이 필요하다 (사용자가 실행).
- 파라미터는 ROBOTIS 것을 그대로: `~/Documents/GitHub/_ref/ai_worker/ffw_navigation/config/navigation.yaml`. 바꾸는 것은 두 가지만 — AMCL 초기 자세를 로봇 시작점 `(-7.0, 3.5, 0)` 로, 맵을 `maps/nav2/map.yaml` 로.
- `ffw_navigation` 패키지는 빌드돼 있지 않으므로, `nav2_bringup` 의 `localization_launch.py` + `navigation_launch.py` 를 위 yaml 로 직접 부르는 launch 를 하나 쓴다 (`navigation.launch.py` 와 같은 구성).

## 실행 순서 (계획)
`aiw_sim_ros_run.sh` 에 `NAV=1` 을 더한다: zenoh 라우터 → Isaac(주행 모드) → ROS 노드 → `robot_state_publisher` → Nav2 → 목표 전송(`tools/aiw_nav_goal.py`) → 도착하면 기존 `aiw_pick_place.sh`.

## 시험 순서 (GPU 를 쓸 수 있을 때)
1. 센서만: Isaac 을 띄우고 `ros2 topic echo /scan`, `/odom`, TF 가 나오는지 + RViz 에서 `/scan` 이 맵의 벽과 겹치는지 (라이다 방향·높이 검증).
2. `ros2 topic pub /cmd_vel` 로 로봇이 움직이고 `/odom` 이 따라가는지.
3. Nav2 + AMCL: 초기 자세를 주고 `/scan` 이 맵과 맞는지, 그다음 작은 goal 하나.
4. `aiw_nav_goal.py` + 이어서 pick-place.

## 모르는 것 / 위험
- RTX 라이다 데이터를 Isaac 5.1 에서 꺼내는 API (이름·형식).
- 방식 A 가 articulation 과 잘 도는지.
- 라이다 높이가 선반 아래쪽(0.344 m)이라 점구름 맵의 0.2~0.5 m 슬랩과 실제 스캔이 맞는지.
- 팔을 든 자세가 라이다를 가리는지 (`nav2_interface.md` 참고).
- 책상 안쪽 goal (Nav2 가 거부할 수 있음).
