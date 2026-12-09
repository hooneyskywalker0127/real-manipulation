# tools

실행 스크립트 모음입니다. 스크립트끼리 `tools/<이름>` 경로로 서로를 부르고, 일부는 로봇
컨테이너의 `/workspace/`에 같은 이름으로 복사해 쓰므로 한 폴더에 둡니다. 각 파일 맨 위
주석에 용도와 사용법이 있습니다.

## 가져오기 (실물: 씬 그래프 → Nav2 → 집기 → 복귀)

| 파일 | 하는 일 |
|---|---|
| `fetch_two.sh` | 두 물체를 한 번에. 물체마다 팔을 지정해 `fetch_plan.sh`를 두 번 부릅니다 |
| `put_in_box.sh` | 든 물체를 앞에 있는 상자에 넣기. 상자 앞에서 자리 보정, 팔마다 계획·검사·실행 (`fetch_two.sh`의 `BOX=1`이 부릅니다) |
| `aiw_put_in_box.py` | 든 물체를 붙인 채 상자 벽을 넘어가 놓고 팔을 접는 경로를 cuRobo로 계획합니다 |
| `put_in_box_sweep.sh` | 끝난 상자 단계를 저장된 사진으로 다시 계획합니다. 로봇이 더 가깝거나 멀리 섰을 때, 손 방향을 고정했을 때 경로가 나오는지 봅니다 (로봇 없이) |
| `fetch_plan.sh` | 한 물체의 전체 흐름. 설 자리 선택, 카메라 보정, 집기, 복귀, 내밀기 |
| `fetch_nav.py` | (로봇) 씬 그래프 조회, 설 자리 선택(`--stand`), 카메라 보정(`--align`), Nav2 주행, 예상 위치(`--expect`) |
| `fetch_watch.sh` | 실행 중인 가져오기의 단계와 실패 줄만 한 줄씩 보여 줍니다 |
| `aiw_robot_setup.sh` | 로봇 쪽 파일 넣기. 그냥 돌리면 로봇과 레포가 같은지 확인만, `APPLY=1`이면 복사와 설치 |
| `aiw_arm_to.py` | (로봇) 한 팔을 정해 둔 관절 경유점으로 천천히 올리거나 내립니다 |
| `cam_page.py` | (로봇) 머리 카메라를 웹 페이지(8099)로 보여 줍니다 |
| `posture.py` | (로봇) 리프트와 머리 자세. 리프트는 -0.23 m 아래로 내리지 않습니다 |
| `aiw_grab_scan.py`, `aiw_lidar_match.py` | 라이다 한 장을 지도에 맞춰 로봇의 실제 위치를 구합니다 |
| `aiw_map_boxes.py` | Nav2 지도의 책상, 랙, 벽, 로봇 뒤 금지 구역을 팔 계획용 장애물 상자로 |
| `aiw_check_traj.py` | 팔에 보내기 전 검사 (장애물 상자, 관절 한계, 물체 근처 통과, 든 물체와 상판) |
| `aiw_present.py` | 복귀 후 물체를 든 팔을 앞으로 내밉니다 |
| `aiw_fine_approach.py`, `aiw_nav_goal.py`, `aiw_cam_page.py` | 초기 접근 방식과 머리 카메라 웹 페이지 (지금 흐름에서는 쓰지 않음) |

## 집어 옮기기 (C-RADIO → GraspGenX → cuRobo, Isaac Sim과 실물 공통)

| 파일 | 하는 일 |
|---|---|
| `aiw_pick_place.sh` | 한 장 캡처 → 물체 찾기 → 파지 후보 → 계획 → 검사 → 실행 |
| `aiw_ros_capture.py`, `aiw_prepare_capture.py` | 실물 머리 카메라 한 장과 관절 상태를 캡처 형식으로 저장 |
| `aiw_ros_execute.py`, `aiw_ros_pose.py` | 계획을 팔 컨트롤러로 전송, 시작 자세로 이동 |
| `aiw_obstacles.py` | 보이는 책상과 상자 벽을 장애물로 선언 |
| `build_aiw_curobo.py`, `register_rh_p12_rn.py` | cuRobo 로봇 모델(좌/우 팔) 생성, RH-P12-RN 그리퍼를 GraspGenX에 등록 |
| `aiw_viz.py` | 한 실행의 점구름, 파지 후보, 로봇을 viser로 보기 |

## Isaac Sim과 Nav2 (시뮬레이션)

| 파일 | 하는 일 |
|---|---|
| `aiw_isaac.py` | 작업 장면에서 캡처하고 계획을 재생 |
| `aiw_sim_ros.py`, `aiw_sim_ros_run.sh`, `aiw_scan_merge.py` | Isaac의 로봇을 실물과 같은 ROS 2 인터페이스로 |
| `aiw_nav2.launch.py` | 시뮬레이션용 Nav2 실행 |
| `aiw_rviz.sh`, `aiw_screenrec.sh` | 이 PC의 RViz, 화면 녹화 |
| `open_scene.py`, `check_scene.py` | 장면 열기, CPU 검사 |

## 맵과 장면 만들기

`make_isaac_map.py`, `make_nav2_map.py`, `build_asset_map.py`, `build_clean_map.py`,
`build_voxel_map.py`, `extract_layout.py`, `cloud_to_mesh.py`, `tiles_to_usd.py`,
`cloud_to_splat.py`, `make_splat_usdz.sh`, `ply_into_nurec.py`, `fetch_asset.py`,
`capture_regions.py`, `render_regions.py`, `compare_render.py`

## 영상

| 파일 | 하는 일 |
|---|---|
| `aiw_fetch_video.py`, `aiw_fetch2_video.py` | 가져오기 한 번(물체 1개 / 2개)의 설명 영상 |
| `aiw_fetch2box_video.py` | 두 물체를 가져와 상자에 넣는 실행의 설명 영상 (다른 자리로 옮겨 재시도한 장면, 상자 단계 포함) |
| `aiw_bag_extract.py` | (로봇) 실행 중 녹화한 bag에서 영상에 필요한 것만 추출 |
| `aiw_explain_video.py` | 제자리 집어 옮기기의 설명 영상 |
| `aiw_nav_record.py`, `aiw_nav_video.py`, `aiw_nav_videos.sh` | 시뮬레이션 Nav2 주행 영상 |

## 점검, 녹화, 그 밖

| 파일 | 하는 일 |
|---|---|
| `aiw_check_pc.sh`, `aiw_check_robot.sh`, `aiw_check_link.sh` | PC, 로봇, 연결 상태 확인 (아무것도 움직이지 않음) |
| `record_aiw_bag.sh`, `record_aiw_bag_v2.sh` | rosbag 녹화 (v2는 머리 오른쪽 영상과 camera_info 추가) |
| `jetson_bundle.sh`, `jetson_check.py` | Jetson 단독 실행용 묶음과 점검 |
| `smolvla_train.sh` | 텔레오퍼레이션 데이터로 SmolVLA 미세조정 (준비 단계) |
