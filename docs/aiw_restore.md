# AI Worker를 다시 받았을 때: 이어서 하기

2026-12-08에 로봇(빌린 ROBOTIS AI Worker FFW-SG2)을 반납하기 전 상태를 적은 문서입니다. 로봇을
다시 받으면 이 문서 하나로 같은 상태까지 올리고, 마지막 실행을 다시 돌릴 수 있습니다.
접속 주소와 비밀번호는 이 문서에 없습니다(공개 레포).

반납 전 정리(2026-12-08 오후)로 로봇은 다음 상태입니다: 공유 폴더(`/workspace`) 비움, `ai_worker` 저장소의
수정 2건 되돌림, 컨테이너의 키보드 텔레옵 패키지 제거. 그래서 다시 받으면 2번의 `APPLY=1`부터 해야 합니다.

## 0. 마지막으로 된 것

| 날짜 | 실행 | 결과 폴더 (`work/aiw/`, 로컬) |
|---|---|---|
| 12/04 | 한 물체 가져오기 (리챔, 생수병) | `fetch_spam_6`, `fetch_bottle_3` |
| 12/07 | 프링글스 가져오기, 두 물체 양손에 들고 오기 | `fetch_two_8_1`, `fetch_two_8_2` |
| 12/08 | 두 물체를 가져와 책상 위 상자에 넣기 | `fetch_box_2_1`, `fetch_box_2_2` (상자 단계 `fetch_box_2_2/box`) |

12/08 실행 명령(상자 앞 약 0.8 m 자리에서 출발, 그 자리가 `HOME_POSE`):

```bash
RUN=$PWD/work/aiw/<새 이름> BOX=1 INIT_MIN_SCORE=0.6 HOME_POSE="-0.32 -2.55 174" \
  MINPX=1000 GO=1 SEND=1 HORIZ_DEG= SLOW=3 ROBOT_SSH="ssh -p 2222 robotis@localhost" \
  bash tools/fetch_two.sh "Water Bottle:r" "리챔:l" > work/aiw/<새 이름>_console.out 2>&1 &
bash tools/fetch_watch.sh work/aiw/<새 이름>_console.out      # 단계와 실패 줄
```

## 1. PC 쪽 (이 레포 밖에 있는 것)

README의 "환경"과 "이 레포에 포함되지 않은 것"이 기준입니다. 12/08 시점에 커밋되지 않은 채로 쓰인
것이 두 군데 있습니다. 이 PC에는 그대로 있고, 사본은 로컬 백업 폴더(아래 6번)에 있습니다.

- `GraspGenX` 클론(`5d459e6`)의 `end2end/` 수정: `e2e_grasp_demo.py`(후보 규칙), `tasks.py`
  (`pick_and_carry`, 든 물체 붙이기), `robots/ffw_sg2_{right,left}_arm.yaml`
- (12/15부터 해당 없음) `find_by_text.py`는 `--near` 수정을 포함해 이 레포의 `tools/find_by_text.py`로 옮겼습니다.

지도(`maps/aiw_261202`)와 씬 그래프(`scene_graph_261202`)는 현장 자료라 레포에 없고 로컬에만
있습니다.

## 2. 로봇 쪽 넣기

컨테이너는 `ai_worker`, 그 안의 `/workspace`가 호스트의 `~/ai_worker/docker/workspace`입니다.

```bash
bash tools/aiw_robot_setup.sh            # 확인만: 로봇의 파일이 레포와 같은지 (아무것도 안 바꿈)
APPLY=1 bash tools/aiw_robot_setup.sh    # 파일 복사 + ai_worker 수정 2건 + 키보드 텔레옵 설치
```

하는 일:

- `/workspace`에 복사: `fetch_nav.py`, `posture.py`, `aiw_grab_scan.py`, `aiw_ros_capture.py`,
  `aiw_bag_extract.py`, `aiw_arm_to.py`, `cam_page.py`, `navigation_zed_layer.yaml`,
  `worker_map_glim_desk_261202/map_glim_desk.{pgm,yaml}`, `scene_graph/dsg_tabletop_inventory.json`
- 로봇의 `~/ai_worker`(커밋 `112660e`) 수정 2건 (`robot_patches/ai_worker/`):
  `common_stereo.yaml`의 ZED `depth_mode` NONE → ULTRA, `camera.launch.py`(ZED가 TF를 따로 내지
  않게 하고 ZED 프레임을 머리에 연결). 원본은 `.orig`로 남깁니다.
- 컨테이너에 `ros-jazzy-teleop-twist-keyboard` 설치

확인 모드는 12/08에 로봇에서 돌려 전부 일치함을 봤습니다. `APPLY=1`은 작성 후 실물에서 돌려 보지
않았습니다. 컨테이너를 새로 만든 로봇이면 Nav2(`ros-jazzy-navigation2`, `nav2-bringup`)가 이미지에
들어 있는지도 확인하십시오(12/08의 컨테이너에는 2026-02-05에 설치돼 있었습니다).

손목 카메라 시리얼(`rs_serial.yaml`)은 로봇마다 다르므로 건드리지 않습니다.

## 3. 켜는 순서

1. 비상정지를 풀고 A 버튼을 누릅니다. 안 누르면 브링업이 `COMM_ERROR`로 뜨고 컨트롤러가 0개입니다.
2. 컨테이너 안에서 (모두 `RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=30`):

```bash
ros2 run rmw_zenoh_cpp rmw_zenohd                                         # 라우터 (7447)
ros2 launch ffw_bringup ffw_sg2_follower_ai.launch.py launch_cameras:=true init_position:=true
ros2 control list_controllers                                            # active 7개여야 함
ros2 launch nav2_bringup localization_launch.py use_sim_time:=false \
  params_file:=/root/ros2_ws/install/ffw_navigation/share/ffw_navigation/config/amcl_localization.yaml \
  map:=/workspace/worker_map_glim_desk_261202/map_glim_desk.yaml
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=false params_file:=/workspace/navigation_zed_layer.yaml
python3 /workspace/posture.py set --fresh --lift -0.23 --head1 0.549      # 주행 자세 (리프트는 -0.23 아래로 안 내림)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.3   # 손으로 옮길 때만
```

3. PC는 zenoh client로 붙습니다(`config/aiw_nav/zenoh_pc_client.json5`; 스크립트가 알아서 씁니다).
   PC가 다른 망이면 로봇의 22번과 7447번을 PC의 2222, 7447로 역터널합니다.
4. 가져오기를 시작하기 전에 키보드 텔레옵은 꺼야 합니다(켜져 있으면 시작 점검에서 멈춥니다).

## 4. 현장이 바뀌었으면 다시 만들어야 하는 것

- **지도**: 책상, 랙, 투명 안전문 앞 띠는 `map_glim_desk.pgm`에 직접 칠한 것입니다. 배치가 바뀌면
  지도부터 다시 만들고 칠합니다. 팔 계획이 쓰는 책상·랙 상자 좌표는 `tools/aiw_map_boxes.py`의
  `RECTS`에 따로 있습니다(같이 고쳐야 함).
- **씬 그래프**: 물체 이름과 지도 좌표(`dsg_tabletop_inventory.json`). 물체를 옮겼으면 좌표가
  틀립니다. 0.2 m쯤 어긋나는 것은 카메라 보정이 잡습니다.
- **물체별 설정**: `config/aiw_nav/grasp_spot_<이름>.json`.
- **상자**: 위치는 저장하지 않습니다. 매번 카메라로 찾습니다(`cardboard box`). `HOME_POSE`만 상자를
  바라보는 자리로 주면 됩니다. 그 자리에서 `tools/aiw_grab_scan.py` + `tools/aiw_lidar_match.py`로
  읽은 자세에서 20 cm 물러난 값을 썼습니다.

## 5. 알고 있는 문제와 다음에 할 일

- **다른 손이 든 물체가 팔 계획에 없습니다.** 12/08에 왼팔이 리챔을 집다가 오른손의 생수병에
  닿았습니다. 반대쪽 손의 물체도 그 손에 붙은 충돌체로 넣어야 합니다(지금은 계획하는 팔의 물체만
  `AttachmentManager`로 붙임).
- **팔 경로가 나오는지가 자리와 사진에 따라 갈립니다.** 12/08에는 두 물체 모두 첫 자리에서 5번 다
  실패하고 옆 자리에서 첫 시도에 됐습니다. 지금은 "안 되면 다른 자리로"(3곳까지)이고, 되는 자리를
  미리 계산해서 고르지는 않습니다. 지도의 책상 상자 여유(`MAP_GROW`, 12 cm)를 8 cm로 줄이는 것은
  한 장면을 풀고 다른 장면을 깨서 되돌렸습니다.
- **투명한 생수병**은 깊이가 흔들려 영역이 책상으로 번질 때가 있습니다(12/08 첫 자리).
- **상자에는 떨어뜨립니다.** 바닥에서 약 0.23 m 위에서 놓습니다. 손을 상자 안으로 내려 놓는
  동작은 없습니다.
- 두 번째 물체를 못 집으면 상자에 넣지 않고 첫 물체를 든 채 돌아오기만 합니다.
- 상자 앞 자리는 지도에 없는 책상 때문에 라이다 맞춤 점수가 0.67~0.87로 낮게 나옵니다
  (`INIT_MIN_SCORE=0.6`으로 돌렸습니다).
- 로봇 컴퓨터 부하가 높습니다(8코어에 10 안팎). Nav2가 목표 응답을 놓쳐 주행이 중단된 적이 있고,
  한 번은 다시 보냅니다.

## 6. 로컬 백업 (레포에 없음)

`~/robot_backup_261208/`: 반납 전 로봇 공유 폴더의 작은 파일 전부(`workspace_small.tgz`), 로봇
`ai_worker` 저장소의 수정 diff, 번들 폴더의 스크립트, 1번의 두 클론 수정본, 반납 전 정리 목록
(`반납_정리_목록.md`). 로봇의 bag 원본(61 GB)은 가져오지 않았습니다. 영상에 쓴 추출 자료는
`work/aiw/<실행>/extract`에 있습니다.
