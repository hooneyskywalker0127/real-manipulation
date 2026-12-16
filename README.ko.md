[English](README.md) | 한국어

# real-manipulation

[ROBOTIS AI Worker(FFW-SG2)](https://ai.robotis.com/ai_worker/introduction_ai_worker.html) 실물 로봇이 물체 이름을 받아 물체를 찾아가서 집고, 들고
돌아오는 파이프라인입니다. 로봇 학습 데이터 없이 이미 학습된 모델만 씁니다.

씬 그래프가 어디로 갈지와 카메라에 보이는 것 중 무엇이 그 물체인지를 알려 주고, Nav2가
주행하고, 머리 카메라 한 장에서 C-RADIO가 물체를 찾고, GraspGenX가 파지 후보를 내고,
cuRobo가 팔 경로를 계획합니다. 같은 집기 코드가 Isaac Sim의 디지털 트윈에서도 돕니다.

### ▶ 실물 시연 영상 (YouTube)

[![두 물체를 가져와 책상 위 상자에 넣는 실물 시연 영상 재생](docs/thumb_two_in_box.jpg)](https://youtu.be/jHoo7jML0oQ)

위 이미지를 누르면 YouTube에서 재생됩니다 — https://youtu.be/jHoo7jML0oQ

생수병을 오른손에, 리챔 통을 왼손에 집어 들고 돌아와 책상 위 상자에 하나씩 넣는 장면입니다.
주행부터 끝까지 원격 조종은 없습니다. 실물에서 한 번 실행한 결과이고, 성공률을 잰 것이
아닙니다. 양손에 들고 돌아와 내미는 영상은 https://youtu.be/gk8a6tefPtQ 에 있습니다.

영상 첫 화면의 영어 문장은 설명 자막입니다. 영상의 실행들은 문장이 아니라 물체 이름과 쓸 팔을 적은
명령(`fetch_two.sh "Water Bottle:r" "리챔:l"`)을 직접 넣어 시작했습니다. 문장을 이 명령으로 바꾸는
`tools/sentence_to_cmd.py`는 그 뒤(12/15)에 붙였고, 실물에서는 아직 돌리지 않았습니다.

전체 영상 목록: https://www.youtube.com/playlist?list=PLVqA_-hWVQS8

## 환경

아래 조합에서 돌렸습니다. 계산은 PC에서 하고 로봇과는 ROS 2로 통신합니다. conda 환경
두 개를 씁니다. Isaac Sim 쪽은 Isaac Lab과 버전이 어긋나면 API 수준에서 바로 깨지므로
그대로 맞추시기 바랍니다.

| | `graspgenx` (C-RADIO, GraspGenX, cuRobo) | `env_isaaclab` (Isaac Sim, 시뮬레이션에만 필요) |
|---|---|---|
| Python | 3.11.16 | 3.11.15 |
| PyTorch | 2.8.0+cu128 | 2.7.0+cu128 |
| cuRobo | `nvidia-curobo` (NVlabs/curobo `8e734f3`, editable) | — |
| GraspGenX | NVlabs/GraspGenX `5d459e6` + 로컬 수정 | — |
| Isaac Sim / Isaac Lab | — | 5.1.0 (pip) / 2.3.2 (tag `v2.3.2`, commit `37ddf62`) |

그 밖의 조건입니다.

- ROS 2 Jazzy(시스템 python3), 미들웨어 `rmw_zenoh_cpp`, `ROS_DOMAIN_ID=30`. 로봇의
  컨테이너가 이 설정이라 PC도 같이 맞춥니다.
- GPU는 RTX 5080(16 GB)에서 돌렸습니다.
- 로봇은 ROBOTIS AI Worker FFW-SG2입니다. 스워브 베이스, 7축 팔 두 개와 RH-P12-RN
  그리퍼, 머리 ZED Mini(672x376), 2D 라이다 두 개를 씁니다. 로봇 쪽은 Nav2
  (`nav2_bringup`)와 ROBOTIS `ai_worker` 브링업이 돕니다.

## 이 레포에 포함되지 않은 것

레포 안의 경로는 레포 루트에서 자기 참조하지만, 아래는 크기 또는 소유권 문제로 레포
밖에 있습니다. 스크립트 앞부분의 환경변수로 가리킵니다.

| 환경변수 | 가리킬 대상 | 비고 |
|---|---|---|
| `GGX` | `GraspGenX` 클론 경로 | 체크포인트와 그리퍼 설명이 여기 있습니다 |
| `ISAAC` / `GG` | 각 conda 환경의 `python` | 기본 `~/miniconda3/envs/<환경>/bin/python` |
| `ROBOT_SSH` | 로봇에 들어가는 ssh 명령 | 캡처와 Nav2 명령을 로봇 안에서 실행할 때 씁니다 |

레포에 없는 것과 그 이유입니다.

- **GraspGenX 클론의 로컬 수정.** 파지 후보 규칙(`ARM_SIDE`, `SQUARE_DEG`, `VERT_DEG`,
  `HORIZ_DEG`, `GRASP_Z_FRAC`), 들고 접는 작업(`pick_and_carry`), FFW-SG2 좌우 팔
  프로파일은 `GGX` 클론의 `end2end/` 안에 있습니다. 이 레포만으로는 재현되지 않습니다.
- **현장 자료.** 실험실 지도(`maps/`)와 씬 그래프(`scene_graph_*/`)는 현장과 다른 분의
  작업물이라 올리지 않았습니다. 지도는 Nav2 형식(pgm + yaml), 씬 그래프는 Hydra(Spark
  DSG) JSON입니다.
- **로봇 자산.** `assets/robots/FFW`(ROBOTIS `cyclo_lab`, `ai_worker`의 USD와 URDF)와
  NVIDIA 소품은 각 저장소에서 받습니다. cuRobo 로봇 모델은 `tools/build_aiw_curobo.py`가
  URDF에서 만듭니다.
- **실행 결과와 현장 메모.** `work/`, `logs/`, 접속 정보가 든 메모는 로컬에만 둡니다.

C-RADIO v3-B 가중치는 `~/.cache/torch/hub`에서 읽습니다.

## 구조

```
tools/            실행 스크립트 전부. 용도별 색인은 tools/README.md
  fetch_two.sh        두 물체 가져오기 (양팔)
  put_in_box.sh       든 물체를 상자에 넣기
  put_in_box_sweep.sh 저장된 실행으로 상자까지의 거리별 계획 여부를 다시 계산
  fetch_plan.sh       한 물체 가져오기: 주행, 보정, 집기, 복귀
  fetch_nav.py        로봇 쪽: 씬 그래프 조회, 설 자리 선택, Nav2 주행
  aiw_pick_place.sh   집기 단계: C-RADIO → GraspGenX → cuRobo → 검사 → 실행
  aiw_check_traj.py   팔에 보내기 전 검사
config/
  aiw_nav/            실물 Nav2 설정, 물체별 설정(grasp_spot_<이름>.json), zenoh client 설정
  nav2/               시뮬레이션 Nav2 설정
  zed_depth.yaml      ZED 깊이 켜기
scenes/           Isaac Sim 장면(.usda)
robot_patches/    로봇의 ai_worker 저장소에 적용한 수정 (diff)
robot_side/       로봇 안에만 있던 일회성 스크립트와 설정 (반납 전에 옮겨 온 그대로)
docs/             실행 방식, Nav2 인터페이스, URDF와 토픽 대조, README 그림
```

## 물체 이름으로 가져오기 (tools/fetch_plan.sh)

[![생수병 가져오기](docs/thumb_fetch_bottle.jpg)](https://youtu.be/0eeiLsDzENs)

위는 생수병입니다. 리챔 통은 https://youtu.be/nExbMkrfxDs, 프링글스 통은
https://youtu.be/nYo3qe6RIO0 에 있습니다.

```
물체 이름 ("Water Bottle", 씬 그래프에 적힌 이름)
  → 씬 그래프     물체 이름으로 지도 좌표를 찾습니다 (Hydra DSG, 책상 위 물체 14개)
  → 설 자리       물체 둘레 36방향 중 로봇 몸체가 장애물 칸에 안 닿고 길이 가장 짧은 곳
  → Nav2          그 자리로 주행합니다 (0.2 m/s)
  → 카메라 보정   C-RADIO 영역 중 씬 그래프 위치에 가장 가까운 것을 물체로 보고,
                  그 자리에서 돌고 다가가 물체를 팔 앞 정해진 위치에 둡니다
  → GraspGenX     보이는 점들에서 파지 후보를 내고 규칙으로 거릅니다
  → cuRobo        다가가기, 잡기, 들기, 든 채로 팔 접기를 계획합니다
  → 검사          통과한 계획만 팔에 보냅니다
  → Nav2          들고 처음 자리로 돌아와 팔을 앞으로 내밉니다
```

```bash
bash tools/fetch_plan.sh "Water Bottle"                       # 자리와 경로만 출력, 아무것도 안 움직임
GO=1 bash tools/fetch_plan.sh "Water Bottle"                  # 주행 + 계획만 (팔은 안 움직임)
HOME_POSE="x y yaw" MINPX=1000 GO=1 SEND=1 HORIZ_DEG= SLOW=3 \
  ROBOT_SSH="ssh -p 2222 robotis@localhost" \
  bash tools/fetch_plan.sh "Water Bottle"                     # 실제로 집어서 가져옴
bash tools/fetch_watch.sh <출력 파일>                          # 단계와 실패 줄만 보기
```

`SEND=1`을 주기 전에는 팔이 움직이지 않습니다. 팔은 안전을 위해 계획한 속도의 1/3로
움직이게 했습니다(`SLOW=3`). 비상정지에 손이 닿는 상태에서 실행하십시오. 실행 중에는 이 스크립트들을 수정하지 않습니다(bash가 파일을 읽으면서
실행합니다).

주요 환경변수입니다.

| 변수 | 기본값 | 설명 |
|---|---|---|
| `GO` / `SEND` | `0` / `0` | `GO=1`이어야 주행하고, `SEND=1`이어야 팔이 움직입니다 |
| `SIDE` | `r` | 쓸 팔 (`r` 또는 `l`) |
| `HOME_POSE` | (스크립트 기본값) | 돌아올 자리의 지도 좌표 `x y yaw(도)` |
| `SLOW` | `2` | 팔을 몇 배 천천히 움직일지. 안전을 위해 실물은 `3`으로 돌렸습니다 |
| `STAND` | `auto` | `saved`면 물체 설정 파일에 저장된 자리를 씁니다 |
| `MINPX` | `60` | C-RADIO 영역의 최소 픽셀. 실물은 `1000` |
| `PRESENT` | `1` | 돌아온 뒤 팔을 앞으로 내밉니다 |
| `TRIES` | `5` | 계획이 없거나 검사에서 거부되면 다른 후보 묶음으로 다시 시도하는 횟수. 다 실패하면 다른 설 자리로 옮깁니다 |
| `BOX` | (없음) | `fetch_two.sh`에서 `1`: 돌아온 뒤 내미는 대신 앞의 상자에 넣습니다 |
| `INIT_MIN_SCORE` | `0.75` | 출발할 때 라이다를 지도에 맞춘 점수의 최소값 |

물체별 설정은 `config/aiw_nav/grasp_spot_<이름>.json`에 둡니다.

| 키 | 예 | 뜻 |
|---|---|---|
| `english_query` | `water bottle` | C-RADIO가 찾을 낱말 |
| `horiz_deg` | `45` | 옆에서 잡는 후보만 (수평에서 이 각도 이내) |
| `square_deg` | `10` | 접근과 손가락이 수평이고, 물체가 손가락 사이 가운데 오는 후보만 |
| `grasp_z_frac` | `0.30,0.65` | 손끝이 물체 높이의 이 구간에 오는 후보만 (병의 목이 아니라 몸통) |
| `vert_deg` | `45` | 위에서 내려 잡는 후보만 (낮은 통) |
| `return_via` | `[x, y, yaw]` | 돌아올 때 먼저 거칠 자리 |

### 팔에 보내기 전 검사 (tools/aiw_check_traj.py)

cuRobo가 계획한 관절 경로를 다시 따라가며 아래를 확인하고, 하나라도 걸리면 보내지
않습니다.

- 팔의 어느 점도 장애물 상자에 들어가지 않을 것. 상자는 카메라가 본 책상 판과, Nav2
  지도에서 가져온 책상, 랙, 벽, 로봇 뒤 금지 구역입니다(`tools/aiw_map_boxes.py`).
- 관절이 한계 근처까지 꺾이지 않을 것.
- 잡으러 가는 길에 손이 물체 4 cm 안으로 지나가지 않을 것.
- 들어 올린 뒤 손에 든 물체가 상판 2 cm 안으로 내려오지 않을 것.

접는 경로는 든 물체를 로봇에 붙여서 계획합니다(cuRobo `AttachmentManager`). 그리퍼가
닫으라는 값까지 다 닫히면 빈손으로 보고 들어간 경로를 거꾸로 빠져나옵니다.

## 두 물체 가져오기 (tools/fetch_two.sh)

[![두 물체 가져오기](docs/thumb_two_objects.jpg)](https://youtu.be/gk8a6tefPtQ)

물체마다 팔을 지정해 `fetch_plan.sh`를 이어서 두 번 돌립니다. 첫 물체를 집으면 든 채로
두 번째 물체로 가서 다른 팔로 집고, 양손에 하나씩 들고 돌아와 양팔을 내밉니다.

```bash
HOME_POSE="x y yaw" MINPX=1000 GO=1 SEND=1 HORIZ_DEG= SLOW=3 \
  ROBOT_SSH="ssh -p 2222 robotis@localhost" \
  bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"
```

영상의 실행은 첫 바퀴 명령부터 마지막까지 10분 54초가 걸렸습니다. 첫 물체를 못 집으면
그대로 돌아오고, 두 번째를 못 집으면 첫 물체만 들고 돌아옵니다.

### 문장을 명령으로 (tools/sentence_to_cmd.py)

문장을 받아 위의 실행 명령 한 줄을 출력합니다. 아무것도 실행하지 않습니다. 로컬 LLM은 문장이 말하는 물체를
씬 그래프의 이름 14개 중에서 고르고, 물체를 어디에 두라는 말인지(사람에게 / 상자에 / 그 밖)만 판단합니다.
먼저 나온 물체를 오른팔에 맡기고, 상자 앞 자리는 `BOX_POSE`의 좌표를 씁니다. 모델의 답은 그대로 믿지
않습니다. 씬 그래프에 없는 물체이거나, 물체가 하나나 둘이 아니거나, 가져오기·상자에 넣기가 아닌 일이면 멈춥니다.

```bash
python tools/sentence_to_cmd.py "Bring me the water bottle and the yellow-lidded container, and put them in the box."
# BOX=1 HOME_POSE="-0.32 -2.55 174" bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"
MODEL=kakaocorp/kanana-1.5-2.1b-instruct-2505 python tools/sentence_to_cmd.py "..."   # 다른 모델 (기본: google/gemma-3-4b-it)
python tools/sentence_to_cmd.py --check     # 문장 10개가 정해 둔 명령을 내는지
python tools/sentence_to_cmd.py --heldout   # 아래 표의 문장 20개
```

2026-12-15에 붙였습니다. 12/04~12/08의 실물 실행은 이 변환 없이 명령을 직접 넣은 것이고, 문장부터 실물로
돌린 적은 없습니다. 위 문장에서는 12/08에 넣은 것과 같은 명령이 나옵니다.

프롬프트를 다 고친 뒤 새로 쓴 문장 20개(실행해야 하는 것 12개, 멈춰야 하는 것 8개)를 모델마다 한 번 돌린 결과입니다.
문장은 책상 위 물체를 아는 작성자가 직접 썼고(영어 17개, 한국어 3개), `tools/sentence_to_cmd.py`의 `HELDOUT`에 있습니다.

| 모델 | 맞음 | 틀린 명령 |
|---|---|---|
| Gemma 3 4B (Google) | 20 / 20 | 0 |
| Kanana 1.5 2.1B (카카오) | 18 / 20 | 2 |

Kanana의 2개는 다른 물체를 고른 것 하나와, "서랍장을 열어라"를 가져오기로 읽은 것 하나입니다.

### 가져와서 상자에 넣기 (tools/put_in_box.sh)

[![두 물체를 가져와 상자에 넣기](docs/thumb_two_in_box.jpg)](https://youtu.be/jHoo7jML0oQ)

`BOX=1`을 주면 두 물체를 들고 돌아온 뒤 내미는 대신, 책상 위에 놓인 상자에 하나씩 넣습니다.
`HOME_POSE`는 상자를 바라보고 약 0.8 m 떨어진 자리로 줍니다.

```bash
BOX=1 HOME_POSE="x y yaw" MINPX=1000 GO=1 SEND=1 HORIZ_DEG= SLOW=3 \
  ROBOT_SSH="ssh -p 2222 robotis@localhost" \
  bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"
```

```
상자 앞 도착
  → 카메라     C-RADIO가 'cardboard box'를 찾고, 상자 앞면이 몸 앞 0.62 m에 오게 돌고 다가갑니다
  → cuRobo     상자 네 벽과 그 밑의 책상을 장애물로 두고, 든 물체를 손에 붙인 채 상자 위로 가는 경로
  → 검사       팔이 어느 상자에도 닿지 않고, 든 물체가 벽 위를 지나며, 놓는 곳이 상자 안쪽일 것
  → 실행       상자 위로 이동, 그리퍼 열기, 같은 길로 팔 접기 (팔 하나씩)
```

2026-12-08에 실물에서 한 번 실행했습니다. 물체는 상자 바닥에서 약 0.23 m 위에서 놓아 떨어뜨립니다.

#### 상자까지의 거리와 팔 경로 (tools/put_in_box_sweep.sh)

로봇이 상자에 더 가깝게, 또는 더 멀리 섰다면 경로가 나왔을지를 그 실행에서 저장한 사진과 관절값으로
다시 계산한 결과입니다. 로봇은 쓰지 않고, 조건마다 계획을 한 번씩 했습니다. ○는 경로가 나오고
보내기 전 검사까지 통과한 것, ×는 경로가 없는 것입니다. "자유"는 손 방향을 고정하지 않은 지금 방식,
"고정"은 집었을 때의 손 방향(수직축 회전만)만 시도한 것입니다.

| 왼팔 (위에서 집은 리챔 통), 가까운 벽까지 | 0.51 m | 0.56 m | 0.61 m | 0.66 m | 0.71 m | 0.76 m |
|---|---|---|---|---|---|---|
| 자유 | ○ | ○ | ○ | ○ | × | × |
| 고정 | ○ | ○ | × | × | × | × |

| 오른팔 (옆에서 집은 생수병), 가까운 벽까지 | 0.47 m | 0.52 m | 0.57 m | 0.62 m | 0.67 m | 0.72 m |
|---|---|---|---|---|---|---|
| 자유 | ○ | ○ | ○ | ○ | ○ | × |
| 고정 | ○ | ○ | ○ | ○ | ○ | × |

실제 실행에서 가까운 벽은 왼팔 때 0.61 m, 오른팔 때 0.57 m였습니다. 왼팔은 손 방향을 고정했다면 그
거리에서 경로가 없었습니다.

```bash
MAP_POSE="x y yaw" bash tools/put_in_box_sweep.sh work/aiw/<실행>_2/box "l:work/aiw/<실행>_2" "r:work/aiw/<실행>_1"
```

### 알려진 한계

- 영상마다 실물에서 한 번 실행한 결과입니다. 성공률을 재지 않았습니다.
- Nav2는 목표에서 0.2 m 안팎에 멈춥니다. 물체를 팔 앞에 맞추는 일은 카메라 보정이
  합니다. 로봇은 후진하지 않으므로 처음부터 너무 가깝게 서면 그 거리 그대로 계획합니다.
- 손에 든 물체는 손끝에서 상판까지의 기둥 하나로 봅니다. 다른 팔이 든 물체는 로봇
  모델에 없습니다. 12/08 실행에서 왼팔이 리챔을 집을 때 오른손의 생수병에 닿았습니다(놓치지는
  않았습니다).
- 팔 경로가 나오는지는 설 자리와 카메라에 잡힌 물체 영역에 따라 갈립니다. 한 자리에서
  경로가 안 나오면 물체 둘레의 다른 자리로 옮겨 다시 시도합니다(3곳까지). 미리 계산해서
  되는 자리를 고르지는 않습니다.
- 돌아와서 팔을 내미는 동작은 정해 둔 관절 자세 하나이고 cuRobo 계획이 아닙니다.
- 2D 라이다와 머리 카메라가 못 보는 것(투명한 안전문의 손잡이 등)은 지도에 직접 칠해
  넣어야 합니다.
- 리프트는 -0.23 m 아래로 내리지 않습니다. 그리퍼가 몸체에 닿습니다.

## 제자리에서 집어 옮기기 (tools/aiw_pick_place.sh)

[![프링글스 통을 집어 상자에 넣기](docs/youtube_thumb.jpg)](https://youtu.be/BpTbZfzxGVI)

가져오기의 집기 단계이고, 혼자서도 돕니다. 로봇은 제자리에 서서 머리 카메라 한 장과
물체의 영어 이름으로 물체를 집어 제자리에 놓거나 상자에 넣습니다. 양쪽 끝만 바꿔 Isaac Sim과
실물에서 같은 코드가 돕니다.

```bash
RUN=work/aiw/run1 bash tools/aiw_pick_place.sh              # Isaac Sim에서 캡처하고 재생
SOURCE=real RUN=work/aiw/real1 ROBOT_HOST=<로봇 IP> bash tools/aiw_pick_place.sh
                                                            # 실물: 한 장 캡처 + 계획만
SOURCE=real RUN=work/aiw/real1 ROBOT_HOST=<로봇 IP> POSE=1 SEND=1 SLOW=2 \
  bash tools/aiw_pick_place.sh                              # 실물: 실제로 움직임
```

| 변수 | 기본값 | 설명 |
|---|---|---|
| `RUN` | 필수 | 이번 실행의 결과 폴더. 매번 새 이름을 씁니다 |
| `SOURCE` | `isaac` | `real`이면 ROS 2로 실물 로봇에서 캡처합니다 |
| `QUERY` / `ON` | `bottle` / `table` | 집을 물체를 가리키는 낱말, 그 물체가 놓인 면 |
| `TASK` | `pick_and_place_back` | `pick_and_place_in_bin`은 `BIN`의 통에 놓고, `pick_and_carry`는 들고 접습니다 |
| `BIN` | `purple bin` | 놓을 통(상자)을 가리키는 낱말 |
| `SIDE` | `r` | 쓸 팔 |
| `ROBOT_HOST` / `ROBOT_SSH` | (없음) | 로봇의 zenoh 라우터 주소 / 로봇 안에서 캡처할 때의 ssh 명령 |
| `POSE` | `0` | `1`이면 먼저 시작 자세로 이동합니다 |
| `SEND` / `SLOW` | `0` / `1` | `SEND=1`이어야 팔이 움직입니다. `SLOW=2`면 반 속도 |
| `REUSE_CAP` | `0` | `1`이면 `RUN/capture`의 저장된 한 장으로 계획만 다시 합니다 |
| `BIN_WALLS` / `WALL_PAD` | (없음) / `0.03` | 통의 벽을 장애물로 두기, 벽을 부풀리는 여유(m) |

저장된 캡처로 계획만 다시 돌릴 수 있어서(`REUSE_CAP=1 SEND=0`), 규칙이나 검사를 바꾸면
실물에 올리기 전에 지난 장면들로 먼저 확인합니다.

상자에 넣는 실물 영상에서는 상자 바닥에서 약 26 cm 위에서 놓아 떨어뜨립니다. 내려놓으려면
손과 상자 벽 사이에 플래너가 찾은 것보다 더 큰 여유가 필요합니다.

## Isaac Sim 디지털 트윈과 Nav2

[![Isaac Sim에서 Nav2로 책상까지 가서 병을 통에 넣기](docs/thumb_sim_nav.jpg)](https://youtu.be/OK5_418ku9w)

Isaac Sim의 AI Worker가 실물과 같은 ROS 2 인터페이스(TF, `/scan`, `/odom`, 팔 액션)를
내도록 만들어, Nav2와 집기 코드를 그대로 씁니다. 규격은 `docs/nav2_interface.md`, 설계는
`docs/isaac_nav2_design.md`입니다.

```bash
python tools/check_scene.py                                    # 장면 CPU 검사
python tools/open_scene.py scenes/warehouse_ffw_sg2.usda       # Isaac Sim으로 열기
python tools/make_nav2_map.py                                  # 스캔 점구름에서 Nav2 지도 만들기 (maps/nav2)
ros2 launch tools/aiw_nav2.launch.py map:=maps/nav2/map.yaml   # Nav2 (AMCL + navigation)
RUN=work/aiw/ros_bottle bash tools/aiw_sim_ros_run.sh          # Isaac이 ROS 2 뒤에서 로봇을 대신함
NAV=1 RUN=work/aiw/ros_bottle bash tools/aiw_sim_ros_run.sh    # Nav2로 책상 앞까지 간 뒤 집기
```

시뮬레이션에서는 병과 상자를 각각 제자리에 놓기, 통에 넣기 네 가지를 한 번씩
돌렸습니다. 나머지 세 영상: [상자를 통에](https://youtu.be/0tMtr05Jo60),
[병 제자리에](https://youtu.be/qBE8NtgHh28), [상자 제자리에](https://youtu.be/J8ddGdALAaA).

장면은 Matterport로 스캔한 창고를 Isaac Sim용 맵으로 고친 것입니다
(`tools/make_isaac_map.py`). Gaussian splat 화면과 숨긴 충돌 메시를 쓰는 변형
(`scenes/warehouse_ffw_sg2_splat.usda`)도 있습니다. 원본 스캔과 큰 USD는 레포에 없습니다.

## 실물 로봇에 연결하기

실물에서 도는 두 방식(PC에서 계산하고 통신으로 제어 / 로봇의 Jetson에서 전부 실행)은
`docs/run_modes.md`에 있습니다. 지금까지의 실물 실행은 모두 앞의 방식입니다.

```bash
bash tools/aiw_check_pc.sh                          # PC 준비 확인 (로봇 없이)
ROBOT_HOST=<로봇 IP> bash tools/aiw_check_link.sh   # PC에서 연결, 토픽, 액션, ZED 깊이
```

확인 스크립트는 OK / MISSING으로만 보여 주고 아무것도 움직이지 않습니다.

로봇 쪽에서 알아둘 것입니다.

- PC가 로봇과 다른 망에 있으면 역터널로 붙고, PC의 ROS는 zenoh client 모드여야 토픽이
  보입니다(`config/aiw_nav/zenoh_pc_client.json5`).
- 머리 카메라 원본을 터널로 받으면 느려서, 캡처는 로봇 안에서 찍고 파일만 가져옵니다.
- Nav2는 `nav2_bringup`의 `localization_launch.py`와 `navigation_launch.py`를 직접 띄워야
  `config/aiw_nav/navigation_zed_layer.yaml`이 적용됩니다. 로봇 모양은 직사각형
  footprint(앞 0.22, 뒤 0.40, 좌우 0.30 m)입니다.
- ZED가 `map→odom`을 따로 발행하지 않게 하고 ZED 프레임을 머리에 연결하는 수정이
  `robot_patches/ai_worker/`에 있습니다.
- 주행 전후로 라이다 한 장을 지도에 맞춰 실제 위치를 다시 넣습니다
  (`tools/aiw_grab_scan.py`, `tools/aiw_lidar_match.py`).

## SLAM과 주행, 텔레오퍼레이션

[![두 라이다로 SLAM 지도를 만들고 Nav2로 주행](docs/thumb_slam_nav2.jpg)](https://youtu.be/JKxHHrpnP1w)

실물 로봇으로 SLAM Toolbox 지도를 만들고 그 위에서 Nav2로 주행한 영상입니다.
`bash tools/aiw_rviz.sh map`(또는 `nav`)이 이 PC에서 RViz를 띄웁니다.

LG2 리더 팔로 SG2를 조종하는 텔레오퍼레이션 영상은 https://youtu.be/KS2cN4Fi4do 에
있습니다. 녹화는 ROBOTIS Cyclo Intelligence로 했고, 모은 데이터로 정책을 학습하는
단계는 아직 준비 중입니다(`tools/smolvla_train.sh`).

## 영상 만들기

실행할 때 로봇에서 bag(머리 카메라, TF, 라이다, 경로, 코스트맵, 관절)을 같이 녹화하고,
끝난 뒤 실행 기록과 묶어 설명 영상을 만듭니다. 화면의 숫자는 모두 그 실행의 로그에서
읽습니다. 주행 장면의 위에서 본 그림은 RViz 녹화가 아니라 녹화된 토픽으로 나중에 그린
것입니다.

```bash
python3 tools/aiw_fetch_video.py  RUN_DIR FRONT_VIDEO OUT_DIR TITLE     # 물체 1개
python3 tools/aiw_fetch2_video.py PREFIX  FRONT_VIDEO OUT_DIR TITLE     # 물체 2개 (PREFIX_1, PREFIX_2 두 실행)
python3 tools/aiw_fetch2box_video.py PREFIX FRONT_VIDEO OUT_DIR TITLE   # 물체 2개 + 상자에 넣기 (자리를 옮겨 다시 시도한 실행 포함)
python tools/aiw_explain_video.py RUN_DIR "문장" OUT_DIR TITLE          # 제자리 집어 옮기기
```

## 문서

| 파일 | 내용 |
|---|---|
| `tools/README.md` | 스크립트 색인 (용도별) |
| `docs/run_modes.md` | 실물에서 도는 두 방식과 네트워크 |
| `docs/aiw_restore.md` | 로봇을 다시 받았을 때: 로봇 쪽 넣기(`tools/aiw_robot_setup.sh`), 켜는 순서, 마지막 실행, 알려진 문제 |
| `docs/nav2_interface.md`, `docs/isaac_nav2_design.md` | Nav2 인터페이스와 Isaac 설계 |
| `docs/robot_urdf_topics.md` | URDF와 `/joint_states`, TF, 컨트롤러, 센서 프레임 대조 |

## 참고

- Hydra: https://github.com/MIT-SPARK/Hydra
- Nav2: https://github.com/ros-navigation/navigation2
- C-RADIO: https://github.com/NVlabs/RADIO
- GraspGenX: https://github.com/NVlabs/GraspGenX
- cuRobo: https://github.com/NVlabs/curobo
- Gemma 3: https://huggingface.co/google/gemma-3-4b-it (문장을 명령으로 바꾸는 `tools/sentence_to_cmd.py`)
- AI Worker: https://github.com/ROBOTIS-GIT/ai_worker
