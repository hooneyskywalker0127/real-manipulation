# 실물에서 돌리는 두 가지 방식

같은 코드(`tools/aiw_pick_place.sh`)를 두 방식으로 쓴다. 로봇 쪽 ROS 통신은 어느 쪽이든 같다.

## 네트워크
- 로봇과 PC가 같은 망에 있으면 `ROBOT_HOST=<로봇 IP>` 로 로봇의 zenoh 라우터(포트 7447)에 바로 붙는다.
- 로봇 Wi-Fi 주소는 DHCP 라서 바뀔 수 있다. mDNS 이름(`<로봇 호스트 이름>.local`)으로 들어가면 안 바뀐다.
- 로봇 내부 유선 `eth0` 는 `192.168.6.2` 고정이고 라이다는 `192.168.6.3`, `192.168.6.4` 다 (로봇 내부망, Wi-Fi 와 무관).
- PC 가 로봇과 다른 망에 있으면, 로봇과 같은 망의 노트북에서 역터널을 연다.
  ```
  ssh -N -R 2222:<로봇 IP>:22 -R 7447:<로봇 IP>:7447 <PC 사용자>@<PC 주소>
  ```
  그러면 PC 에서 로봇 SSH 는 `ssh -p 2222 robotis@localhost`, Zenoh 는 `ROBOT_HOST=localhost`(포트 7447, 역터널 경유)다.
  이때 PC 의 ROS 는 zenoh client 모드로 붙어야 토픽이 보인다 (`config/aiw_nav/zenoh_pc_client.json5`, `ZENOH_SESSION_CONFIG_URI`).
- 이 저장소의 `tools/*.sh` 는 로봇 주소를 직접 갖지 않고 `ROBOT_HOST` 또는 `ROBOT_SSH` 로 받는다.
- 현장의 실제 주소와 접속 메모는 공개 저장소에 올리지 않는다 (로컬 `status.md`).

## 1. PC에서 계산, 통신으로 로봇 제어
Jetson에는 아무것도 설치하지 않는다. 로봇은 평소처럼 bringup 만 한다.

로봇(Orin 컨테이너):
```
ffw_sg2_follower_ai                       # bringup
ros2 run rmw_zenoh_cpp rmw_zenohd         # (이미 zenoh_daemon 컨테이너가 있으면 생략)
ros2 launch ffw_bringup camera_zed.launch.py camera_model:=zedm ros_params_override_path:=<config/zed_depth.yaml 복사본>
```
PC (이 레포):
```
SOURCE=real RUN=work/aiw/real1 ROBOT_HOST=<로봇 IP> bash tools/aiw_pick_place.sh          # 로봇은 안 움직임: 캡처+계획만 출력
SOURCE=real RUN=work/aiw/real1 ROBOT_HOST=<로봇 IP> POSE=1 SEND=1 SLOW=2 bash tools/aiw_pick_place.sh   # 실제로 움직임
```
움직이기 전에 현장 체크리스트(로컬 메모, 레포에는 없음)를 위에서부터 따라간다.

## 2. Jetson 안에서 전부 실행 (로봇 단독)
**2026-11-23 로봇(SG2 Jetson)에서 처음 시험했다.** 설치와 계획(`SEND=0`)까지 됐고, 실행(움직이기)은 안 해 봤다. 결과는 아래 "시험 결과"에 있다. 순서:

1. Jetson 확인 (ai_worker 컨테이너 안): `python tools/jetson_check.py --load`
   — 패키지, GPU, 모델 파일, C-RADIO 로드 시 GPU 메모리를 한 번에 보여 준다.
2. 컨테이너 이미지에는 이미 torch 2.7.0 + CUDA 12.8, Python 3.12 (`/opt/venv`) 가 들어 있다
   (`ai_worker/docker/Dockerfile.arm64` 기반 이미지 `robotis/ros:jazzy-ros-base-torch2.7.0-cuda12.8.0-v3`). torch 는 새로 설치하지 않는다.
3. (미리) `bash tools/jetson_bundle.sh` 로 `~/jetson_bundle` 에 필요한 것을 모아 둔다 (약 7 GB: GraspGenX, find_by_text.py, cuRobo, 이 레포, C-RADIO v3-B, clip 텍스트 인코더). 로봇에는 `rsync -a ~/jetson_bundle/ <user>@<로봇>:~/aiw/` 한 번.
   다른 레포를 로봇에 복사: `GraspGenX`(체크포인트만 1.7 GB), `g1-factory-tidy`(find_by_text.py), cuRobo 소스.
4. 설치 (torch 는 건드리지 않음):
   ```
   pip install -e <GraspGenX> --no-deps
   pip install h5py hydra-core scikit-learn scipy trimesh==4.5.3 yourdfpy==0.0.56 diffusers==0.11.1 timm==1.0.15 \
       huggingface-hub==0.25.2 torch-geometric tensordict open_clip_torch transformers numpy==1.26.4 pyyaml pillow   # 'numpy<2' 는 이미지에 이미 있음
   pip install <curobo>[cu12] --no-build-isolation        # CUDA 커널을 Jetson에서 빌드; TORCH_CUDA_ARCH_LIST=8.7 (Orin)
   ```
   (`sharedarray` 는 코드에서 안 쓰므로 설치 안 함. 위 패키지들의 aarch64 wheel 존재는 확인함.)
5. C-RADIO 가중치는 인터넷 없이 쓰려면 PC 의 `~/.cache/torch/hub/{checkpoints/c-radio_v3-b_half.pth.tar,NVlabs_RADIO_main}` 와
   `~/.cache/huggingface` 의 텍스트 인코더를 같은 경로로 복사한다.
6. 실행 (로봇 안, ROBOT_HOST 없이 = localhost):
   ```
   GG=python GGX=<경로> G1=<경로> SOURCE=real RUN=work/aiw/real1 bash tools/aiw_pick_place.sh
   ```
   `GG`/`GGX`/`G1`/`R` 은 환경변수로 덮어쓸 수 있다 (기본값은 이 PC 의 경로).

확인할 것 (로봇에서): torch 2.7.0 이 GraspGenX 의 `torch<2.7` 표기와 실제로 부딪히는지(코드는 2.7 에서 검증됐다고 적혀 있음),
cuRobo 빌드 성공 여부, 세 단계가 ZED·ros2_control 과 같이 돌 때 32 GB 안에 드는지, 계획 시간.

### 시험 결과 (2026-11-23, 로봇 컨테이너 `ai_worker`)
확인한 것(위 순서와 다르게 해야 했던 것):
- 컨테이너는 `~/aiw` 를 못 본다. 공유 폴더 `~/ai_worker/docker/workspace` = 컨테이너의 `/workspace`. 번들은 `…/workspace/aiw` 에 둔다.
- 메모리는 총 29 GB(CPU·GPU 공유), 브링업이 켜진 채 GPU 여유 약 26 GB. C-RADIO + CLIP 로드 최대 1.74 GiB.
- 별도 가상환경 `/workspace/aiw/venv`: `python3 -m venv` 뒤 `site-packages` 에 `/opt/venv/lib/python3.12/site-packages` 를 적은 `.pth` 를 둔다.
  (`--system-site-packages` 는 `/opt/venv` 의 torch 를 못 봐서 pip 가 torch 2.15 + CUDA 13 을 받으려 했다.) `distutils` 용으로
  `zz_distutils.pth` 한 줄 `import _distutils_hack; _distutils_hack.add_shim()`.
- 모든 pip 에 제약 파일 `-c constraints.txt`: `torch==2.7.0`, `torchvision==0.22.0`, `numpy==1.26.4`, `warp-lang==1.10.1`.
  cuRobo 설치가 numpy 를 2.5.5 로 올려 `yourdfpy` 가 깨졌고(`float(q)` TypeError), `tensordict` 최신은 새 torch 를 요구한다 (`tensordict<0.9`).
- 위 4번 목록에 더 필요했던 것: `einops`, `scene-synthesizer --no-deps`(`triangle` 이 Python 3.12 에서 빌드 안 됨), `python-fcl`, `webdataset`, `matplotlib`,
  `tensorboard`, `PyOpenGL==3.1.5`, `addict`, `yapf==0.40.1`, `tensorboardx`, `pyrender`, `imageio`, `viser`, `tqdm`, `pytest`, 최신 `networkx`(pyrender 의 2.2 핀은 3.12 에서 안 돎), `setuptools`.
- `warp-lang`: 1.19 는 CUDA 13 이라 드라이버 12.8 에서 GPU 를 못 찾고, 1.7.2 는 cuRobo 가 쓰는 `wp.func(module=)` 이 없다. **1.10.1** 이 CUDA 12.8 + 그 기능 + GPU 인식.
- cuRobo: `TORCH_CUDA_ARCH_LIST=8.7 MAX_JOBS=2 pip install -c constraints.txt "./[cu12]" --no-build-isolation` 은 1분 만에 끝난다. CUDA 커널은 첫 계획 실행 때 컴파일된다(몇 분).
- 로봇 노드는 `RMW_IMPLEMENTATION` 없이(= Fast DDS) 돈다. 스크립트는 `RMW=rmw_fastrtps_cpp` 로 실행해야 영상이 받아진다 (`rmw_zenoh_cpp` 기본값은 못 받음).
- GraspGenX 로봇 설정 yaml 이 `/home/sehoon/Documents/GitHub/real-manipulation/...` 절대경로를 가리킨다. 컨테이너 안에 같은 경로의 심볼릭 링크를 만들어 번들을 가리키게 했다.
- 깊이: 기본 `depth_mode: NONE`. 브링업은 `launch_cameras:=false`, 카메라는 `ros2 launch ffw_bringup camera_zed.launch.py camera_model:=zedm ros_params_override_path:=config/zed_depth.yaml` 로 따로. 깊이 29 Hz, `32FC1`, 672x376.
- 계획은 리프트를 지금 값으로 **고정**한다(오른팔 7관절 + 그리퍼만 계획, `build_aiw_curobo.py carve()`). 왼팔·머리·몸체·바퀴는 충돌 구로만 들어간다.

장애물 설정(원본과 우리 방식의 차이):
- 원본 GraspGenX 는 장애물을 env yaml 에 직접 선언한다(`assets[].collision`, `extra_collision` 의 cuboid). 목표 물체는 일부러 뺀다. 카메라 → 장애물 경로는 원본에 없고, 이 저장소의 G1 작업(`observed_scene`, `--depth-world`)이 넣은 것이다.
- `observed_scene` 으로 실물 장면 전체(219,156점)를 넣으면 모든 계획이 실패했다. 통 주변 0.4 m, 0.6 m 안만 남기면 성공, 0.8 m(점 11개 추가)에서 다시 실패 —
  떠 있는 노이즈 점 몇 개가 각각 2 cm 칸 장애물이 되어 막는 것으로 보이지만 확정은 아니다. cuRobo 공식 예제는 깊이를 쓰기 전에 `FilterDepth`(flying pixel 제거)를 거치고 범위를 제한한다.
- 시작 자세는 문제가 아니었다(팔 충돌 구와 장면 사이 최소 24 cm).
- 원본 방식으로는 계획이 나왔다. `tools/aiw_obstacles.py <capture_dir> <env.yaml>` 이 통 밑의 상자 더미를 직육면체 하나로 `extra_collision` 에 쓴다(`aiw_pick_place.sh` 에는 아직 연결 안 함). 수동 실행:
  ```
  cd $GGX && $GG end2end/e2e_grasp_demo.py --robot_config end2end/robots/ffw_sg2_right_arm.yaml --env_config <env.yaml> \
    --mesh_file <run>/object_seen.obj --start-joints <run>/capture/joints.json --task pick_and_place_back --playback_mode kinematic \
    --no-viser --num_grasps 200 --topk 80 --grasp_threshold 0.7 --planner graspmoe --hold_after_close_frames 150 --seed 0 \
    --rank_grasps_by_confidence --export-grasps grasps.json --export-trajectory trajectory.json      # --capture_dir 없이
  ```
  (프링글스 통, 앞 0.50 m, 높이 1.09 m: 후보 28번째에서 경로 성공, 1330 프레임.) 이 경로는 **실행해 보지 않았다.** 상자 더미 직육면체 밖의 것(사람, 다른 물건)은 장애물에 없다.

## 3. 실물에서 Nav2 로 책상 앞까지 간 뒤 pick-place (PC 방식 기준)
**아직 로봇에서 시험하지 못했다.** Isaac 에서는 같은 순서가 돌아간다 (`tools/aiw_sim_ros_run.sh` 의 `NAV=1`, 도착 오차 0.2 cm, 이어서 pick-place 성공).

로봇(Orin 컨테이너): 위 1번의 bringup 에 더해
```
ros2 launch ffw_navigation navigation.launch.py map:=<실제 공간 맵 yaml> params_file:=<이 레포>/config/nav2/navigation_real.yaml    # 저장된 맵 + AMCL, 라이다 /scan 은 bringup 이 낸다
```
PC (이 레포):
```
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=30 ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/<로봇 IP>:7447"]'
python3 tools/aiw_nav_goal.py --map-goal GX GY GYAW --send     # 맵 위 작업 위치로 (--send 를 빼면 보내지 않고 출력만)
SOURCE=real RUN=work/aiw/real1 ROBOT_HOST=<로봇 IP> POSE=1 SEND=1 SLOW=2 bash tools/aiw_pick_place.sh
```
로봇이 움직이므로 현장 체크리스트(로컬 메모)를 먼저 따라간다.

Isaac 과 다른 점 (실물에서 새로 해야 할 것):
- **맵**: `maps/nav2/map.yaml` 은 웨어하우스 점군으로 만든 것이라 실제 공간에는 안 맞는다. 실제 공간은 `ffw_navigation navigation.launch.py use_slam:=true` 로 한 바퀴 돌며 만들어 저장한다 (영상의 "맵을 어떻게 만들었나"는 점군 방식이었다).
- **위치 추정**: 영상은 맵+정확한 오도메트리였다. 실물은 AMCL 이 위치를 정하므로 시작 때 초기 자세(`/initialpose`)를 줘야 하고, 책상 근처 오차는 pick-place 의 닿는 범위(몇 cm)보다 클 수 있다 → 도착 뒤 `aiw_nav_goal.py` 의 재확인(3 s 뒤 오차 읽고 다시 보내기)과 pick-place 의 재캡처가 맞춰 준다. 첫 시험에서 오차를 재야 한다.
- **허용 오차**: Isaac 용 `config/nav2/navigation.yaml` 은 xy 0.02 m, yaw 0.03 rad 이고 AMCL `tf_broadcast: false` 다. 실물용 `config/nav2/navigation_real.yaml` 은 ROBOTIS 파일에서 xy 0.25 → 0.05 m 만 바꿨고 AMCL 은 그대로 켠다. 목표에 안 닿고 맴돌면 키운다.
- **라이다**: Isaac 은 기본 패턴의 ±1° 점을 썼다. 실물은 LakiBeam 1 두 개가 `/scan_left`, `/scan_right` 를 내고 `dual_laser_merger` 가 `/scan` 으로 합친다 (`docs/nav2_interface.md`).
- **속도**: 처음엔 `desired_linear_vel` 을 낮춘다 (0.5 → 0.2 m/s).
