# hospital_sim

Gazebo Sim(Harmonic) 월드와 ROS 2 브리지. 현재는 단계 C-1 카메라 시험용 최소 월드만 있다. 로봇·병원 자산·Nav2는 없다.

## 구성

| 파일 | 내용 |
| --- | --- |
| `worlds/camera_test.sdf` | 바닥, 파란 상자(중심 x=2.0 m, 한 변 0.5 m), 고정 RGB-D 카메라(높이 0.5 m, +x 방향, 640x480, 10Hz, HFOV 1.047) |
| `worlds/camera_test_low.sdf` | 같은 장면, 카메라만 320x240 / 5Hz |
| `config/camera_test_bridge.yaml` | `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, `/clock`을 Gazebo → ROS 2로 전달 |
| `launch/camera_test.launch.py` | `LIBGL_ALWAYS_SOFTWARE=1`, `gz sim -s -r`(기본 GLX, `headless_rendering:=true`면 EGL) + `parameter_bridge` |
| `scripts/check_depth.py` | depth 1장의 encoding·단위와 영상 중심 깊이(기대값 1.75 m = 상자 앞면) 확인 |

## 실행 (서버)

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --packages-select hospital_sim && source install/setup.bash
export DISPLAY=:0   # SSH에서 실행할 때: 서버 데스크톱 세션의 디스플레이로 렌더링
ros2 launch hospital_sim camera_test.launch.py                         # 640x480 / 10Hz
ros2 launch hospital_sim camera_test.launch.py world:=camera_test_low.sdf   # 320x240 / 5Hz
```

서버(G210/nouveau)에서는 다음 두 조합이 `gz sim`을 segfault시킨다(Mesa `driCreateNewScreen3`, 2026-11-18). 그래서 월드는 `render_engine=ogre`(Ogre1, GLX llvmpipe), launch 기본은 `headless_rendering:=false`다.

- `--headless-rendering`(EGL): `EGL_PLATFORM=surfaceless`, `MESA_LOADER_DRIVER_OVERRIDE=llvmpipe`로도 해결되지 않음
- `render_engine=ogre2`: `--headless-rendering` 없이도 OGRE-Next GL3Plus가 EGL 장치를 열다가 죽음

측정 일괄 실행: 저장소 루트에서 `bash scripts/measure_camera_test.sh [camera_test_low.sdf]`. 결과는 `data/runtime/camera_test/`(Git 제외)에 저장된다.

## 확인 포인트

- Gazebo rgbd_camera의 depth는 `32FC1`(float, m)로 브리지된다(2026-11-18 서버 실측).
- 영상 중심 5x5 깊이 중앙값 ≈ 1.75 m. 위쪽(하늘)은 `inf`, 아래쪽은 바닥까지의 거리.
- frame_id는 `camera_link`로 설정했다. 광학 좌표계(`*_optical_frame`)와 TF는 아직 없다. 로봇을 넣을 때 정리한다.

## 공개 자산 소형 병원 (배송 브랜치 기반)

대기실·복도·약국 배치에 AWS 카운터·표지, Fuel 의자·정적 사람 모델을 연결했습니다. 출처·수정·라이선스는 저장소 루트의 `assets/README.md`, 해시는 `config/public_assets.json`에 있습니다.

```bash
# 저장소 루트에서 먼저 자산 준비
python3 ros2_ws/src/hospital_sim/scripts/prepare_assets.py
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-up-to hospital_sim
source install/setup.bash
export DISPLAY=:0
ros2 launch hospital_sim hospital.launch.py
```

대상은 ROS 2 Jazzy + Gazebo Sim 8.15/Harmonic입니다. GUI를 끈 `headless:=true`도 EGL 옵션을 쓰지 않으며, Ogre1/GLX를 사용하므로 로그인된 디스플레이가 필요합니다. `LIBGL_ALWAYS_SOFTWARE=1`은 launch에서 설정합니다. CMake는 준비된 모델을 share 경로에 설치하며 실행은 설치된 경로를 사용합니다. 자산을 준비/변경한 뒤에는 다시 빌드해야 합니다. 카메라 단독 시험은 공개 자산 없이도 빌드·실행할 수 있습니다.

소형 병원의 카메라·LiDAR 동시 렌더링, 사람 검출·재매칭, QR 디코딩과 Nav2 왕복은 서버 미검증입니다. 카메라 단독 시험의 실측을 소형 병원 전체의 성공으로 해석하지 않습니다.

## 로비형 병원 (`hospital_lobby`)

`config/hospital_lobby_layout.yaml`에서 만든 18 × 22 m 월드입니다. 아래 로비(접수대·처방 QR·환자 A), 가운데 폭 5 m 복도(정지 행인 2명), 로비 옆 대기실, 복도 끝 약국으로 구성됩니다. 나머지 공간은 벽으로 막았습니다. 설계는 `docs/superpowers/specs/2026-11-22-hospital-lobby-world-design.md`에 있습니다.

```bash
python3 ros2_ws/src/hospital_sim/scripts/generate_world.py --layout hospital_lobby_layout.yaml   # 레이아웃을 고친 뒤
ros2 launch hospital_sim hospital.launch.py layout:=hospital_lobby_layout.yaml
ros2 launch hospital_bringup delivery_demo.launch.py layout:=hospital_lobby_layout.yaml
```

- `layout`의 기본값은 `hospital_layout.yaml`(`hospital_small`)이며, 기본 실행은 이전과 같습니다. 월드·지도·로봇 시작 위치·AMCL 초기 위치·미션 이동 지점·시나리오가 모두 같은 레이아웃을 따릅니다.
- 접수 구역은 `hospital_small`을 (+0.5, +1.5), 대기실은 (0, +2)만큼 평행 이동한 배치라 QR·외형 등록·관찰 지점의 시야가 같습니다.
- 행인은 `passersby` 키에 두며 환자(`people`)로 취급하지 않습니다. 지도에는 사람을 넣지 않습니다. 행인 모델(`passerby_gray`, `passerby_navy`)은 `prepare_assets.py`가 만듭니다.
- `scripts/sim/`의 실험 도구는 여전히 `hospital_small` 레이아웃을 읽습니다.

## 로봇 선택 (`robot:=`)

기본 로봇은 TurtleBot 4 Standard 치수 모델(`turtlebot4`)이고, `robot:=delivery_bot`으로 저장소 안의 이전 기본 로봇을 고를 수 있습니다(2026-12-06에 기본값을 바꿈). 두 로봇 모두 ROS 토픽 이름(`/cmd_vel`, `/odom`, `/tf`, `/scan`, `/camera/image`, `/camera/depth_image`, `/camera/camera_info`)이 같아서 QR·외형 인식·접근 계획·미션 노드는 바꾸지 않습니다.

```bash
ros2 launch hospital_sim hospital.launch.py                     # turtlebot4 (기본)
ros2 launch hospital_bringup delivery_demo.launch.py layout:=hospital_lobby_layout.yaml
bash scripts/sim/run_delivery_demo.sh robot:=delivery_bot      # 이전 기본 로봇
```

| 항목 | `delivery_bot` | `turtlebot4` (기본) |
| --- | --- | --- |
| 모델 | `models/delivery_bot/model.sdf` | `models/turtlebot4/model.sdf` |
| 몸체 반지름 / Nav2 `robot_radius` | 0.20 / 0.22 m | 0.17 / 0.18 m |
| 바퀴 간격·반지름 | 0.34 / 0.035 m | 0.233 / 0.03575 m (Create 3) |
| 라이다 프레임·높이 | `lidar_link`, 0.25 m, 0.25–8 m | `rplidar_link`, 0.193 m, 0.164–12 m |
| 카메라 광학 프레임 | `camera_optical_frame` | `oakd_rgb_camera_optical_frame` |
| 카메라 위치 | 앞 0.10 m, 높이 1.00 m, 수평 | 뒤 0.06 m, 높이 0.24 m, 위로 0.25 rad |
| RGB-D | 640x480, HFOV 1.047, 10 Hz | 800x600, HFOV 1.047, 10 Hz |
| Gazebo 카메라 토픽 | `/camera/*` | `/oakd/rgb/preview/*` → ROS `/camera/*` |
| 브리지 | `config/hospital_bridge.yaml` | `config/turtlebot4_bridge.yaml` |
| Nav2 덮어쓰기 | 없음 | `hospital_bringup/config/nav2_turtlebot4.yaml` |

- 프로필은 `config/robots.yaml` 한 곳에 있습니다. launch가 여기서 모델·브리지·고정 TF(`base_link` → 라이다/카메라 → 광학 프레임)·Nav2 덮어쓰기 파일·`approach_planner`의 `footprint_radius`를 읽습니다.
- `test/test_robots.py`는 `robots.yaml`의 센서 자세가 `model.sdf`의 센서 `<pose>`·`gz_frame_id`와 같은지, 브리지가 같은 ROS 토픽을 내는지, AMCL 거리 범위가 라이다와 맞는지 확인합니다. `test/test_layout.py`는 로봇마다 처방 QR·약 봉투 QR(모듈당 3 px 이상)과 등록·관찰·2.5 m 재확인 때 사람 전신이 화면 안에 드는지 계산합니다.
- TurtleBot 4 모델은 공식 `turtlebot4_description`(jazzy)의 치수·센서 위치를 옮겼지만 다음은 다릅니다. OAK-D를 위로 0.25 rad 기울였습니다(수평이면 높이 1.0 m QR과 2.5 m 앞 사람의 머리가 화면 밖). 영상은 OAK-D RGB 가운데를 자른 800x600입니다(QR 모듈당 3.5 px. HFOV 1.25·640x480이면 2.4 px로 기준 3 px 미달). 라이다는 360 샘플·10 Hz, 방향은 `base_link`와 같습니다. 타워 상판·메시와 Create 3 노드(도킹·범퍼·HMI)는 없고, `/cmd_vel`은 `Twist`입니다.

### 공식 TurtleBot 4 시뮬레이터 패키지 (선택)

이 저장소의 `robot:=turtlebot4`는 아래 패키지가 **없어도** 동작합니다. 공식 시뮬레이터와 비교하거나 메시를 쓰려면 서버에 설치합니다(서버 설치 여부는 미확인).

```bash
sudo apt update
sudo apt install ros-jazzy-turtlebot4-simulator ros-jazzy-turtlebot4-description
source /opt/ros/jazzy/setup.bash
ros2 pkg list | grep -E 'turtlebot4|irobot_create'        # 설치 확인
ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py   # 공식 예제 월드(이 프로젝트 월드와 별개)
```

공식 시뮬레이터를 이 프로젝트에 그대로 쓰지 않은 이유: 자체 월드·네임스페이스·Create 3 노드를 함께 띄우고 카메라 토픽(`/oakd/rgb/preview/...`)과 프레임 구성이 다르며, CPU 소프트웨어 렌더링 서버에서 부하가 더 큽니다.
