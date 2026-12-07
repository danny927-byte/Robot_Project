# 8. 구현 기록

인계서([07](07-claude-code-handoff.md)) 단계별 결과. 합성 테스트 통과를 실제 시뮬레이션 성공으로 표현하지 않는다.

## 단계 A: 실행 전 점검 — 2026-11-05

| 항목 | 확인 결과 |
| --- | --- |
| Git | `main...origin/main`, origin `github.com/danny927-byte/Robot_Project`. 커밋 1개(`7567509`). 미커밋: README 1줄 수정, AGENTS.md·docs/05·06·07 신규 (Codex 작업분, 덮어쓰지 않음) |
| 비밀값 | `config/ssh_config.local` 존재, `.gitignore`의 `config/*.local`로 제외 확인 |
| 실행 환경 | Mac에 연결된 Cowork Linux VM (Ubuntu 22.04.5, aarch64, Python 3.10.12, OpenCV 5.0.0, NumPy 2.2.6, PyYAML 6.0.3). **로봇 서버가 아님** |
| `check_local.sh` | VM에서 실행: git·ssh·python3 OK, VS Code CLI 없음. macOS 자체에서의 실행 결과는 아님 |
| `check_linux_server.sh` | 미실행. 서버 주소·OS·GPU 미확인 |
| ROS 2 / Gazebo / Nav2 | 없음. 단계 C 이후 미실행 |

**서버 확인 결과 (2026-11-17 추가, 사용자 확인)**

| 항목 | 확인 결과 |
| --- | --- |
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy. 터미널마다 `source /opt/ros/jazzy/setup.bash` 필요 |
| Gazebo | Gazebo Sim 8.15 (Harmonic) |
| GPU | GeForce G210, nouveau 드라이버. 하드웨어 가속 불가 |
| 렌더링 | `LIBGL_ALWAYS_SOFTWARE=1`일 때만 Gazebo 화면과 카메라 센서 동작 |
| 미실행 | `check_linux_server.sh` 출력 미기록, `patient_perception` `colcon build`/`colcon test` 미실행, Nav2·TurtleBot3 패키지 설치 여부 미확인 |

## 단계 B: ROS 독립 OpenCV 처리 — 2026-11-05

**변경 파일**

- `ros2_ws/src/patient_perception/` 신규: `core/config.py`, `core/appearance.py`, `core/matching.py`, `config/appearance_features.yaml`, `test/test_appearance_core.py`, `package.xml`, `setup.py`, `setup.cfg`, `README.md`
- `ros2_ws/src/README.md` 상태 갱신

**직접 구현 / 가져온 것**: 전부 이 저장소에서 새로 작성. 외부·수업 코드는 복사하지 않음. OpenCV 함수(`cvtColor`, `inRange`, `morphologyEx`, `calcHist`, `compareHist`)를 사용.

**구현 내용**: 상·하의 ROI(사람 박스 비율), 유채색 hue×sat + 무채색 밝기 히스토그램, 빨강 wrap-around(반 bin 회전), bbox 클리핑과 부분 관측 무효 처리, 선택적 가림 마스크, 공통 유효 부위만의 가중 점수(`1 − Bhattacharyya`, 0~1), MATCH/HOLD 판정(임계값·마진·비교 불가 후보), 특징 설정 지문 version, JSON 저장(`schema_version` 1, 원자적 쓰기).

**실행 명령과 결과**

```text
cd ros2_ws/src/patient_perception && python3 -m unittest discover -s test -v
OpenCV 5.0.0 / NumPy 2.2.6  : Ran 23 tests — OK
OpenCV 4.10.0 / NumPy 1.26.4 (저장소 밖 임시 venv): Ran 23 tests — OK
```

- 검증 항목: 파랑/빨강/흑백, 빨강 hue 2 vs 177, 빈·뒤집힌·NaN bbox, 영상 밖 bbox, 하체 화면 밖, 가림 마스크, 공통 부위 없음, 동점 후보, 후보 없음, 임계값 미달, 비교 불가 후보 보류, 설정 version 불일치, 저장·재로드, 미지원 schema.
- 변이 검사: hue 회전 제거 시 wrap-around 테스트 실패, 마진 규칙 제거 시 동점 테스트 2개 실패 → 테스트가 회귀를 잡는 것 확인.
- 계획서 장면(파랑/검정, 빨강/검정, 파랑/밝은 하의, 대상 파랑/검정)의 합성 점수: 상의만 → 동점으로 HOLD, 상의+하의 → 0.996 / 0.596 / 0.399로 MATCH. **합성 색상 사각형 결과이며 실제 인물 성능이 아님.**
- `package.xml` XML 파싱, `setup.py --name` 확인. `colcon build`는 미실행.

**미실행·미확인**

- 실제 사람 영상(다른 프레임·각도·조명)에서의 재탐색 정확도. Gazebo 인물 영상 확보 후 추가.
- ROS 어댑터(cv_bridge, Image/CameraInfo 구독, 디버그 토픽), YOLO 연동, 다중 프레임 일관성(예: 5프레임 중 3회).
- 서버의 Python·OpenCV·cv_bridge 조합에서의 import·colcon 빌드.
- 개발 초기값(ROI 비율, S/V 임계, bins, `min_score` 0.6, `min_margin` 0.1)의 튜닝.

## 사람 탐지 모델 선택 (계획)

설치·실행·성능 측정 전의 선택안이다. 가중치는 `weights/`(Git 제외)에 두고 출처 URL·버전을 이 문서에 기록한다.

| 순위 | 모델 | 이유 | 주의 |
| --- | --- | --- | --- |
| 기본 | Ultralytics **YOLO26n** (COCO 사전학습, person 클래스만) | 2026-01 공개, nano의 CPU 추론 속도를 강조, NMS 없는 end-to-end 출력. 추가 학습 없이 사용 | AGPL-3.0. 수업 과제는 문제없으나 공개 배포 시 소스 공개 의무 확인 |
| 대체 | Ultralytics **YOLO11n** | 자료·예제가 많고 ROS 연동 사례가 많음. YOLO26n이 서버 환경에서 문제를 일으키면 즉시 교체 | 동일 라이선스 |
| 선택 | **YOLO26n-pose** | 어깨·골반 관절점으로 상·하의 ROI를 정확히 분할(앉은 자세 대응) | 박스 비율 분할로 부족할 때만 도입 |
| 비교 후보 | Roboflow **RF-DETR Nano** | Apache-2.0, 플러그인·인식 성능 비교 실험(E5)의 대조군 | 공개 지연값은 GPU(T4) 기준. CPU 속도 미확인, 파라미터 30M으로 YOLO-n보다 무거움 |

- CPU 서버라면 PyTorch 그대로보다 ONNX(또는 OpenVINO) 내보내기 후 OpenCV DNN / ONNX Runtime 추론 속도를 함께 측정한다.
- Roboflow는 모델보다 **데이터 도구**로 쓴다: 사전학습 모델이 Gazebo 인물을 놓칠 때만 시뮬레이션 캡처를 라벨링·관리(교수님 팁의 "캡처 영상 학습")하고, 학습·검증·시험을 장면 단위로 분리한다. Roboflow Universe의 실사 데이터셋은 Gazebo 렌더링과 분포가 달라 기본 범위에 넣지 않는다.
- 측정 항목: person 검출률(거리·각도별), CPU 추론 지연 p50/p95, 전체 파이프라인과 함께 실행할 때의 real-time factor.

출처: [YOLO26 공개](https://www.ultralytics.com/blog/ultralytics-yolo26-the-new-standard-for-edge-first-vision-ai), [Ultralytics 라이선스](https://ultralytics.com/license), [RF-DETR](https://github.com/roboflow/rf-detr)

## 단계 C-1: 고정 RGB-D 카메라 시험 월드 — 2026-11-17

**상태: 서버에서 빌드·실행·측정 완료 (2026-11-18).** 아래 「서버 실측」 참고. 코드 작성(2026-11-17)은 Claude Code 클라우드 컨테이너(Ubuntu 24.04, 4 vCPU)에서 했고, 컨테이너에는 ROS 2·Gazebo가 없다. `packages.ros.org` 설치를 시도했으나 네트워크 정책(HTTPS 전용 프록시, 해당 호스트는 평문 HTTP)으로 실패했다. 컨테이너에서 측정해도 서버(G210/nouveau, 소프트웨어 렌더링)의 수치가 아니므로 측정은 서버에서 한다.

**변경 파일**

- `ros2_ws/src/hospital_sim/` 신규 (ament_cmake): `worlds/camera_test.sdf`, `worlds/camera_test_low.sdf`, `config/camera_test_bridge.yaml`, `launch/camera_test.launch.py`, `scripts/check_depth.py`, `README.md`, `package.xml`, `CMakeLists.txt`
- `scripts/measure_camera_test.sh` 신규: launch → 세 토픽 `ros2 topic hz`(기본 35초) + `/world/camera_test/stats`의 RTF + `top`의 gz CPU% + `check_depth.py`를 한 번에 실행하고 `data/runtime/camera_test/`에 저장
- `ros2_ws/src/README.md` 상태 갱신

**장면과 기대값**

- 카메라 (0, 0, 0.5) +x 방향, HFOV 1.047, near 0.1 / far 10 m. 상자 중심 (2.0, 0, 0.5), 한 변 0.5 m → 앞면 x = 1.75 m.
- 영상 중심 depth 기대값 1.75 m. 640x480에서 fx ≈ 554.4이므로 상자 앞면은 중심 ±79 px 영역.
- depth encoding은 `32FC1`(m)로 예상했고, 서버 실측으로 확인했다.

**실행한 검증 (정적 검사만)**

```text
package.xml, worlds/*.sdf  XML 파싱 OK
camera_test_bridge.yaml   YAML 파싱 OK (4개 토픽)
launch/*.py, check_depth.py  py_compile OK
measure_camera_test.sh    bash -n OK
```

**서버 실측 (2026-11-18)**

환경: `zaeyonglee-X299-DESIGNARE-EX`(32 CPU), Ubuntu 24.04.4, ROS 2 Jazzy, Gazebo Sim 8.15.0, 렌더러 llvmpipe(LLVM 20.1.2, Mesa 25.2.8), `LIBGL_ALWAYS_SOFTWARE=1`, `DISPLAY=:0`(로그인된 데스크톱 세션).

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --packages-select hospital_sim && cd ..   # 성공 (1 package finished)
DISPLAY=:0 bash scripts/measure_camera_test.sh
DISPLAY=:0 bash scripts/measure_camera_test.sh camera_test_low.sdf
```

원자료: `data/runtime/camera_test/20261118-020008-camera_test/`, `data/runtime/camera_test/20261118-020116-camera_test_low/` (Git 제외)

| 항목 | 640x480 / 10Hz | 320x240 / 5Hz |
| --- | --- | --- |
| `colcon build` | 성공 | — |
| `/camera/image` Hz (35초) | 9.63 (min 0.088 s, max 0.306 s, n=314) | 5.00 (max 0.204 s) |
| `/camera/depth_image` Hz | 9.69 (min 0.087 s, max 0.302 s, n=318) | 5.00 (max 0.204 s) |
| `/camera/camera_info` Hz | 9.99 (max 0.101 s) | 5.00 (max 0.201 s) |
| depth encoding / 단위 | `32FC1` / m, frame_id `camera_link` | `32FC1` / m |
| 중심 5x5 depth (기대 1.75 m) | 1.7500 m → OK | 1.7500 m → OK |
| `gz sim` 서버 CPU% (top 평균, 100% = 1코어) | 약 147% | 약 64% |
| real-time factor (35 샘플) | 평균 1.000 (0.999–1.001) | 평균 1.000 (0.996–1.001) |

- 640x480에서도 RTF 1.0과 약 10 Hz를 유지했다. 320x240 월드는 지금은 필요 없다.
- 640x480의 image/depth가 ROS 쪽에서 9.6–9.7 Hz이고 간헐적으로 0.3 s 간격이 생긴다. 같은 월드에서 `gz topic -f -t /camera/image`(Gazebo 쪽)는 9.92–10.05 Hz였고 camera_info는 9.99 Hz이므로, 렌더링보다는 Python `ros2 topic hz` 3개가 1.2 MB 영상을 동시에 받는 쪽의 지연으로 추정한다. 확정하지 않았다.
- top의 짧은 `ruby`/`gz-transport-to` 항목(샘플 1개)은 RTF 측정용 `gz topic` 호출이다. 표의 CPU는 35초 내내 잡힌 `gz sim` 서버 프로세스 값이다.
- 깊이: 위쪽(하늘) `inf`, 아래쪽 바닥 약 1.16 m, 유한 화소 152586/307200(640x480).

**실측 중 발견·수정한 문제**

1. `measure_camera_test.sh`의 `set -u`가 colcon `install/setup.bash`의 미정의 변수(`COLCON_TRACE`)에서 바로 종료 → source 동안 `set +u`.
2. `--headless-rendering`(EGL)에서 `gz sim`이 Mesa `driCreateNewScreen3`에서 segfault. `EGL_PLATFORM=surfaceless`, `MESA_LOADER_DRIVER_OVERRIDE=llvmpipe`, `GALLIUM_DRIVER=llvmpipe`로도 동일.
3. `--headless-rendering` 없이 `DISPLAY=:0`이어도 `render_engine=ogre2`는 OGRE-Next GL3Plus 플러그인 설치 중 EGL 장치를 열다 같은 위치에서 segfault(`libEGL warning: Not allowed to force software rendering when API explicitly selects a hardware device`). → 두 월드의 Sensors 플러그인을 `render_engine=ogre`(Ogre1, GLX)로 변경. 이 조합에서 RGB(`RGB_INT8`)·depth(`R_FLOAT32`) 모두 렌더링됨.
4. gz가 죽으면 RTF 루프의 `gz topic -e -n 1`이 무한 대기 → `timeout 5` 추가, 기동 후 gz 프로세스가 없으면 즉시 종료하도록 수정.
5. launch의 `headless_rendering` 기본값을 `false`로, 측정 스크립트도 `HEADLESS_RENDERING=false`(기본)를 넘기도록 변경.

**남은 제약·미확인**

- 센서 렌더링에 디스플레이 세션(`DISPLAY=:0`)이 필요하다. 데스크톱에 로그인되어 있지 않거나 SSH만 있는 상태에서는 아직 방법이 없다(Xvfb 등은 미시험).
- Ogre1은 Gazebo Harmonic에서 기능이 제한된다(PBR 재질, 일부 센서). 병원 자산·사람 모델을 넣을 때 외형이 의복 특징 추출에 충분한지 확인해야 한다.
- SDF 경고: `<gz_frame_id>`가 sensor 하위 요소로 정의되지 않았다는 경고가 나오지만 frame_id는 `camera_link`로 나왔다.
- 광학 좌표계·TF는 아직 없다(로봇을 넣을 때 정리).

## 단계 D: ROS 독립 배송·접근·탐지 core — 2026-11-17

**환경**: Claude Code 클라우드 컨테이너(Ubuntu 24.04, Python 3.13.18, 저장소 밖 venv에 opencv-python-headless 5.0.0, NumPy 2.5.5, PyYAML 6.0.3). Mac 대신 ROS 없이 검증하는 용도. 서버의 Python 3.12·apt OpenCV 조합과 다르다.

**변경 파일**

- `delivery_mission/delivery_mission/core/`: `payloads.py`(처방·봉투 QR JSON, `simulation_only` 필수, ID 형식·수량 검사), `qr.py`(OpenCV QRCodeEncoder/Detector, pyzbar 불필요), `store.py`(SQLite: `delivery_id`로 처방·봉투·참조 외형 경로·특징 version 연결, 상태 이벤트 로그, 진행 중·완료 처방의 중복 등록 거부), `pharmacy.py`(준비 시간 타이머, 봉투 QR의 package/prescription 대조 후 적재), `mission.py`(상태 머신. 명령을 반환하고 결과를 이벤트로 받음)
- `target_navigation/target_navigation/core/`: `depth.py`(32FC1/16UC1 → m, 몸통 창의 유효 depth 30% 분위수, 광학 좌표 역투영, RGB·depth 시각 차·관측 신선도), `approach.py`(occupancy grid에서 반경 1 m 정차 후보, footprint 원판·선시 검사, 로봇 쪽 우선, 사람을 향한 yaw)
- `patient_perception/patient_perception/core/detector.py`: letterbox/역변환, YOLOv8·11 출력(NMS)과 end-to-end(YOLO26) 출력 해석, OpenCV DNN 기반 ONNX 탐지기 클래스
- 테스트: `delivery_mission/test/test_delivery_core.py`(20), `test_node_wiring.py`(1), `target_navigation/test/test_target_core.py`(12), `patient_perception/test/test_detector.py`(5)

**직접 구현 / 가져온 것**: 전부 이 저장소에서 새로 작성. OpenCV(`QRCodeEncoder`, `QRCodeDetector`, `dnn.NMSBoxes`, `dnn.readNetFromONNX`), SQLite, NumPy를 사용.

**상태 머신 규칙**: 이동 목표는 하나만 활성(새 목표 전 취소, 태그가 다른 결과는 무시). MATCH라도 위치가 무효면 접근하지 않고 재관찰. HOLD는 같은 지점에서 1회 더 관찰 후 다음 관찰 지점, 전 지점·라운드 소진 시 `target_not_found`로 실패. 봉투 불일치는 재시도 없이 실패. 준비 timeout·약국 거절·취소 시 준비 취소와 귀환. 도착 후 재매칭(verify)을 통과해야 가상 인계.

**실행 명령과 결과**

```text
cd ros2_ws/src/<pkg> && python3 -m unittest discover -s test
patient_perception  Ran 28 tests — OK   (기존 23 + detector 5)
delivery_mission    Ran 21 tests — OK
target_navigation   Ran 12 tests — OK
```

- 변이 검사(규칙을 지운 뒤 테스트 실패 확인): 오래된 이동 결과 무시, 위치 없는 MATCH 접근 금지, 봉투 불일치 재시도 금지, 처방 중복 허용, 선시 검사 제거, 몸통 창 대신 박스 전체 평균 depth → 6개 모두 테스트 실패로 검출. 선시 검사는 처음에 검출되지 않아 테스트를 보강함.
- 개발 중 발견해 고친 결함: costmap에서는 사람 자체가 장애물이라 사람 중심에서 시작하는 선시 검사가 모든 후보를 막음 → `person_clearance`(기본 0.5 m) 안쪽은 선시 검사에서 제외, 테스트 추가.
- **모두 합성 데이터 결과**: QR은 생성 영상·합성 프레임 디코딩, depth·costmap은 합성 배열. Gazebo 렌더링 영상의 QR 디코딩, 실제 YOLO 가중치 출력 형식은 확인하지 않았다.

## 단계 E: 월드·ROS 노드·launch·Nav2 연결 — 2026-11-17

**상태: 작성·정적 검사만. `colcon build`, Gazebo, Nav2, 노드 실행 모두 미실행.** 이 환경에 ROS 2가 없다(`packages.ros.org`는 이 세션 프록시에서 HTTPS 인증서 문제로 설치 불가).

**변경 파일**

- `delivery_interfaces/` 신규: msg 2개, srv 9개 (위 `ros2_ws/src/README.md` 표)
- `hospital_sim/`: `config/hospital_layout.yaml`(배치 단일 원본), `scripts/generate_world.py` → `worlds/hospital_small.sdf`, `maps/hospital_small.{pgm,yaml}`, `models/qr_{prescription,bag}/`(QR 텍스처), `models/delivery_bot/model.sdf`(차동구동, gpu_lidar 360°, RGB-D 640x480 10Hz 높이 1 m), `config/hospital_bridge.yaml`, `launch/hospital.launch.py`, `scripts/scenario_node.py`, `test/test_layout.py`(5)
- `delivery_mission/`: `qr_scanner_node.py`, `pharmacy_node.py`, `mission_node.py`
- `patient_perception/patient_perception/appearance_node.py`, `target_navigation/target_navigation/approach_planner_node.py`
- `hospital_bringup/` 신규: `config/nav2_dwb.yaml`, `launch/nav2.launch.py`, `launch/delivery_demo.launch.py`

**설계 결정**

- 로봇: TurtleBot3 패키지 대신 저장소 안의 최소 `delivery_bot`. 서버에 turtlebot3 설치 여부가 미확인이라 의존을 줄였다. 계획서의 Waffle Pi 기반안은 서버 확인 후 교체 검토.
- 사람: 상자·구로 만든 정지 마네킹(상의/하의 색). **YOLO가 이 마네킹을 사람으로 검출하는지 미확인**이며 가장 큰 위험. 안 되면 Gazebo Fuel의 사람 모델이나 Actor로 바꾼다.
- 시나리오: 접수 지점(로봇 home)에서 patient_a를 등록하면, 로봇이 약국으로 떠날 때 `scenario_node`가 Gazebo `set_pose`로 patient_a를 대기실 자리로 옮긴다(환자가 이동했다고 가정). 인지·미션 노드는 이 이름·좌표를 받지 않는다.
- 대기실 배치: B(빨강/검정), C(파랑/밝은 하의), A(파랑/검정). 관찰 지점 obs_1에서는 B·C만 보이므로 상의만 같은 C를 고르지 않아야 한다(합성 점수 기준 상의+하의 0.399 < `min_score` 0.6 → HOLD 예상, 실측 아님).
- Nav2: 필요한 노드만 직접 실행(map_server, amcl, planner/controller/behavior/bt_navigator), DWB. MPPI 비교용 설정은 아직 없음.
- 지도: 사람 없이 벽·가구만 그린 정적 지도(배치에서 생성). 사람은 라이다로 costmap에 들어간다.
- 시야 계산: 카메라 1 m 높이·VFOV 46.8°에서 키 1.7 m 마네킹 전신은 2.4 m 이상 떨어져야 보인다 → 접수 거리를 3.0 m로 조정(처음 1.8 m 배치는 하체가 잘려 하의 특징이 무효가 됨).

**실행한 검증**

```text
hospital_sim/test/test_layout.py  Ran 5 tests — OK
  - 커밋된 월드·지도가 배치에서 다시 생성한 결과와 동일
  - 모든 이름 있는 위치가 로봇 반경 0.22 m로 주행 가능하고 home에서 연결됨(BFS)
  - 접수 지점에서 patient_a 전신이 화각 안, 처방 QR이 모듈당 ≥3 px
  - 모든 대기 좌석이 어떤 관찰 지점의 화각 안에 들어옴
  - QR 텍스처 PNG가 디코딩되어 payload와 일치
test_node_wiring.py: 상태 머신 명령 11종 ↔ mission_node `_do_*` 처리기 일치 (AST)
py_compile 전체, pyflakes(의도적 import 1건 외 경고 없음), package.xml·SDF XML 파싱, YAML 파싱 OK
```

**미실행·미확인 (서버에서 확인 필요)**

| 항목 | 상태 |
| --- | --- |
| `colcon build` (rosidl 생성 포함), `colcon test` | 미실행 |
| Gazebo에서 월드·로봇 로드, QR 판 텍스처 방향(좌우 반전 시 디코딩 실패 가능) | 미실행 |
| 마네킹에 대한 YOLO person 검출, YOLO26n/YOLO11n ONNX 내보내기와 출력 형식 | 미확인 |
| 렌더링 영상에서 처방·봉투 QR 디코딩 | 미확인 |
| cv_bridge와 NumPy 버전 호환 | 미확인 |
| AMCL 초기 위치·지도 정합, Nav2 파라미터(Jazzy 키 이름 포함) | 미실행 |
| depth 단위(32FC1 예상)·RGB/depth 시각 차, optical frame TF 방향 | 미확인 |
| 소프트웨어 렌더링에서 카메라+라이다 동시 실행 시 Hz·RTF | 미측정 (C-1 측정 먼저) |
| 전체 시나리오 1회 성공, 실패 경로 시연 | 미실행 |

## 다음 단계

1. 서버에서 단계 C-1 측정(`scripts/measure_camera_test.sh`) → 카메라 해상도·주기 확정.
2. 서버에서 `colcon build --symlink-install`, 오류 수정. `colcon test`로 core 테스트 재실행.
3. YOLO26n(실패 시 YOLO11n) ONNX 내보내기 → `weights/`, 출처·버전 기록. `hospital.launch.py`만 띄워 `/perception/debug_image`로 마네킹 검출 확인. 안 되면 사람 모델 교체.
4. ~~`nav2.launch.py`로 home → pharmacy → waiting_room 고정 목표 왕복(단계 D 로드맵) 확인.~~ (2026-11-20 RPP로 완료, 아래 「서버 Nav2 RPP 주행 시험」)
5. 2026-11-22 전체 배송 데모 2회 성공을 확인했다. 봉투 불일치·대상 미발견·취소 후 복귀 결과는 아래 「실패 경로 시연과 취소 후 복귀 수정」을 참고한다.
6. MPPI 설정(`nav2_mppi.yaml`)과 실험 실행기(`experiment_runner`)는 위가 동작한 뒤 추가.

## 공개 자산 소형 병원 적용 — 2026-11-18

배송 브랜치 `0a244ef`에 main의 카메라 실측 수정과 cleanup 수정 `303a40d`를 통합한 별도 작업입니다. AWS 원본 커밋과 Fuel 버전을 고정했고 준비 도구가 SHA-256을 검증합니다. 사람 3명과 의자, 약국 카운터·병원 표지에 공개 메시를 연결하고 지도 충돌 영역을 갱신했습니다. 출처·수정 사항은 `assets/README.md`에 기록했습니다.

ROS 2 Jazzy, Gazebo Sim 8.15/Harmonic, SDF 1.9를 대상으로 하며 Ogre1/GLX와 `DISPLAY`/소프트웨어 렌더링 조건을 유지합니다. Python 준비 도구는 3.12 지원 표준 문법과 curl을 사용합니다. Mac 검증 환경은 Python 3.13, OpenCV 4.12.0.88, NumPy 2.2.6, PyYAML 6.0.3(임시 venv)입니다. 이는 서버 apt 환경 검증을 대체하지 않습니다.

로컬 검증: patient_perception 28개, delivery_mission 21개, target_navigation 12개, hospital_sim 14개(총 75개) 통과. 실제 준비 자산을 임시 설치 경로로 복사한 URI·OBJ/MTL·Collada 텍스처 검사, 오프라인 재준비, 해시 불일치/위험 ZIP 경로 거부와 기존 출력 보존을 확인했습니다. Python 3.12 문법 파싱, SDF/package XML·YAML 파싱, check_local.sh도 통과했습니다.

리뷰에서 QR 뒷판의 전면 가림과 초기 처방 QR의 화각 밖 잘림을 발견했습니다. 뒷판을 QR 뒤로 옮기고 처방 QR을 y=1.1 m, 크기 0.45 m로 조정했습니다. 실제 생성 payload의 모듈 수와 카메라의 0.10 m 오프셋을 사용해 네 모서리 화각·모듈당 3px 이상을 검증했습니다. 두 문제 모두 수정 전 테스트 실패와 수정 후 통과를 확인했습니다.

서버 ROS 빌드, 모델 렌더링, 실제 사람 검출 및 전체 항법 실행은 아직 하지 않았습니다. 이 Mac에는 ros2/colcon/gz 명령이 없습니다. 로컬 검증 성공은 서버 성공을 뜻하지 않습니다.

## 서버 Gazebo 사람 탐지 ONNX 검증 — 2026-11-20

기준은 `feature/delivery-flow`의 `ffeec66`이다. Ubuntu 24.04.4, Python 3.12.3, i9-7960X에서 서버 기본 OpenCV 4.6.0과 NumPy 1.26.4를 사용했다. 탐지 대상은 COCO 80개 클래스 중 `person=0`이다.

### 모델 출처와 병원 특화 후보

- Ultralytics YOLO26n과 YOLO11n은 COCO 사전학습 모델이다. [YOLO26n 체크포인트(v8.4.0)](https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n.pt), [YOLO11n 체크포인트(v8.3.0)](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt), [COCO 클래스 매핑](https://github.com/ultralytics/ultralytics/blob/v8.4.0/ultralytics/cfg/datasets/coco.yaml), [Ultralytics AGPL-3.0 라이선스 안내](https://www.ultralytics.com/license)
- Wardy M01 v1.0.0은 `best.pt`를 공개했고, 단일 `person` 클래스와 640×640 입력을 명시한다. 학습 설정은 YOLO11n과 로컬 `person_dataset` 경로를 가리킨다. 학습 이미지 출처, 체크포인트의 클래스 번호와 ONNX 출력, 재사용 조건은 확인되지 않았다. 모델 카드 라이선스는 `other`로 표시된다. MedPreceptAI도 `obj.pt`를 공개했으나 학습 데이터와 출력 명세, 구체적인 재사용 조건을 확인할 수 없었다. [Wardy 모델 카드](https://huggingface.co/jjm15955/wardy-m1-person-detector), [Wardy 학습 설정](https://huggingface.co/jjm15955/wardy-m1-person-detector/blob/ef0eeb8138c3f76c90c32e0e9e4d00e69dcc7ce7/training_args.yaml), [MedPreceptAI 모델 카드](https://huggingface.co/waqas69/medpreceptai-models)
- HIOD는 병원 실내 이미지 4,417장과 `staff`, `patient`, `visitor`, `person` 등을 포함한 56개 라벨을 기술한다. 데이터는 학술 연구용 신청이 필요하며, 안내의 YOLOv6 명령은 공개 기본 가중치나 직접 학습한 가중치를 사용한다. HIOD 학습 체크포인트는 확인하지 못했다. LookDeep 논문은 병원 영상으로 미세조정한 YOLOv4와 `person`, `bed`, `chair`를 설명한다. 공개 저장소의 CC0-1.0 표시는 연구 데이터 저장소에 해당하며 탐지 가중치는 확인하지 못했다. [HIOD](https://github.com/Wangmmstar/Hospital_Scene_Data), [LookDeep 논문](https://www.frontiersin.org/journals/imaging/articles/10.3389/fimag.2025.1547166/full), [LookDeep 데이터 저장소](https://github.com/lookdeep/ai-norms-2024)
- UB Robotics의 AGPL-3.0 모델은 병원·창고·사무실의 Isaac Sim 렌더로 학습되었다. 640×640 ONNX는 클래스 0 `person_lying_vest`와 클래스 1 `distractor`, opset 17, 출력 `(1, 6, 8400)`이다. 1280×1280 단일 클래스 버전의 출력은 `(1, 5, 33600)`이다. 서 있는 Gazebo 인물을 대상으로 하는 이번 비교에서 제외했다. [UB Robotics 모델 카드](https://huggingface.co/ubr-physical-ai/rescue-target-yolo26n)

### 내보내기와 OpenCV 4.6 호환 처리

서버의 임시 가상환경에서 Python 3.12.3, Ultralytics 8.4.0, PyTorch 2.8.0+cpu, torchvision 0.23.0+cpu, ONNX 1.17.0, onnxslim 0.1.71, NumPy 1.26.4, opencv-python 4.11.0.86을 사용했다. 검증에는 서버 기본 OpenCV 4.6.0을 사용했다. 시스템 패키지 설치나 sudo는 필요하지 않았다.

두 모델 모두 고정 배치 1, FP32, ONNX opset 12로 내보냈다. YOLO26n은 이 버전의 Ultralytics에서 one-to-many 헤드로 내보내고 기존 `detector.py`의 NMS를 사용했다. 원본 내보내기는 두 모델 모두 `readNetFromONNX`가 성공했으나 `forward()`가 `/model.23/Mul_2`의 stride 브로드캐스트에서 `shape_utils.hpp:170` assertion으로 중단됐다. stride의 동일한 값을 4개 좌표 축에 명시적으로 복제한 뒤 ONNX 검증과 OpenCV 4.6 추론이 통과했다. 서버에 배치한 파일을 원본 그래프의 중간 텐서와 비교했을 때 박스 좌표는 정확히 일치했고, 클래스 점수 최대 절대 차이는 모델별로 2.9802322e-08이었다.

아래를 공식 `.pt` 두 파일이 있는 내보내기 환경에서 실행한다. 배포할 파일은 `*-opencv46.onnx`이며, 서버의 `weights/`에 복사할 때 각각 `yolo26n.onnx`, `yolo11n.onnx`를 사용한다.

```bash
YOLO_AUTOINSTALL=False python - <<'PY'
from pathlib import Path

import numpy as np
import onnx
from onnx import numpy_helper
from ultralytics import YOLO

for name in ('yolo26n', 'yolo11n'):
    model = YOLO(f'{name}.pt')
    head = model.model.model[-1]
    if head.end2end:
        del head.one2one_cv2
        del head.one2one_cv3
    assert not head.end2end and model.names[0] == 'person'
    source = Path(model.export(
        format='onnx', imgsz=640, batch=1, dynamic=False, half=False,
        simplify=True, opset=12, nms=False, device='cpu',
    ))
    graph = onnx.load(source)
    mul = next(n for n in graph.graph.node if n.name == '/model.23/Mul_2')
    stride = next(x for x in graph.graph.initializer if x.name == mul.input[1])
    values = numpy_helper.to_array(stride)
    assert mul.op_type == 'Mul' and values.shape == (1, 8400)
    expanded = np.broadcast_to(values, (1, 4, 8400)).copy()
    stride.CopyFrom(numpy_helper.from_array(expanded, stride.name))
    onnx.checker.check_model(graph)
    onnx.save(graph, source.with_stem(f'{name}-opencv46'))
PY
```

| 파일 | SHA-256 |
| --- | --- |
| 공식 `yolo26n.pt` | `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef` |
| 공식 `yolo11n.pt` | `0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1` |
| 서버 `weights/yolo26n.onnx` | `7fd2001ef647f17ee736aa37522e30e979987d7dd5bf5a4c9beb96690357f631` |
| 서버 `weights/yolo11n.onnx` | `5aab8b331155270401f6b6bdcc7b9eb6c10ba60fe62eb4e1bd58096addda8c48` |

내보내기 파일의 메타데이터에 생성 시각 등이 포함될 수 있다. 해시는 이번에 검증한 파일의 식별값이다.

### Gazebo RGB 실측

서버에서 이미 실행 중이던 `hospital_small` headless 세션의 `/camera/image`를 읽었다. ROS 센서 QoS로 `camera_optical_frame`의 640×480 BGR 프레임 20장을 시뮬레이션 시간 0.3초 간격으로 저장했다. 출발점 시야에 서 있는 인물 한 명이 보였으며 PNG 20장의 SHA-256은 동일했다. 이 표는 같은 시야에서의 탐지와 지연 측정이다. 탐지 입력에는 카메라 영상만 사용했다.

서버에서 프레임을 재생해 OpenCV DNN 기본 CPU 설정(32 스레드)과 프로젝트 `OnnxPersonDetector`의 기본값(conf 0.4, NMS IoU 0.5)을 적용했다. 첫 출력 확인과 워밍업 4회 후, 이미지 읽기와 ROS 수신을 제외한 `detect()` 전체의 벽시계 시간을 20회 측정했다. 두 모델 모두 입력 `(1, 3, 640, 640)` FP32에서 출력 `(1, 84, 8400)` FP32를 반환했다. 좌표는 원본 영상에서의 `(x1, y1, x2, y2)` 픽셀이다.

| 모델 | 로드 (ms) | 사람 검출 프레임 | 박스 | 점수 | p50 (ms) | p95 (ms) |
| --- | ---: | ---: | --- | ---: | ---: | ---: |
| YOLO26n | 64.498 | 20/20 | (124.99514389038086, 80.42608642578125, 237.40985488891602, 462.77557373046875) | 0.9011507034301758 | 105.396 | 112.106 |
| YOLO11n | 64.417 | 20/20 | (125.48751449584961, 82.09100341796875, 236.5683937072754, 461.44537353515625) | 0.8532415628433228 | 82.391 | 87.055 |

기본 경로는 `weights/yolo26n.onnx`다. YOLO11n을 사용하려면 ROS 및 워크스페이스 환경을 source한 터미널에서 `ros2 launch hospital_bringup delivery_demo.launch.py model_path:=$HOME/Robot_Project/weights/yolo11n.onnx`로 지정한다. 백업 후보는 이 한 시야에서 CPU 지연이 더 낮았다.

이미 주행 환경이 실행 중이어서 로봇 위치를 변경하지 않았다. 대기실 쪽 두 명, 거리·각도·가림 변화, ROS 서비스에서의 외형 등록·재매칭, 전체 배송과 동시 실행 성능, 병원 특화 가중치 비교는 미검증이다.
## 서버 Nav2 RPP 주행 시험 — 2026-11-20

서버(Ubuntu 24.04.4, ROS 2 Jazzy, Gazebo Sim 8.15)에서 `feature/delivery-flow`의 월드와 Nav2를 처음 실제로 돌렸다. 공개 자산은 `prepare_assets.py`로 준비했다(`assets/cache/` 13 MB, `models/public_assets/` 18 MB, 둘 다 Git 제외).

**변경 (PR #6, #7)**

- PR #6: `hospital_bringup/config/nav2_rpp.yaml` 추가(`nav2_dwb.yaml`에서 `controller_server.FollowPath`만 Regulated Pure Pursuit로 교체, 속도 한계 동일 vx 0.26 m/s·wz 1.0 rad/s). `nav2.launch.py`·`delivery_demo.launch.py` 기본값을 RPP로 변경. DWB 설정은 비교용으로 유지.
- PR #7: `delivery_bot` 앞쪽 캐스터 추가(x=+0.14, 뒤 캐스터와 대칭).

**첫 시험 실패와 원인**

- 실행: `hospital.launch.py scenario:=false` + `nav2.launch.py`, 목표 대기실 → 약국 → 출발점.
- 결과: 약 2 m 이동 뒤 세 목표 모두 ABORTED(경로 계획 실패 "Failed to create plan", 오류 코드 208).
- 원인: 캐스터가 뒤에만 있어 로봇이 앞으로 기울었다(Gazebo pitch 0.299 rad ≈ 17°). 높이 0.25 m 라이다가 바닥을 맞아 `/scan` 정면 0.81 m, ±30° 0.94 m, ±60° 1.6 m(= 0.25/tan 0.299 / cos θ)로 가짜 장애물을 만들었고, costmap에 쌓여 로봇이 갇혔다.

**캐스터 수정 후 결과** (Nav2 한 개, RTF 1.0, `/scan` 9.8 Hz)

| 목표 | 결과 | 시뮬 시간 | 이동 거리 | 위치 오차(AMCL) | 방향 오차 |
| --- | --- | --- | --- | --- | --- |
| 대기실 (3.25, 4.0) | SUCCEEDED | 16.2 s | 3.60 m | 0.158 m | 0.33 rad |
| 약국 (10.6, 7.1) | SUCCEEDED | 38.5 s | 9.16 m | 0.128 m | 0.28 rad |
| 출발점 (0.5, 1.5) | SUCCEEDED | 54.7 s | 12.44 m | 0.109 m | 0.33 rad |

- 정지·주행 중 pitch 0.000. 출발점 도착 뒤 AMCL (0.59, 1.56), Gazebo 실제 위치 (0.63, 1.55): 차이 약 4 cm.
- 오차는 도착 직후 AMCL로 잰 값이라 goal checker 허용치(0.15 m, 0.25 rad)를 조금 넘는 값이 있다. 도착 판정 뒤 AMCL 갱신 차이로 보이나 확인하지 않았다.
- 점검 스크립트는 `scripts/sim/`에 있다: `nav_goals.py`(NavigateToPose 목표를 차례로 보내고 결과·시간·오차를 출력, 이 표를 만든 스크립트), `scan_peek.py`(`/scan` 주요 각도 거리), `grab_frame.py`(RGB·depth 한 장씩 PNG 저장). `nav_goals.py`의 목표 좌표는 `hospital_layout.yaml`의 `locations`를 고정값으로 옮긴 것이라 배치를 바꾸면 함께 고친다.

**렌더링 확인**

- 월드는 `render_engine=ogre`, `gz sim -s`(서버만)와 `DISPLAY=:0`에서 카메라·라이다가 동작했다.
- `headless:=false`(`gz sim` GUI 포함)는 GUI가 기본 OGRE2를 써서 Mesa(`libgallium`)에서 segfault했다. GUI는 별도로 `gz sim -g --render-engine-gui ogre`로 띄우면 동작했다(서버 데스크톱에서 확인). (2026-11-21 `hospital.launch.py`의 GUI 경로에 `--render-engine-gui ogre`를 넣어 해결, 아래 「Gazebo GUI 렌더러 지정」)
- 같은 Nav2를 두 번 띄우면(노드 이름 중복) `unknown goal response`, `invalid status value`로 목표가 중단된다. Nav2는 하나만 띄운다.

**미실행·미확인**

- 사람 이동 시나리오(`scenario:=true`), `delivery_demo.launch.py` 전체 흐름, YOLO 사람 검출(가중치 없음)
- 반복 시행·DWB와 비교, 경사·턱에서 4점 접지(바퀴 2 + 캐스터 2) 영향
- `delivery_mission` QR 왕복 테스트 1건 실패(OpenCV 4.6, 140자 payload를 모듈 6 px·여백 없이 만들면 디코딩 실패) 미수정

## 서버 Gazebo 렌더링 영상 QR 읽기 — 2026-11-20

`hospital.launch.py scenario:=false`(render_engine ogre, 640x480 rgb8, 소프트웨어 렌더링)와 Nav2 RPP를 띄우고, `scripts/sim/grab_frame.py`로 저장한 카메라 영상을 `delivery_mission.core.qr.decode_qr`로 읽었다.

| 위치 | 로봇 자세(Gazebo) | 결과 | 영상 속 QR 크기 |
| --- | --- | --- | --- |
| 접수(home) | (0.63, 1.55), yaw -0.17 | 처방 QR 디코딩 성공, payload 일치 | 약 152x160 px |
| 약국(Nav2 목표 (10.6, 7.1, 1.571)) | (10.65, 7.05), yaw 1.39 | 봉투 QR 디코딩 성공, payload 일치 | 약 202x200 px, 영상 왼쪽 아래 가장자리 근처 |

- 접수 영상에는 patient_a(파랑 상의·검정 하의)와 처방 QR이 함께 보였다. 텍스처 좌우 반전은 없었다.
- 약국 도착 자세가 목표보다 yaw 0.18 rad 덜 돌아 QR이 화면 가장자리에 걸렸지만 읽혔다.

**QR 왕복 테스트 실패 수정**

- 증상: OpenCV 4.6에서 `test_encode_decode_roundtrip`이 실패했다. 140자 처방 payload를 모듈당 6·7 px, 여백 없이 꽉 찬 영상으로 만들면 검출(detect)은 되지만 디코딩이 실패했다. 3·4·5·8·10·12 px과 96자 봉투 payload는 성공했다. 영상 둘레에 흰 여백을 붙이면 모든 크기에서 성공했다.
- 수정: `decode_qr`가 아무것도 읽지 못하면 흰 여백(짧은 변의 1/10, 최소 16 px)을 붙여 한 번 더 시도한다. QR이 화면 가장자리에 걸린 실제 카메라 영상에도 같은 효과를 기대하지만, 실패 사례를 렌더링 영상으로 재현해 보지는 않았다.
- 결과: `colcon test` 6개 패키지 61개 테스트 모두 통과(delivery_mission 실패 1건 해소). 위 두 렌더링 영상도 수정 뒤 다시 읽힌다.

**미확인**

- 다른 거리·각도, 사람이 QR을 가리는 경우, 반복 시행

**`/delivery/scan_qr` 서비스 경로 — 2026-11-21**

`hospital.launch.py scenario:=false`와 `qr_scanner_node`(`use_sim_time:=true`)만 띄우고 `ros2 service call /delivery/scan_qr`로 확인했다. Nav2는 띄우지 않았고, 약국 앞 자세는 `gz service .../set_pose`로 로봇을 옮겨 만들었다(센서 점검용 배치이며 인식 입력에는 쓰지 않음).

| 로봇 자세(Gazebo) | `expected_kind` | 결과 |
| --- | --- | --- |
| 접수 (0.5, 1.5), yaw 0 | `prescription` | `found=True`, `reason=ok`, 처방 payload 1개 |
| 접수 | `bag` | `found=False`, `reason=wrong_kind` |
| 접수 | `""`(전부) | `found=True`, `reason=ok`, 처방 payload 1개 |
| 약국 (10.6, 7.1), yaw 1.571 | `bag` | `found=True`, `reason=ok`, 봉투 payload 1개 |
| 약국 | `prescription` | `found=False`, `reason=wrong_kind` |

- 두 payload 모두 `prescription_id=MOCK-RX-001`, `package_id=MOCK-PK-001`로 같은 배송을 가리킨다.
- `qr_scanner_node`를 Ctrl-C(SIGINT)로 끄면 `rclpy.executors.ExternalShutdownException` traceback을 내고 종료 코드 1로 끝난다(`main`이 `KeyboardInterrupt`만 잡음). 동작에는 영향이 없고 수정하지 않았다.
- `stale_image`, `no_image` 경로와 Nav2로 도착한 실제 자세에서의 서비스 호출은 확인하지 않았다(Nav2 도착 자세의 영상 디코딩은 위 표에서 확인).

## Gazebo GUI 렌더러 지정 — 2026-11-21

- 원인: 월드의 `<render_engine>ogre</render_engine>`는 센서(카메라·라이다)에만 적용되고, GUI 창은 따로 렌더러를 고르며 기본값이 OGRE2다(`gz sim --help`). 서버에서 OGRE2는 Mesa `libgallium`에서 segfault한다.
- 수정: `hospital_sim/launch/hospital.launch.py`의 `headless:=false` 경로를 `gz sim -r -v 2 --render-engine-gui ogre <world>`로 바꿨다. `headless:=true`(기본, `gz sim -s`)는 그대로다.
- 서버 확인(데스크톱 세션 `DISPLAY=:0`, `LIBGL_ALWAYS_SOFTWARE=1`, `scenario:=false`): GUI 창과 서버가 segfault 없이 떴고 로봇 생성 성공. GUI를 띄운 상태에서 `/camera/image` 8.0 Hz, `/scan` 9.8 Hz, RTF 1.00(GUI 없을 때 카메라 약 9.2 Hz).
- 로그에 Qt `Binding loop detected` 경고가 많이 나오지만 동작에는 영향이 없었다.
- 미확인: GUI를 띄운 채 Nav2 주행·전체 데모 실행, 장시간 실행. `camera_test.launch.py`는 GUI 경로가 없어 바꾸지 않았다.

## 대기실 인물 사람 탐지 — 2026-11-22

`hospital.launch.py scenario:=false`(ogre, 640x480 rgb8)를 띄우고 로봇을 `hospital_layout.yaml`의 관찰 지점 3곳에 대기실 방향(yaw 1.571)으로 놓은 뒤, `scripts/sim/grab_frame.py`로 저장한 RGB 한 장에 `OnnxPersonDetector`(기본 conf 0.4, NMS IoU 0.5)를 모델별로 10회 돌렸다. 로봇 배치는 `gz service .../set_pose`로 했다(센서 점검용, 검출 입력은 카메라 영상만). 대기실 인물은 patient_b(빨강 상의·검정 하의, (1.5, 9.0))와 patient_c(파랑 상의·밝은 하의, (3.5, 9.0))다.

| 관찰 지점 | 화면 속 인물 | YOLO26n 검출·점수·p50 | YOLO11n 검출·점수·p50 |
| --- | --- | --- | --- |
| obs_1 (2.5, 6.0) | B(왼쪽), C(오른쪽) | 2명, 0.88 / 0.91, 98 ms | 2명, 0.86 / 0.87, 76 ms |
| obs_2 (4.5, 6.0) | C(왼쪽 가장자리) | 1명, 0.72, 98 ms | 1명, 0.84, 71 ms |
| obs_3 (3.5, 5.8) | C(가운데) | 1명, 0.84, 106 ms | 1명, 0.89, 70 ms |

- 보이는 인물을 모두 검출했고, 의자 등 다른 물체의 오검출은 없었다. 박스는 머리부터 발까지 전신을 감쌌다(인물까지 depth 약 3.0~3.9 m).
- 출발점 시야(PR #9)와 같이 YOLO11n이 약 25~30 ms 빨랐다.
- 공개 자산 인물의 상의는 단색이 아니다. 빨강·파랑 부분 사이에 보라색 가로 줄무늬와 허리의 갈색 띠가 넓게 있다. 색 히스토그램 비교에서 이 공통 색이 B·C 구분 차이를 줄일 수 있으므로 외형 재매칭 시험에서 먼저 확인한다.
- 미확인: 인물끼리 가림, 더 먼 거리·비스듬한 각도, 외형 등록·재매칭 서비스, Gazebo·Nav2 동시 실행 중 처리 속도, 반복 시행.

## 단색 옷과 외형 등록·재매칭 — 2026-11-22

**처음 상태(공개 자산 그대로)의 재매칭 실패**

- 접수에서 patient_a(파랑 상의·검정 하의)를 `/perception/register_appearance`로 등록(상의·하의 유효)한 뒤 patient_a를 대기실 좌석 (5.5, 9.0)으로 옮기고(`gz service set_pose`, `scenario_node` 대체) 관찰 지점 3곳에서 `/perception/find_target`을 호출했다. 검출기는 YOLO26n, `target_frame:=odom`(Nav2 없이 시험).
- A가 보이지 않는 obs_1·obs_3에서는 모두 HOLD(최고 0.49·0.51)로 다른 사람을 고르지 않았다. A와 C가 함께 보이는 obs_2에서도 HOLD(A 0.592 < `min_score` 0.6, 1·2위 차이 0.069 < 0.1).
- 원인: 공개 자산의 높이 구간 재색칠이 원래 텍스처의 보라 줄무늬와 갈색 허리띠를 남겼고, A와 C가 같은 파랑 상의라 상의 점수가 C 0.716 > A 0.661로 뒤집혔다.

**수정: 텍스처 색 기준 단색 옷**

- `scripts/prepare_assets.py`: `MaleVisitor.png`에서 각 면의 UV 중심 색으로 티셔츠(보라, H≈130)와 바지(카키, H≈15·S≈80·V≈115)를 골라 `clothing_upper`/`clothing_lower`로 바꾼다. 피부·머리·신발·휴대폰은 원래 텍스처를 유지한다. 반팔 티셔츠·칠부 바지 모양이라 팔과 종아리는 피부색이다.
- 상의와 하의를 같은 색으로 칠한다: patient_a 초록 `patient_green`(0.10, 0.65, 0.15), patient_b 빨강 `patient_red`(0.85, 0.10, 0.10), patient_c 노랑 `patient_yellow`(0.90, 0.80, 0.10). `hospital_layout.yaml`의 `asset`·`upper`·`lower`와 월드를 함께 바꿨고, 둘이 맞는지 `test_patient_variants_match_layout`으로 확인한다.
- 자산은 `prepare_assets.py --offline`으로 캐시에서 다시 만들고 `hospital_sim`을 다시 빌드해야 한다.

**수정 후 재매칭 결과** (검출기 YOLO11n, 같은 절차)

| 관찰 지점 | 화면 속 인물 | 판정 | 최고 점수 / 1·2위 차이 |
| --- | --- | --- | --- |
| obs_1, A 이동 전 | B(빨강), C(노랑) | HOLD | 0.098 / 0.001 |
| obs_1, A 이동 후 | B, C | HOLD | 0.098 / 0.001 |
| obs_2 | C, A(초록) | **MATCH (A)** | 0.604 / 0.504 |
| obs_3 | C | HOLD | 0.100 / – |

- 같은 지점 2회 호출 결과는 같았다. 다른 사람의 점수는 0.08~0.13으로 떨어져 구분 차이가 0.07 → 0.50으로 커졌다.
- 본인 점수는 0.604로 기준 0.6을 겨우 넘는다(상의 0.673, 하의 0.500). 색상(H 60~69 비율 72~74%)과 채도(S 중앙값 215·216)는 같고, 밝기가 접수 V 중앙값 116 → 대기실 147로 달라 `val_bins` 8개 히스토그램이 갈렸다. 하의 영역에는 의자·벽이 일부 섞인다. 조명이 조금만 달라져도 HOLD로 떨어질 수 있으므로 특징(밝기 영향, 영역)을 개발 장면에서 조정할지 결정이 필요하다.
- YOLO26n은 단색 옷 인물을 접수 화면에서 전신 박스(0.86)와 상반신 박스(0.66) 두 개로 검출해 등록이 `multiple_people:2`로 거부됐다. 두 박스의 IoU가 약 0.35라 NMS(0.5)로 지워지지 않는다. YOLO11n은 한 개(0.90)만 냈다. 이번 재매칭 결과는 YOLO11n 기준이다.

**기타**

- `test_layout.py::test_qr_textures_decode`는 서버 OpenCV 4.6에서 커밋된 처방 QR 텍스처(636 px, 모듈 12 px)를 읽지 못해 실패한다. 이번 변경 전 `feature/delivery-flow`에서도 같게 실패했고, 같은 이유로 `generate_world.py`가 QR 단계에서 멈춘다(월드·지도는 그 전에 쓰인다). 미수정.
- 미확인: Nav2로 도착한 자세에서의 재매칭, `map` 좌표계 위치 결과, 인물 가림·거리·각도 변화, 반복 시행, `scenario:=true` 실제 흐름.

**밝기 구간 조정 (`val_bins` 8 → 2)**

- 원인 확인: 본인(A) 상의 영역의 색 픽셀은 접수·대기실 모두 H=63에 몰려 있어 색상 히스토그램은 같았다. 차이는 영역에 섞인 벽(무채색) 픽셀(13~15%)의 밝기였다. 접수 벽은 V 160~191 구간, 대기실 벽은 V 192~223 구간에 들어가 `val_bins` 8개 히스토그램이 서로 다른 칸으로 갈렸다.
- 저장 프레임으로 `side_margin`(0.15~0.30)과 `val_bins`(8·4·2·1)을 비교했다(YOLO11n 박스, 등록 = 접수 프레임). `val_bins` 2(어두움 <128 / 밝음)만 바꿔도 본인 0.604 → 0.883, 다른 사람 최고 0.100 → 0.187, 본인-타인 차이 0.504 → 0.696이었다. `val_bins` 1은 검정과 흰색을 구분하지 못하므로 쓰지 않았고, 영역 폭은 그대로 두었다.
- `config/appearance_features.yaml`과 `FeatureConfig` 기본값의 `val_bins`를 2로 바꿨다(두 값이 같아야 한다는 테스트가 있음). 특징 버전이 바뀌므로 이전 버전으로 저장한 등록 특징은 비교하지 않고 거부된다.
- 단위 테스트 `patient_perception` 28개 통과.

**조정 후 Gazebo 재매칭** (YOLO11n, 같은 절차)

| 관찰 지점 | 화면 속 인물 | 판정 | 최고 점수 / 1·2위 차이 |
| --- | --- | --- | --- |
| obs_1, A 이동 전 | B, C | HOLD | 0.187 / 0.002 |
| obs_1, A 이동 후 | B, C | HOLD | 0.187 / 0.002 |
| obs_2 | C, A | **MATCH (A)** | 0.883 / 0.697 |
| obs_3 | C | HOLD | 0.177 / – |

- MATCH 때 depth와 TF로 계산한 위치는 `valid=True`, `odom` 좌표 (2.89, -0.93)이었다. 로봇을 `set_pose`로 옮겨 `odom`이 실제 위치를 모르므로 절대 좌표는 의미가 없지만, 로봇 기준 앞 약 3.0 m·오른쪽 약 1.0 m로 실제 배치(로봇 (4.5, 6.0) 북향, A (5.5, 9.0))와 맞는다.
- 한 장면(개발 장면)에서 고른 값이다. 다른 조명·거리에서 다시 확인해야 한다.

## 사람 박스 안의 중복 박스 제거 — 2026-11-22

- 문제: YOLO26n이 단색 옷 인물을 전신 박스(0.86)와 상반신 박스(0.66)로 두 번 검출했다. 두 박스의 IoU가 약 0.35라 NMS(0.5)로 지워지지 않았고, 접수 등록이 `multiple_people:2`로 거부됐다.
- 수정: `patient_perception/core/detector.py`에 `drop_contained`를 추가했다. NMS 뒤에 넓이가 큰 박스부터 남기고, 자기 넓이의 80% 이상이 이미 남긴 더 큰 박스 안에 들어가는 박스는 버린다(`max_contained`, 0이면 끔). end-to-end 출력에도 같이 적용된다.
- 단위 테스트: 전신 안의 상반신 박스는 제거, 옆 사람과 넓이의 약 42%만 겹치는 사람은 유지, `max_contained=0`이면 4개 모두 유지. `patient_perception` 테스트 29개 통과.
- Gazebo(YOLO26n, 앞 절과 같은 절차): 접수 등록 성공, obs_2 MATCH 0.882(차이 0.696), A가 없는 obs_1·obs_3은 HOLD(최고 0.188·0.178). YOLO11n 결과와 같다.
- 주의: 한 사람이 다른 사람 앞에 서서 뒤 사람 박스의 80% 이상을 가리면 뒤 사람 박스가 지워질 수 있다. 등록은 사람 1명만 보일 때 하므로 이 경우 "1명"으로 잘못 판단할 수 있다. 가림 장면은 아직 시험하지 않았다.


## 실패 경로 시연과 취소 후 복귀 수정 — 2026-11-22

`delivery_demo.launch.py` 기본값으로 실패 상황 3가지를 만들었다. 저장소 파일은 바꾸지 않고 시뮬레이션 쪽에서만 조작했다(`gz service set_pose`, `ros_gz_sim create`). 시작 전에 `/bt_navigator`·`/amcl`이 active가 될 때까지 기다렸다.

| 경우 | 만든 상황 | 끝난 상태 / 이유 | 출발점 복귀 |
| --- | --- | --- | --- |
| 봉투 불일치 | 약국 봉투 QR 앞 3 cm에 `package_id: MOCK-PK-999` 봉투 QR 판을 놓음 | `failed` / `bag_mismatch:package_mismatch`(봉투 판독 즉시, 시뮬 75~81 s) | 48 s 뒤 도착(2회) |
| 대상 미발견 | `to_waiting_room`이 되면 patient_a를 다른 방 (8.0, 1.5)으로 옮김 | 관찰 지점 3곳 × 2바퀴 모두 HOLD(최고 0.243, B·C를 고르지 않음) → `failed` / `target_not_found:below_min_score` | 20 s 뒤 도착 |
| 취소 | `to_waiting_room` 10 s 뒤 `/delivery/cancel` | `cancelled` / `operator` | 수정 전 4회 모두 복귀 안 함 → 수정 후 2회 모두 36 s 뒤 도착 |

**취소 후 복귀 안 함 — 원인과 수정 (`delivery_mission/mission_node.py`)**

- 증상: 취소하면 상태 머신이 `CancelNavigation`과 `Navigate(return_home)`을 연달아 내보낸다. 노드는 이전 목표에 `cancel_goal_async()`를 보내고 곧바로 새 목표를 보냈고, `bt_navigator` 로그에는 취소("Goal canceled")만 남고 복귀 목표의 "Begin navigating"이 없었다.
- 원인: `bt_navigator`는 취소 요청에 바로 응답하지만 실제 취소는 그 뒤에 끝난다. 그사이에 도착한 새 목표가 이전 목표와 함께 종료됐다. 취소 응답만 기다리게 한 1차 수정도 같은 결과였다. 봉투 불일치·대상 미발견은 실패 시점에 진행 중인 주행이 없어 드러나지 않았다.
- 수정: 이전 목표의 결과(종료)가 온 뒤에 새 목표를 보낸다. 결과가 `cancel_wait_s`(기본 5 s) 안에 오지 않으면 그대로 보낸다. "더 새 목표가 왔으면 보내지 않는다" 확인에는 노드가 기억한 마지막 목표 번호를 쓴다(상태 머신의 `active_nav_tag`는 `failed`·`cancelled`에서 비어 있어 복귀 목표가 막혔다). 복귀 목표의 핸들도 저장해 이후 취소가 닿게 했다.
- 확인: `delivery_mission` 테스트 21개 통과. 수정 후 취소 2회 모두 복귀, 봉투 불일치 복귀 유지, 정상 전체 흐름 1회 `done`(obs_2 MATCH, 시뮬 약 128 s).

**함께 본 문제(미수정)**

- Nav2 준비 전 시작: 미션 노드는 Nav2 서버를 2 s만 기다리고 1회 재시도한다. launch 직후 `/delivery/start`를 부르면 `nav_failed:pharmacy:nav2_unavailable` 또는 `rejected`로 바로 실패했다(2회). (2026-11-22 수정, 아래 「Nav2 준비 대기」)
- 위치 추정 시작 실패: 8회 launch 중 1회 `map_server` 상태 전환 응답이 시간 초과되어 AMCL이 active가 되지 않았고 `map` 좌표계가 생기지 않아 Nav2가 2분 넘게 준비되지 않았다.
- 미확인: 반복 성공률, 다른 시점(약국 대기 중·접근 중)의 취소, 조제 거절·처방 중복 경로.

## Nav2 준비 대기 — 2026-11-22

- 문제: `navigate_to_pose` 액션 서버는 `bt_navigator`가 active가 되기 전에 이미 보이고, 그동안 목표를 거부한다. 미션 노드는 서버를 2 s만 기다린 뒤 보내서, launch 직후 `/delivery/start`를 부르면 `nav2_unavailable` 또는 `rejected`로 약국 출발 단계에서 바로 실패했다.
- 수정(`delivery_mission/mission_node.py`): 목표를 보내기 전에 `/bt_navigator/get_state`가 `active`이고 액션 서버가 준비될 때까지 1 s 간격(steady clock 타이머, `/clock` 전에도 동작)으로 확인한다. `nav2_ready_timeout_s`(기본 120 s)가 지나면 `nav2_not_ready:<이유>`로 목표 실패를 알린다. 한 번 준비를 확인하면 다음 목표부터는 바로 보낸다. 확인 서비스는 `nav2_state_service` 파라미터로 바꿀 수 있다. `package.xml`에 `lifecycle_msgs` 의존성을 추가했다.
- 확인: `delivery_mission` 테스트 21개 통과. launch 후 미션 노드가 뜨자마자(2.6·2.7 s) `/delivery/start`를 2회 호출했다. 두 번 모두 "waiting for Nav2" 뒤 10 s·8 s 만에 "Nav2 ready"가 되어 약국으로 출발했다.
  - 1회차: `done` / `virtual_handover`(시작부터 실제 약 144 s).
  - 2회차: obs_2에서 MATCH(0.898)·접근까지 갔으나 접근 위치에서 재확인할 때 사람이 검출되지 않아(`no_candidates`, 2회) `failed` / `approach_failed:verify_failed:no_candidates`. Nav2 대기와는 관계없는 새 실패다. 접근 목표는 사람에게서 약 1.0 m라, 높이 1.0 m·수직 화각 46.8° 카메라에는 약 0.57~1.43 m 높이(몸통)만 보인다. 1회차와 이전 데모에서는 같은 거리에서 0.78~0.79로 검출됐으므로 도착 자세(방향) 차이로 검출이 갈렸을 가능성이 있다. 확인하지 않았다.

## 멀리서 재확인 뒤 가까이 접근 — 2026-11-22

- 문제: 접근 위치는 사람에게서 1.0 m(`standoff`)였다. 높이 1.0 m·수직 화각 46.8° 카메라에는 이 거리에서 몸통·다리만 보이고 머리·발이 잘린다. 접근 위치 (5.19, 7.82)에 로봇을 놓고 방향을 1.06~1.56 rad로 바꿔 검출하자 YOLO26n은 1.06 rad에서만 0.58, 나머지는 0.24~0.28(기준 0.4 미만)이었고 YOLO11n은 모두 0.08 이하였다. 그래서 재확인이 `no_candidates`로 실패할 수 있었다(앞 절 2회차). 키 1.7 m 사람의 머리까지 보려면 약 1.7 m, 전신은 약 2.3 m 이상 떨어져야 한다.
- 수정:
  - `delivery_mission/core/mission.py`: 탐색에서 MATCH하면 `verify_standoff`(기본 2.5 m)까지 다가가 재확인(`verify_target`)하고, 위치가 있는 MATCH일 때만 `handover_standoff`(기본 1.0 m)까지 다가가 인계한다. 가까운 위치에서는 다시 재확인하지 않는다. 재확인 MATCH에 위치가 없으면 가까이 가지 않고 재탐색한다. 상태 이유에 `stage=verify|handover`, 주행 목적에 `approach_verify|approach_handover`가 남는다.
  - `delivery_interfaces/srv/PlanApproach.srv`: 요청에 `float32 standoff` 추가(0이면 planner 기본값). `approach_planner_node`가 이를 쓴다. `mission_node`에 `verify_standoff`·`handover_standoff` 파라미터 추가.
  - 단위 테스트: 두 단계 정상 흐름, 위치 없는 재확인 MATCH는 접근하지 않음, 거리 설정 검증 추가. `delivery_mission` 23개, `target_navigation` 12개, `patient_perception` 29개 통과.
- Gazebo 전체 데모 3회(launch 직후 시작):

| 회차 | 결과 | 재확인(2.5 m) | 비고 |
| --- | --- | --- | --- |
| 1 | `done` | MATCH 0.899 (접근 목표 (4.67, 6.43)) | 시작부터 실제 143 s |
| 2 | `failed` / `prescription_unreadable:no_image` | – | 시작 1.6 s 만에 실패, 아래 참고 |
| 3 | `done` | MATCH 0.896 (접근 목표 (4.69, 6.40)) | 시작부터 실제 147 s |

- 재확인 점수는 1 m에서 0.78~0.79(검출될 때)였던 것이 2.5 m에서 0.896~0.899로 올랐다.
- 2회차: launch 1.6 s 뒤 시작해 카메라 영상이 오기 전에 처방 QR을 읽었다. `qr_scanner`가 `no_image`를 답했고, 미션이 지연 없이 3회 재시도해 바로 실패했다. Nav2 준비 대기와 같은 종류의 시작 시점 문제이며 수정하지 않았다(재시도 간격이나 카메라 준비 대기가 필요).

## 전체 배송 데모 1회 성공 — 2026-11-22

`delivery_demo.launch.py`를 기본값으로 서버에서 한 번 끝까지 돌렸다. 코드는 `feature/delivery-flow` `efca5f9`(PR #16 병합 직후, 내용은 `main` `a8a48e6`과 같음)다.

**실행 조건**

- 검출기 YOLO26n(`weights/yolo26n.onnx`), Nav2 제어기 RPP(`nav2_rpp.yaml`), Gazebo 서버만(headless), `scenario:=true`(로봇이 약국으로 떠날 때 `scenario_node`가 patient_a를 대기실 좌석으로 옮김).
- 인물: patient_a 초록, patient_b 빨강, patient_c 노랑 단색 옷(앞 절).
- 실행 DB·등록 특징은 임시 폴더의 `data_dir`에 두었고 저장소에는 남기지 않았다.

**상태 진행** (`/delivery/status` 기록, 시뮬 시간)

| 시뮬 시간 | 상태 | 내용 |
| --- | --- | --- |
| 43 s | scan_prescription → register_appearance → to_pharmacy | 처방 QR 1개 디코딩, 배송 ID `DLV-20261121-161922-a0d657` 생성, patient_a 상의·하의 등록. `scenario_node`가 patient_a를 (5.5, 9.0)으로 옮김 |
| 94 s | wait_ready → scan_bag → to_waiting_room | 약국 도착, 봉투 QR 1개 디코딩, 봉투 대조 ok |
| 135~147 s | search_move(obs_1) → search_observe | B·C만 보임: HOLD 2회(최고 0.193·0.189, 차이 0.005·0.009) |
| 147~158 s | search_move(obs_2) → search_observe | **MATCH 0.892, 1·2위 차이 0.717** (화면 속 2명) |
| 158~159 s | plan_approach → approaching | 사람 위치 (5.43, 8.79) 추정, 접근 목표 (5.17, 7.82, yaw 1.31) |
| 168 s | verify_target → handover | 재확인 MATCH 0.787(화면 속 1명) |
| 171 s | done | `virtual_handover` |

- 배송 시작(43 s)부터 인계(171 s)까지 시뮬 시간 128 s, 실제 시간 약 130 s.
- 추정한 patient_a 위치 (5.43, 8.79)는 옮겨 놓은 좌석 (5.5, 9.0)과 약 0.22 m 차이다(비교용으로만 사용, 탐색에는 쓰지 않음).
- obs_1에서 다른 사람을 고르지 않고 보류한 뒤 obs_2로 옮겨 찾았다. 계획한 "B·C만 보이는 지점에서 HOLD" 동작이 실제 흐름에서 나왔다.

**로그**

- 배송 중 오류는 없었다. Traceback 6건은 모두 종료(Ctrl-C) 때 노드가 `rclpy` 종료 뒤 `spin`을 돌다 난 `RCLError`(context invalid) 등이다. 종료 처리 정리는 아직 하지 않았다.
- 시작 직후 `local_costmap`이 `base_link`→`odom` 변환을 기다린 메시지는 로봇 생성 전이라 나온 것으로 보인다.

**미확인**

- 한 번만 돌렸다. 반복 성공률을 모른다.
- 실패 경로(봉투 불일치, 대상 미발견, 처방 중복, 취소)는 시연하지 않았다.
- 인계 뒤 출발점 복귀는 시작만 했고 완료 전에 정리했다(마지막 로봇 위치 (4.54, 7.27)).
- GUI로 주행 모습을 보지 않았고, 녹화하지 않았다.

## 전체 배송 데모 2회째와 실행 스크립트 — 2026-11-22

앞 절과 별도로, 같은 코드(main `a8a48e6`)를 임시 worktree에서 `--symlink-install`로 빌드해 다시 끝까지 돌렸다. 같은 시간대에 앞 절의 실행도 같은 서버에서 돌았다(아래 3·4번 문제의 배경). 서버(Ubuntu 24.04.4, ROS 2 Jazzy, Gazebo Sim 8.15, `DISPLAY=:0`, `LIBGL_ALWAYS_SOFTWARE=1`)에서 `colcon build --symlink-install` 후 `delivery_demo.launch.py`(기본값: RPP, YOLO26n, `scenario:=true`)를 띄우고 45초 뒤 `/delivery/start`를 호출했다. 원자료는 `data/runtime/demo/`(Git 제외)에 있다.

**결과(두 번째 성공): 처방 QR → 외형 등록 → 약국 → 봉투 대조 → 대기실 재탐색 → 접근 → 재확인 → 가상 인계까지 1회 성공 (`done virtual_handover`, start 후 약 152초, 벽시계).**

| start 후 | 상태 | 내용 |
| ---: | --- | --- |
| 0 s | scan_prescription → register_appearance → to_pharmacy | 처방 QR 1개, 상의·하의 등록. 시나리오가 patient_a를 (5.5, 9.0)으로 옮김 |
| 1 s | to_pharmacy 재시도 | 첫 목표: bt_navigator가 `compute_path_to_pose` 응답 시간 초과로 실패 → 미션 재시도(1회)로 성공 |
| 52 s | wait_ready → scan_bag → to_waiting_room | 약 준비 완료(20 s), 봉투 QR 일치 |
| 104 s | search_observe obs_1 | HOLD 2회 (최고 0.208, 0.191) → 다음 지점 |
| 117 s | search_observe obs_2 → plan_approach → approaching | MATCH 0.896 (차이 0.656), 사람 (5.39, 8.83) → 접근 목표 (5.14, 7.86, 1.31) |
| 127 s | verify_target | 후보 없음(`no_candidates`, 가까워서 시야 밖으로 추정) → obs_2 재관찰 |
| 140 s | obs_2 → 재접근 | MATCH 0.817 → 접근 목표 (5.04, 7.86) |
| 149 s | verify_target → handover | MATCH 0.737 |
| 152 s | done | 가상 인계 후 출발점 복귀 시작 |

- 대상 재탐색은 약국 왕복 중 자리를 옮긴 환자를 저장된 외형 특징으로 찾은 것이다. 단기 추적 ID·시뮬레이터 정답은 쓰지 않았다.
- 접근 후 재확인에서 대상이 안 보이면 인계하지 않고 관찰 지점으로 돌아갔다(설계대로).

**실행 중 발견·수정한 문제**

1. `hospital_sim/scripts/scenario_node.py`가 Git에 실행 권한 없이(100644) 저장되어 `--symlink-install` 빌드에서 launch가 `executable 'scenario_node.py' not found`로 종료 → 100755로 수정. 일반 빌드는 `install(PROGRAMS)`가 권한을 붙여 드러나지 않았다.
2. 이전 실행의 배송 DB(`data/runtime/deliveries.db`)에 같은 처방이 남아 있으면 `duplicate`로 바로 실패한다(중복 방지 설계대로). 실행마다 `data_dir`을 새로 지정한다.
3. 이전 실행의 `parameter_bridge`가 남으면 새 Gazebo에 붙어 `/scan`·`/tf`·`/clock`을 중복 발행한다(`/scan` 19.4 Hz, `Detected jump back in time`). AMCL의 `map→odom`이 나오지 않아 planner가 활성화되지 못하고 목표가 거부됐다. launch를 강제 종료(-9)하면 Nav2 `lifecycle_manager`와 브리지가 고아로 남는다.
4. 위를 반영해 `scripts/sim/run_delivery_demo.sh`를 추가했다: 실행마다 새 `data_dir`, launch를 별도 프로세스 그룹으로 띄워 그 그룹만 INT→TERM→KILL로 정리, 기본으로 `ROS_DOMAIN_ID`(101–200)·`GZ_PARTITION`을 실행 전용 값으로 분리(`ISOLATE=0`이면 끔), 종료 후 `summary.txt`에 상태 전이·외형 점수 요약.

**스크립트 검증 (부분)**: `run_delivery_demo.sh`(ROS_DOMAIN_ID=134)로 다시 실행해 대기실 출발까지 위와 같은 시간(52 s)에 진행했다. 이후 이 실행의 `gz sim`이 외부에서 SIGKILL로 종료되고(01:46:37), 01:50:20에 launch와 스크립트 전체가 종료 신호를 받았다. 이 세션의 정리 코드가 보낸 신호가 아니며, 같은 서버의 다른 작업이 이름(`gz sim`, `delivery_demo` 등)으로 프로세스를 일괄 종료한 것으로 추정한다. 스크립트로 끝까지 간 실행은 아직 없다.

**미확인**

- 반복 시행(성공률·시간 분포), 실패 경로(봉투 불일치·대상 미발견·준비 timeout·취소) 시연
- 첫 경로 계획 지연 원인(planner 첫 요청이 느린지, BT 응답 timeout이 짧은지)
- 카메라 영상이 없을 때 시작하면 처방 QR 스캔 3회가 대기 없이 즉시 소진되어 `prescription_unreadable:no_image`로 실패한다(재시도 지연 없음). 미수정.
- 같은 서버에서 시뮬레이션을 동시에 돌릴 때의 격리(`ROS_DOMAIN_ID`·`GZ_PARTITION`)가 끝까지 유지되는지


## 카메라 준비 전 시작 대기 — 2026-11-22

- 문제: launch 1.6 s 뒤 `/delivery/start`를 부르자 카메라 영상이 오기 전이라 `qr_scanner`가 `no_image`를 답했고, 미션이 지연 없이 3회 재시도해 `prescription_unreadable:no_image`로 바로 실패했다(앞 절 2회차).
- 수정(`delivery_mission/core/mission.py`, `mission_node.py`): 처방 QR·외형 등록·봉투 QR 단계에서 이유에 `no_image`, `stale_image`, `service_unavailable`이 들어 있으면 읽기 시도 횟수를 쓰지 않고 `sensor_retry_s`(1 s) 뒤 다시 요청한다. 한 단계에서 최대 `sensor_wait_s`(60 s)까지 기다리고, 넘으면 원래처럼 시도 횟수로 센다. 단계가 넘어가면 대기 예산을 다시 채운다. 지연은 steady clock 타이머로 걸어 `/clock` 전에도 동작한다. `ScanPrescription`·`RegisterAppearance`·`ScanBag` 명령에 `delay_s`를 추가했다.
- 단위 테스트 3개 추가(대기 후 진행, 대기 한도 뒤 실패, 봉투 단계 대기). `delivery_mission` 26개 통과.
- Gazebo:
  - 카메라 없이 시작: `qr_scanner_node`와 `mission_node`만 띄워 `/delivery/start`를 호출하고 15 s 뒤 같은 미션 노드를 둔 채 시뮬레이션·Nav2·인식·약국·접근 노드를 켰다. 미션은 `scan_prescription`에서 약 19 s(시작 2.6 s → 21.7 s) 실패 없이 기다렸고, 영상이 오자 처방 QR을 읽은 뒤 외형 등록(인식 노드 준비까지 대기, 21.7 → 30.0 s)을 거쳐 `done`까지 갔다(실제 163 s).
  - `delivery_demo.launch.py` 직후 시작 1회(launch 4.6 s 뒤): `done`. 이 회차는 시작 시점에 카메라가 이미 준비되어 대기 경로는 쓰이지 않았다.
- 미확인: 대기 한도(60 s) 초과 실패를 Gazebo에서 재현하지 않았다. `FindTarget`의 `no_image`는 기존처럼 HOLD로 처리된다.

## Nav2 시작 포기 복구(감시 노드) — 2026-11-22

- 문제: 전체 데모 launch 8회 중 1회, `map_server`가 상태 전환 응답을 보내지 못해(rmw "failed to send response to /map_server/change_state (timeout)") `lifecycle_manager_localization`이 시작을 포기했다. Nav2 수명주기 관리자는 한 번 실패하면 다시 시도하지 않으므로 AMCL이 active가 되지 않았고, `map` 좌표계가 없어 `global_costmap` 활성화도 실패해 Nav2가 계속 준비되지 않았다.
- 재현 시도: 시뮬레이션 + `nav2.launch.py`만 10회 띄웠을 때는 모두 7~10 s 안에 `amcl`·`bt_navigator`가 active가 되어 재현하지 못했다. 실패는 사람 검출까지 도는 전체 데모(CPU 부하가 큼)에서 나왔다.
- 수정: `hospital_bringup/scripts/nav2_bringup_watchdog.py`를 추가하고 `nav2.launch.py`에서 띄운다(`watchdog:=false`로 끔, `delivery_demo.launch.py`에도 적용). 5 s마다 관리 대상 노드의 수명주기 상태를 묻고, 한 그룹(위치 추정 `map_server`·`amcl`, 주행 `controller_server`·`planner_server`·`behavior_server`·`bt_navigator`)에 `stuck_after_s`(45 s) 넘게 active가 아닌 노드가 있으면 그 그룹의 관리자에 `manage_nodes` RESET 뒤 STARTUP을 요청한다. 그룹당 최대 3회, 위치 추정 그룹을 먼저 처리한다. 타이머는 steady clock이다.
- 확인(서버 Gazebo):
  - 복구: 정상 시작 뒤 위치 추정 그룹을 RESET(시작을 포기한 상태처럼 unconfigured)하자 감시 노드가 45 s 뒤 재시작해 67 s 만에 `amcl`·`map_server`가 active로 돌아왔다. 주행 그룹을 RESET했을 때도 57 s 만에 `bt_navigator`까지 돌아왔다(RESET 응답은 이미 unconfigured라 `failed`, STARTUP은 `ok`).
  - 정상 시작 5회: 모두 8~10 s 안에 active, 감시 노드 재시작 0회.
  - 감시 노드를 켠 전체 데모 1회: `done`, 재시작 0회.
- 한계: 실제 rmw 응답 시간 초과로 시작을 포기한 상황을 재현해 시험하지는 못했다(RESET으로 같은 unconfigured 상태를 만들어 시험). 복구에는 감시 시간 45 s + 재시작 약 10 s가 걸린다. 미션 노드는 목표마다 Nav2를 최대 120 s 기다리므로 그 안에 들어온다. AMCL을 재시작하면 초기 위치가 설정 파일 값(출발점)으로 다시 잡히므로, 배송 도중 위치 추정 그룹이 재시작되면 위치가 틀어질 수 있다(시작 직후 실패에는 로봇이 출발점에 있어 문제없음).

## 전체 데모 성공률 10회와 멈춘 관리자 복구 — 2026-11-22

**성공률 측정** (`main` 238dc94, 기본값, `delivery_demo.launch.py` 직후 `/delivery/start`, 매회 새 `data_dir`)

| 결과 | 횟수 | 비고 |
|---|---|---|
| `done` (`virtual_handover`) | 9 / 10 | 144.9–146.2 s, 인계 뒤 31–32 s에 출발점(0.3 m 안) 복귀 |
| `failed` | 1 / 10 | 8회차, `nav_failed:pharmacy:nav2_not_ready:no_action_server` (246.5 s) |

- 성공 9회 모두 감시 노드 개입 0회. 외형 점수: 1차 관찰 HOLD(최고 0.18–0.21), 2차 관찰 MATCH 0.888–0.899, 2.5 m 재확인 0.884–0.895. 시간 분포가 1.3 s 안에 모여 있다.
- 8회차 원인: `controller_server`가 상태 전환 응답을 보내지 못했고(rmw "failed to send response to /controller_server/change_state (timeout)"), `lifecycle_manager_navigation`은 시작을 포기하지 않고 그 응답을 계속 기다리며 멈췄다. `controller_server`는 inactive, `bt_navigator`는 활성화되지 못했다. 이전 감시 노드는 관리자에 `manage_nodes` RESET/STARTUP을 보냈으나 멈춘 관리자가 답하지 않아 복구되지 않았다. 미션은 Nav2를 120 s 기다린 뒤 실패했다(설계대로).

**수정** (`hospital_bringup/scripts/nav2_bringup_watchdog.py`)

- 관리자를 거치지 않고 노드를 직접 켠다. 그룹(위치 추정 `map_server`→`amcl`, 주행 `controller_server`→`planner_server`→`behavior_server`→`bt_navigator`)에 `stuck_after_s`(45 s) 넘게 active가 아닌 노드가 있으면 시작 순서대로 각 노드의 `get_state`를 묻고 unconfigured면 configure, inactive면 activate를 그 노드의 `change_state`로 보낸다.
- 호출마다 `call_timeout_s`(10 s) steady clock 시간 제한을 둔다. 응답 자체가 사라질 수 있으므로 응답 성공 여부를 믿지 않고 다음 단계에서 상태를 다시 읽는다. 한 번에 그룹 노드 수×4단계까지, 그룹당 최대 3회.
- 원래 관리자는 그대로 둔다. 관리자가 나중에 깨어나 같은 전환을 보내도 이미 active인 노드에는 전환이 거부될 뿐이다. 관리자의 bond 감시는 노드가 active가 된 뒤의 이상만 다룬다.

**확인** (서버 Gazebo, 시뮬레이션 + `nav2.launch.py`, 관리자 프로세스를 시작 직후 SIGSTOP해 응답 없는 관리자를 만듦)

- 주행 관리자 멈춤: 45 s 뒤 감시 노드가 `controller_server`·`planner_server`·`behavior_server`·`bt_navigator`를 차례로 configure→activate해 모두 active, `map→base_link` (0.5, 1.5, 0).
- 위치 추정 관리자 멈춤: 45 s 뒤 `map_server`·`amcl`을 configure→activate, 시작 69 s에 네 노드 모두 active, `map→base_link` (0.5, 1.5, 0). 주행 그룹은 `map` 좌표계가 늦게 생겨 `behavior_server`·`bt_navigator`가 잠시 inactive였고, 감시 노드가 확인했을 때는 주행 관리자가 이미 마저 활성화해 전환 없이 "all active"로 끝났다.
- 감시 노드를 켠 전체 데모 2회(공유 메모리 정리 뒤): 둘 다 `done`(146.1 s, 145.9 s), 인계 뒤 32 s에 복귀, 감시 노드 개입 0회. 2차 관찰 MATCH 0.887–0.896.

**시험 중 발견한 점**

- Fast DDS 기본 공유 메모리 전송에서 프로세스를 시작 직후 SIGSTOP하면, 멈춘 프로세스가 잡은 공유 메모리 포트 때문에 같은 머신의 다른 노드와 `ros2` CLI까지 막혔다(nav2 노드가 "Creating"에서 멈추고 `ros2 lifecycle get`이 7시간 응답 없음). 실제 멈춘 관리자는 통신 스레드가 살아 있어 이런 현상이 없으므로, 위치 추정 시험은 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`로 다시 했다. 강제 종료(-9)를 반복한 뒤에는 `fastdds shm clean`으로 남은 세그먼트를 지운다(이번에 좀비 포트 9개·세그먼트 8개). 그래도 시작 직후 모든 노드가 futex에서 멈추면(멈춘 프로세스가 탐색 포트 `fastrtps_port7000`~ 잠금을 쥔 채 죽은 경우) ROS 프로세스와 `ros2 daemon`을 모두 끄고 `/dev/shm/fastrtps_*`를 지운다. 이번에 이 상태로 전체 데모 1회가 18분 동안 진행되지 않았고, 지운 뒤 정상으로 돌아왔다.

**미확인**

- 실제 rmw 응답 시간 초과로 관리자가 멈춘 상황에서의 복구(SIGSTOP으로 대신 시험). 실패 빈도가 1/10 수준이라 감시 노드 개입이 있는 전체 데모는 아직 보지 못했다.
- 감시 노드가 노드를 직접 켠 뒤 원래 관리자가 깨어날 때의 동작(bond 재연결 여부).
- 배송 도중 위치 추정 그룹이 다시 켜질 때 AMCL 초기 위치(앞 절 한계와 같음).

## 대기실 탐색 전략 Gazebo 비교 — 2026-11-22

- 수정: `layout_geometry`가 `people`의 `seat`(대상 환자가 약국 왕복 중 옮겨 가도록 시나리오에 정한 자리, `waiting_chair_2`와 같은 의자)를 별도 좌석 `seat_1`로 넣어 `coverage_cost`가 대상이 있는 obs_2를 높게 평가했다. 좌석은 가구(`waiting_chair_*`)에서만 만든다. 다시 계산한 가시성: obs_1 = chair 0·1, obs_2 = chair 1·2, obs_3 = chair 0·1·2.
- 오프라인(기하 모델, 의자 3개, 대기실 출발): fixed 이동 2.803/2.136 m(평균/중앙), 방문 1.333/1; coverage_cost 1.817/1.817 m, 방문 1/1.
- Gazebo 전체 데모(서버, RPP, 기본값, launch 직후 시작, 실행마다 새 `data_dir`):

| 전략 | 결과 | 관찰 지점 | 미션 시간 (실제 s) |
|---|---|---|---|
| fixed | 3/3 done | obs_1 → obs_2 (2회), obs_1 → obs_2 → obs_2 (1회) | 146.1, 147.9, 159.7 |
| coverage_cost | 3/3 done (+ 1회 Nav2 실패, 아래) | obs_3 (3회 모두) | 130.8, 131.7, 132.5 |

- coverage_cost는 obs_3 한 곳에서 대상(MATCH 0.886–0.891)을 찾아 fixed보다 약 15 s 빨랐다. fixed는 obs_1에서 HOLD(최고 0.19–0.21) 뒤 obs_2에서 MATCH. obs_3에서 세 사람이 모두 검출되어 기하 모델 예상과 맞았다.
- fixed 1회는 2.5 m 재확인에서 MATCH였지만 위치(깊이)가 없어 관찰 지점으로 돌아갔다(설계대로), 다시 접근해 인계.
- coverage_cost 1회는 `failed: nav_failed:pharmacy:nav2_not_ready:no_action_server`. `controller_server` change_state 응답 유실로 주행 관리자가 멈춘 경우로, 이 실행은 `main` 병합 전이라 이전(RESET/STARTUP) 감시 노드였다. PR #28 수정이 다루는 경우와 같다. `main`을 병합한 빌드로 1회 더 돌려 done.
- 한계: 회당 3회로 적다. 대상 좌석은 시나리오상 한 곳(waiting_chair_2)뿐이라 좌석을 바꾼 비교는 오프라인 계산만 있다. 가구·사람에 의한 가림은 이 배치에서 문제되지 않았다.

## 로비형 병원 월드 추가 — 2026-11-22

브랜치 `feat/hospital-lobby-world`. 설계 `docs/superpowers/specs/2026-11-22-hospital-lobby-world-design.md`, 계획 `docs/superpowers/plans/2026-11-22-hospital-lobby-world.md`.

- 추가: `hospital_lobby`(18 × 22 m, 로비·폭 5 m 복도·대기실·약국, 정지 행인 2명). `hospital_small`은 그대로 두고 launch 인자 `layout:=hospital_lobby_layout.yaml`로 고른다(`hospital.launch.py`, `nav2.launch.py`, `delivery_demo.launch.py`). Nav2 지도는 레이아웃의 `world_name`, AMCL 초기 위치는 `robot_spawn`을 따른다.
- 생성기: `--layout`, 선택 키 `sign`·`passersby`. `hospital_small` 생성물은 다시 만들어도 바이트 단위로 같다(`git status` 변화 없음).
- 자산: 행인 옷 색 변형 `passerby_gray`(0.5/0.5/0.5), `passerby_navy`(0.10/0.15/0.45). 환자 색과 채널 최대 차이 0.3 초과를 테스트로 고정.
- 약국 정지 위치: 처음 (9.0, 19.0)(봉투 QR 판까지 0.88 m)으로 두었으나, PR #31이 기존 월드에서 이 거리면 QR 아래쪽이 잘린다고 확인하고 1.08 m로 옮겨 로비 월드도 (9.0, 18.8)로 맞췄다(2026-11-23, `main` 병합 뒤).
- 기존 실패 수정: `main`에서 `test_qr_textures_decode`가 실패하고 있었다. 이 서버의 OpenCV 4.6이 원본 크기 처방 QR 텍스처(636 px, 12 px/모듈)를 읽지 못하고 0.25–0.75배로 줄이면 읽는다. 텍스처 검사(`generate_world.texture_decodes`)만 절반 크기 재시도를 허용했다. 카메라 프레임 디코더(`delivery_mission.core.qr`)는 바꾸지 않았다.

**확인 (서버, ROS·Gazebo 없이)**

- `python3 -m pytest ros2_ws/src/hospital_sim/test -q`: 27 passed(두 레이아웃의 도달성, 처방 QR·환자 A 시야, 좌석 시야, QR 텍스처, 행인 옆 복도 여유 ≥ 0.6 m, 자산 경로).
- 탐색 기하(`layout_geometry` + `visible_seats`): 두 레이아웃에서 obs_1 = chair 0·1, obs_2 = chair 1·2, obs_3 = chair 0·1·2로 같다.
- `colcon build --packages-select hospital_sim hospital_bringup` 성공. `layout:=nope.yaml`은 설치 경로를 담은 `layout not found` 오류로 끝난다.

**서버 Gazebo 전체 배송 2회 (2026-11-23, RPP)**

`bash scripts/sim/run_delivery_demo.sh layout:=hospital_lobby_layout.yaml controller:=rpp`(스크립트가 남은 인자를 launch로 넘기도록 고침). 실행마다 새 `data_dir`, `ROS_DOMAIN_ID`·`GZ_PARTITION` 격리, 다른 시뮬레이션 없음. 시간은 미션 로그 시각(실제 시간).

- 장면 성능(1회차, 배송 중): RTF 1.00, `/camera/image` 6.5–8.1 Hz, `/scan` 9.9 Hz.
- 두 회 모두 `done virtual_handover`, "Failed to make progress" 0회, Nav2 목표 전부 성공.

| 회차 | 처방 QR → 인계 | 약국 구간 | 약국 → 대기실 | 탐색 | 외형 점수 |
|---|---|---|---|---|---|
| 1 | 203.4 s | 81.5 s | 42.9 s | obs_1 HOLD → obs_2 MATCH → 재확인 실패 → obs_2 HOLD → obs_3 MATCH → 재확인 MATCH → 인계 | 0.185/0.244 → 0.879 → (0.879) → 0.586 → 0.882 |
| 2 | 178.2 s | 81.4 s | 43.1 s | obs_1 HOLD → obs_2 MATCH → 재확인 MATCH → 인계 | 0.186/0.185 → 0.884 → 0.883 |

- 1회차 재확인 실패: 2.5 m 재확인 위치 (4.80, 8.34)에서 외형은 MATCH 0.879였지만 미션이 위치 없는 MATCH로 받아 `verify_failed:no_position`(깊이·TF 무효) 경로로 다시 탐색했다(`mission.py` `on_find_result`). 설계대로의 추가 관찰이며, 이유 문자열이 로그에 남지 않아 깊이 무효인지 TF 문제인지는 구분하지 못했다. 다시 탐색해 obs_3에서 찾은 뒤 정상 인계했고, 출발점 복귀 53.6 s.
- 약국 봉투 QR은 (9.0, 18.8) 정지 위치에서 두 회 모두 한 번에 읽혔다.

**`run_delivery_demo.sh` 수정 (이 브랜치)**

- 1회차에도 `ros2 topic echo /delivery/status`가 미션 노드보다 먼저 떠서 "does not appear to be published yet"로 끝났다(위 2026-11-23 기록과 같은 경쟁). 메시지 형식(`delivery_interfaces/msg/DeliveryStatus`)과 `transient_local`·`reliable` QoS를 주어 발행자가 없어도 구독하고 기다리게 했다.
- 1회차 정리 중 스크립트에 SIGTERM을 보내니 `trap cleanup EXIT`가 돌지 않아 launch 그룹(21개)이 남았다(수동으로 INT→TERM→KILL 정리). INT·TERM을 `exit`로 받아 EXIT 트랩이 돌게 했다.
- 2회차(수정 후): 미션 종료 약 5 s 뒤 스크립트가 스스로 끝나 `summary.txt`에 `state: done reason: virtual_handover`를 남기고, 남은 프로세스 0. 신호로 끊었을 때의 정리는 다시 시험하지 않았다.

**MPPI 전체 배송 1회 (2026-11-23, `main` 4479a1c, #34 포함)**

`bash scripts/sim/run_delivery_demo.sh layout:=hospital_lobby_layout.yaml controller:=mppi`. `controller_server`의 `FollowPath.plugin`이 `nav2_mppi_controller::MPPIController`인 것을 확인했다.

- 장면 성능(배송 중): RTF 1.00, `/camera/image` 9.9 Hz, `/scan` 9.9 Hz. RPP 1회차의 카메라 6.5–8.1 Hz보다 높지만 측정 시점이 달라 제어기 차이로 보지 않는다.
- 결과 `done virtual_handover`, 처방 QR → 인계 176.2 s. "Failed to make progress"·회복 동작 0회, Nav2 목표 6개 모두 성공.
- 구간: 약국 80.5 s, 약국 → 대기실 43.9 s, 재확인 접근 3.9 s, 인계 접근 7.1 s. 약국 봉투 QR 한 번에 판독(`decoded=1`).
- 탐색: obs_1 HOLD(0.195, 0.192) → obs_2 MATCH 0.882 → 2.5 m 재확인 MATCH 0.884 → 1.0 m 인계. 재확인 `no_position`은 나오지 않았다.
- 스크립트가 미션 종료 약 9 s 뒤 끝나 출발점 복귀 주행은 도중에 취소됐다(`Goal canceled`). 복귀 시간·위치 오차는 이 실행에서 재지 않았다. 남은 프로세스 0.

**MPPI 전체 배송 4회 추가 (2026-11-23, 같은 코드·명령, 연속 실행)**

위 1회와 합쳐 5회. 실행마다 새 `data_dir`과 격리 값, 끝날 때마다 남은 프로세스 0.

| 회차 | 결과 | 처방 QR → 인계 | 약국 구간 | 약국 → 대기실 | obs_1 HOLD | obs_2 MATCH | 재확인 MATCH |
|---|---|---|---|---|---|---|---|
| 1 | done | 176.2 s | 80.7 s | 43.9 s | 0.195, 0.192 | 0.882 | 0.884 |
| 2 | done | 177.4 s | 81.6 s | 43.9 s | 0.192, 0.186 | 0.878 | 0.883 |
| 3 | done | 177.9 s | 81.2 s | 43.4 s | 0.190, 0.190 | 0.882 | 0.873 |
| 4 | done | 176.5 s | 80.6 s | 43.7 s | 0.196, 0.194 | 0.880 | 0.885 |
| 5 | done | 178.2 s | 82.0 s | 44.2 s | 0.196, 0.190 | 0.882 | 0.885 |
| 평균 | 5/5 | 177.2 s (176.2–178.2) | 81.2 s | 43.8 s | | | |

(1회차 약국 구간을 위에서는 nav 목표 기준 80.5 s로 적었다. 이 표는 모두 미션 상태 전이 시각 기준이다.)

- 5회 모두 같은 경로: obs_1 HOLD → obs_2 MATCH → 2.5 m 재확인 MATCH(재확인 접근 1번) → 1.0 m 인계. 재확인 `no_position` 재탐색 0회.
- 5회 모두 "Failed to make progress" 0회, Nav2 목표 중단·실패 0회, 회복 동작(spin·backup) 실행 0회. 약국 봉투 QR 5회 모두 첫 판독에 성공(`decoded=1`).
- 처방 QR → 인계 시간 편차는 2.0 s 안이다.
- 5회 모두 스크립트가 미션 종료 직후 끝나 출발점 복귀 주행은 도중에 취소됐다(복귀 미측정).

| 제어기 | 회차 | 성공 | 처방 QR → 인계 | 약국 구간 | 약국 → 대기실 | 재확인 재탐색 |
|---|---|---|---|---|---|---|
| RPP | 2 | 2/2 | 203.4 / 178.2 s | 81.5 / 81.4 s | 42.9 / 43.1 s | 1 / 0 |
| MPPI | 5 | 5/5 | 평균 177.2 s | 평균 81.2 s | 평균 43.8 s | 0 |

**RPP 전체 배송 5회 (2026-11-24, `main` 76256e3, 코드는 4479a1c와 같음)**

위 RPP 2회는 #34 병합 전 코드였으므로, MPPI 5회와 같은 코드·명령(`controller:=rpp`)으로 연속 5회 다시 돌렸다. 실행마다 남은 프로세스 0.

| 회차 | 결과 | 처방 QR → 인계 | 약국 구간 | 약국 → 대기실 | 탐색 | 외형 점수 |
|---|---|---|---|---|---|---|
| 1 | done | 187.7 s | 80.7 s | 42.8 s | obs_1 HOLD → obs_2 MATCH → 재확인 실패 → obs_2 MATCH → 재확인 MATCH → 인계 | 0.185/0.188 → 0.883 → (0.881) → 0.542 HOLD, 0.812 → 0.874 |
| 2 | done | 174.5 s | 80.6 s | 42.2 s | obs_1 HOLD → obs_2 MATCH → 재확인 MATCH → 인계 | 0.185/0.188 → 0.883 → 0.880 |
| 3 | done | 175.5 s | 81.2 s | 42.3 s | 같음 | 0.180/0.202 → 0.882 → 0.890 |
| 4 | done | 178.1 s | 81.3 s | 43.2 s | 같음 | 0.185/0.186 → 0.881 → 0.879 |
| 5 | done | 175.2 s | 80.7 s | 42.7 s | 같음 | 0.187/0.187 → 0.883 → 0.882 |
| 평균 | 5/5 | 178.2 s (재탐색 없는 4회 175.8 s) | 80.9 s | 42.6 s | | |

- 5회 모두 "Failed to make progress"·Nav2 목표 중단·회복 동작 실행 0회, 약국 봉투 QR 첫 판독 성공.
- 1회차 재확인 실패는 앞 RPP 1회차와 같은 모양이다: 재확인 위치에서 외형은 MATCH(0.881)인데 위치 없는 MATCH로 처리돼 obs_2로 돌아갔고, 재확인 1번 더(+약 12 s) 뒤 정상 인계.
- 재확인 접근 목표 위치는 실패한 회차와 성공한 회차가 거의 같다(RPP 7회·MPPI 5회 모두 x 4.63–4.85, y 8.34–8.45). 그래서 원인은 목표 위치보다 제어기가 실제로 멈춘 위치·방향이나 그 순간의 깊이·TF일 가능성이 있다. 실제 정지 자세와 `no_position`의 세부 이유가 로그에 남지 않아 확인하지 못했다.

| 제어기 | 코드 | 회차 | 성공 | 처방 QR → 인계 평균 | 약국 구간 | 약국 → 대기실 | 재확인 재탐색 |
|---|---|---|---|---|---|---|---|
| RPP | 4479a1c | 5 | 5/5 | 178.2 s | 80.9 s | 42.6 s | 1/5 |
| MPPI | 4479a1c | 5 | 5/5 | 177.2 s | 81.2 s | 43.8 s | 0/5 |

- 재탐색이 없는 회차끼리는 RPP가 약 1.4 s 빠르다(175.8 vs 177.2 s). 주로 약국 → 대기실 구간 차이(약 1.2 s)다.
- 재확인 재탐색은 RPP에서만 나왔다(앞 2회 포함 7회 중 2회, MPPI 5회 중 0회). 횟수가 적어 제어기 차이라고 단정하지 않는다. (아래 복귀 검증 6회에서 MPPI에도 1회 나왔다.)

**출발점 복귀까지 검증 (2026-11-24, 브랜치 `fix/demo-wait-return-home`)**

지금까지의 로비 월드 실행은 스크립트가 미션 종료 직후 끝나 복귀 주행이 취소됐다(RPP 첫 1회만 수동 정리 전에 복귀를 마쳐 53.6 s를 기록). 미션 노드는 종료 뒤의 주행 결과를 로그에 남기지 않는다(`on_nav_result`가 `stale_nav_result`로 무시). 그래서 `run_delivery_demo.sh`가 마지막 `return_home` 주행 뒤 `bt_navigator` 결과 줄을 `RETURN_TIMEOUT`(기본 180 s)까지 기다리고, 복귀 시간과 AMCL 위치(목표까지 거리)를 `summary.txt`에 남기게 했다. 지난 로그로 파싱을 확인(53.6 s 재현)한 뒤, 같은 코드(`main` 72a3e1f)로 MPPI 3회·RPP 3회를 연속 실행했다.

| 제어기 | 회차 | 결과 | 처방 QR → 인계 | 재확인 재탐색 | 복귀 | 복귀 시간 | 복귀 AMCL | 목표까지 |
|---|---|---|---|---|---|---|---|---|
| MPPI | 1 | done | 179.1 s | 0 | succeeded | 52.6 s | (1.05, 2.87) | 0.136 m |
| MPPI | 2 | done | 223.8 s | 1 | succeeded | 53.1 s | (1.04, 2.96) | 0.056 m |
| MPPI | 3 | done | 177.6 s | 0 | succeeded | 53.0 s | (1.02, 2.93) | 0.073 m |
| RPP | 1 | done | 190.2 s | 1 | succeeded | 52.3 s | (1.13, 3.00) | 0.127 m |
| RPP | 2 | done | 176.6 s | 0 | succeeded | 52.6 s | (1.08, 2.99) | 0.083 m |
| RPP | 3 | done | 189.8 s | 1 | succeeded | 52.5 s | (1.12, 3.02) | 0.127 m |

- 6회 모두 배송 `done`과 출발점 복귀 성공. 복귀 시간 52.3–53.1 s, AMCL 기준 목표(1.00, 3.00)까지 0.056–0.136 m(도착 허용 0.15 m 안). 스크립트는 복귀 뒤 스스로 끝났고 남은 프로세스 0.
- 복귀 AMCL 값은 AMCL이 일정 거리·각도를 움직여야 갱신되므로 도착 순간보다 조금 이전의 추정일 수 있다(`transient_local`로 마지막 값을 읽음). 정지 정확도 비교에는 쓰지 않는다.
- MPPI 2회차: 재확인에서 외형 MATCH(0.881)인데 위치 없는 MATCH로 재탐색했다. MPPI에서 처음 나온 `no_position`이다. 재확인 위치 (4.73, 8.41)에서 obs_2 (4.50, 8.00)로 되돌아가는 주행 중 "Failed to make progress" 1회가 나왔지만, 회복 동작 없이 약 4 s 뒤 도착했다. 이 회차만 처방 QR → 인계가 길다(223.8 s).
- 재확인 `no_position` 재탐색 누적(로비 월드): RPP 10회 중 4회, MPPI 8회 중 1회. 제어기와 관계가 있어 보이지만 원인이 로그에 없어 단정하지 않는다.

**미확인**

- 회전한 접수대 메시 방향, 행인 모델 표시(headless 실행이라 화면을 보지 않았다).
- 재확인 `no_position`의 원인(깊이 무효/TF/정지 자세) 구분. 확인하려면 재확인 순간의 로봇 자세와 `target_navigation`의 실패 이유를 로그에 남겨야 한다. 로비 월드에서 18회 중 5회 나와 재현은 쉽다. → 원인(RGB·깊이 프레임 불일치, TF 수신 막힘)과 수정은 아래 2026-11-27~28 기록.
- 행인 근처 회피(경로가 행인 옆을 지났는지 확인하지 않았다). 정지 인물 위치가 고정이라 모든 회차가 같은 장면이다.
- 수정한 스크립트의 신호(INT·TERM) 정리 경로는 다시 시험하지 않았다.

## MPPI 목표 앞 정지 원인과 수정 — 2026-11-23

- 증상(2026-11-22 비교): MPPI 5바퀴 중 목표 15개 가운데 7개에서 "Failed to make progress" 뒤 회복 동작(회전·대기·후진)으로 도착, 바퀴당 282.4 s(RPP 109.4 s).
- 위치 확인: MPPI 2바퀴를 돌리며 `/amcl_pose`·`/odom`·`/cmd_vel`을 0.2 s마다 기록하고 진행 실패 시각과 맞췄다. 25회 모두 목표 바로 옆이었다.

| 목표 | 멈춘 위치 | 목표까지 | 목표 방향(로봇 기준) | 방향 차이 |
|---|---|---|---|---|
| 약국 (10.60, 7.10) | (10.41, 7.06), (10.45, 7.24) | 0.19–0.21 m | 오른쪽 0.15–0.19 m | 0.04 rad |
| 대기실 (3.25, 4.00) | (3.09, 3.93), (3.13, 4.14) | 0.18–0.19 m | 오른쪽 0.11–0.15 m | 0.12–0.18 rad |
| 출발점 (0.50, 1.50) | (0.70, 1.55) | 0.21 m | 뒤 0.20 m | 0.08 rad |

  속도 명령은 0이었고, 가장 가까운 벽까지 0.9–1.2 m라 장애물 비용 때문은 아니다. 그림: `docs/figures/mppi_stuck_before.png`.
- 원인: Nav2 MPPI는 목표 0.5 m 안에서 경로 관련 critic(PathAlign·PathAngle·PreferForward)을 끄고 GoalCritic·GoalAngleCritic에 맡긴다. GoalAngleCritic의 `threshold_to_consider` 0.5 m 안에서는 목표 방향과 다른 방향을 벌점으로 주므로, 차동 구동 로봇이 목표 방향을 이미 맞춘 채 목표가 옆에 0.15–0.2 m 있으면 돌아서 다가가는 궤적보다 서 있는 쪽이 싸진다(`vx_min` 0으로 후진도 없음). 도착 판정 `xy_goal_tolerance`는 0.15 m라 그 자리에서는 도착이 아니다.
- 참고 자료: Nav2 Jazzy MPPI 설정 문서(critic별 `threshold_to_consider`와 0.5 m에서 goal critic으로 넘기는 구조), navigation2 이슈 #5375(차동 구동이 목표 근처 옆 오차를 못 고쳐 후진·실패 반복, 해결 기록 없음).
- 수정(`hospital_bringup/config/nav2_mppi.yaml`): `GoalAngleCritic.threshold_to_consider` 0.5 → 0.15(도착 허용 거리와 같게). 위치를 먼저 맞추고 0.15 m 안에서 방향을 맞춘다. 도착 허용 거리·다른 critic·`vx_min`은 그대로.
- 확인(서버, 같은 조건 5바퀴): MPPI 15/15, 진행 실패 0회, 바퀴당 109.9 s(RPP 109.4 s). 위치 오차 평균 대기실 0.047 / 약국 0.065 / 출발점 0.049 m(RPP 0.138 / 0.131 / 0.108 m). 2바퀴 사전 시험도 진행 실패 0회.
- 미확인: 사람이 있는 대기실 접근(배송 데모)에서 MPPI 사용, 동적 장애물, 제어 연산 시간.

## 피드백 전 시연: MPPI 배송·조제 시간 초과·약국 QR 위치 — 2026-11-23

서버 Gazebo(`main` d7268f8 기반 브랜치 `docs/prefeedback-demos`), 실행마다 새 `data_dir`, `ROS_DOMAIN_ID`·`GZ_PARTITION` 격리, 띄운 프로세스 그룹만 정리(남은 프로세스 0). 시간은 미션 로그 시각(실제 시간) 기준, 주행 바퀴는 시뮬레이션 시간.

**1. RPP 전체 배송 1회 (기본 설정)**: `done virtual_handover`, 처방 QR → 인계 133.5 s, 인계 36.5 s 뒤 출발점 도착. obs_1 HOLD(최고 0.204, 0.186) → obs_2 MATCH 0.892 → 2.5 m 재확인 MATCH 0.900 → 1.0 m 인계.

**2. MPPI 전체 배송 — 약국 봉투 QR 실패와 수정**

| 회차 | 설정 | 결과 | 약국 도착 자세 (AMCL) |
|---|---|---|---|
| 1 | 기존 (`yaw_goal_tolerance` 0.25, 약국 목표 (10.6, 7.1)) | `failed bag_unreadable:unreadable:no_qr` | 기록 없음 |
| 2 | 같음 (진단 기록 추가) | 같은 실패 | 방향 약 1.21–1.31 rad (목표 1.571), 회전 중(0.375 rad/s) 도착 판정 |
| 3 | `yaw_goal_tolerance` 0.1 | 같은 실패 | (10.60, 7.13), 방향 1.48 rad |
| 4 | 0.1 + 약국 목표 (10.6, 6.9) | `done virtual_handover` | QR 전체가 보임 |

- 원인: 스캔 순간 프레임(0.05–0.08 s 전, 오래된 프레임 아님)에서 봉투 QR이 잘렸다. 2회차는 방향 오차로 왼쪽이, 3회차는 방향은 맞았지만 MPPI가 목표에 정확히 서서 QR 판(y = 7.98)까지 0.85 m라 아래쪽이 화면 밖으로 나갔다(카메라 640×480, 수평 시야 60°). 그림: `figures/mppi_pharmacy_qr.png`.
- RPP가 지금까지 통과한 이유: 목표 0.1 m 앞에 멈췄다(조제 시간 초과 시연에서 (10.52, 6.99), 방향 오차 0.26 rad). 거리가 멀어 방향이 틀어져도 QR이 화면 안에 들어왔다. 즉 약국 정지 위치가 카메라 기준으로 너무 가까웠고, RPP의 정지 오차가 이를 가리고 있었다.
- 미션은 봉투 판독 3회를 0.2 s 안에 같은 장면에 대해 시도한다(재시도 사이에 이동·지연 없음). 이번 수정은 이를 바꾸지 않았다.
- 수정: `hospital_sim/config/hospital_layout.yaml` 약국 목표 (10.6, 7.1) → (10.6, 6.9)(QR 판까지 약 1.1 m), `hospital_bringup/config/nav2_mppi.yaml` `yaw_goal_tolerance` 0.25 → 0.1. RPP 설정은 그대로.
- 4회차 MPPI: 처방 QR → 인계 134.0 s. obs_1 HOLD(0.194, 0.198) → obs_2 MATCH 0.891 → 2.5 m 재확인 접근 4.6 s, MATCH 0.897 → 1.0 m 인계 접근 7.2 s → 인계 37.4 s 뒤 출발점(AMCL 0.05 m 안). "Failed to make progress"·회복 동작 0회.
- 같은 설정의 RPP 1회: `done`, 134.2 s, 재확인 접근 7.2 s, 인계 접근 7.3 s, 인계 36.3 s 뒤 출발점(0.11 m 안), 진행 실패 0회. 외형 점수 HOLD 0.19 → MATCH 0.892 → 0.889.

**3. 조제 시간 초과 실패 경로**

- 조제 요청은 약국으로 출발할 때 나가고 약국까지 약 51 s가 걸려, 기본 조제 시간 20 s로는 도착 시 이미 준비 완료다. 매개변수는 노드 시작 때만 읽으므로 실행 중 `ros2 param set`으로는 바꿀 수 없다. 그래서 `delivery_demo.launch.py`에 launch 인자 `prep_time_s`(가상 약국, 기본 20)와 `prep_timeout_s`(미션 대기 한도, 기본 120)를 추가했다(노드 코드 수정 없음, 기본값은 기존과 같음).
- 실행: `ros2 launch hospital_bringup delivery_demo.launch.py prep_time_s:=600.0 prep_timeout_s:=30.0` 후 `/delivery/start` (RPP).
- 결과: `wait_ready` 진입 뒤 시뮬레이션 30.0 s에 `failed preparation_timeout`, 곧바로 `return_home`, 55 s 뒤 출발점 도착(AMCL (0.57, 1.58), 0.11 m). DB `deliveries` 상태 `failed`/`preparation_timeout`, 이벤트 5건(registered → register_appearance → to_pharmacy → wait_ready → failed).

**4. 약국 목표 변경 뒤 주행 5바퀴 다시 측정** (`hospital.launch.py` + `nav2.launch.py controller:=…`, `experiment_runner.py --laps 5`, real-time factor 0.98)

| 구간 | RPP 시간 평균 (최대) | MPPI 시간 평균 (최대) | 위치 오차 RPP / MPPI |
|---|---|---|---|
| 출발점 → 대기실 | 16.7 s (17.1) | 17.0 s (17.2) | 0.14 / 0.04 m |
| 대기실 → 약국 | 37.6 s (38.0) | 38.2 s (38.5) | 0.14 / 0.05 m |
| 약국 → 출발점 | 53.9 s (54.0) | 54.5 s (54.9) | 0.10 / 0.05 m |
| 한 바퀴 | 108.2 s, 24.8 m | 109.7 s, 25.6 m | |

- 두 제어기 모두 15/15 성공, "Failed to make progress" 0회. yaw 허용치를 0.1로 줄인 MPPI가 목표 앞에서 다시 멈추는 일은 없었다.
- 기록된 방향 오차(RPP 평균 0.32–0.37, MPPI 0.17–0.20 rad)가 도착 허용치보다 크다. 실험 기록은 AMCL 추정 자세를 쓰는데 AMCL은 일정 거리·각도를 움직여야 갱신되므로 도착 순간의 값이 아닐 수 있다. 방향 정확도 비교에는 쓰지 않는다.
- 원시 CSV: Git 제외 경로 `results/nav/ctrl_20261123-pharmacy69/{rpp,mppi}.csv`. 그림 `figures/nav_rpp_mppi.png`를 이 결과로 다시 그렸다.

**검토했지만 적용하지 않은 대안** (원인이 정지 거리였으므로)

- Nav2 RotationShimController + `rotate_to_goal_heading: true`: xy 허용치에 들어오면 제자리에서 목표 방향으로 회전([설정 문서](https://docs.nav2.org/configuration/packages/configuring-rotation-shim-controller.html), [navigation2 PR #4332](https://github.com/ros-navigation/navigation2/pull/4332)). 서버의 `ros-jazzy-nav2-rotation-shim-controller` 1.3.13에 해당 매개변수가 있다. 출발 시에도 제자리 회전이 들어가므로 주행 시간 재측정이 필요하다.
- PathAlign·PathAngle·PathFollow critic의 `threshold_to_consider`를 도착 허용 거리에 맞추기: [atinfinity/kachaka_isaac_sim PR #74](https://github.com/atinfinity/kachaka_isaac_sim/pull/74)(후진 불가 로봇이 목표 앞에서 멈추던 문제를 GoalAngle·PathAlign·PathAngle·PathFollow 0.5 → 0.25로 해결). 우리는 GoalAngle만 0.15로 바꿨고 현재 진행 실패는 없다.
- 도착 허용치 참고: [SimpleGoalChecker 문서](https://docs.nav2.org/configuration/packages/nav2_controller-plugins/simple_goal_checker.html)의 기본 yaw 0.25 rad. Nav2 기본 설정(`nav2_bringup/params/nav2_params.yaml`)은 MPPI에 `vx_min` -0.35(후진 허용)를 쓰고, 우리는 0.0.
- 관련 상류 이슈: [navigation2 #5375](https://github.com/ros-navigation/navigation2/issues/5375)(차동 구동이 목표 근처 옆 오차를 못 고침).

**시험 중 발견한 점**

- `run_delivery_demo.sh`의 `ros2 topic echo /delivery/status`가 미션 노드보다 먼저 시작되면 "topic does not appear to be published yet"로 바로 끝나, 미션이 끝나도 스크립트가 `TIMEOUT`(900 s)까지 기다린다(이번 2회). 미션 결과는 launch 로그로 확인했고 launch 그룹을 SIGINT로 정리했다. 스크립트는 고치지 않았다(아래 미확인).
- 02:05 서버가 크래시 후 재부팅됐다. 직전 1분간 커널에 nouveau `gr: TRAP_MP_EXEC ... [TIMEOUT]`·`PGRAPH TLB flush idle timeout fail`이 590회(채널 `gnome-shell`). 00:31에도 같은 크래시가 있었다. 시뮬레이션은 headless·소프트웨어 렌더링이라 GPU를 직접 쓰지 않지만, CPU 부하와의 관계는 확인하지 못했다. 진행 중이던 MPPI 바퀴 측정을 처음부터 다시 했다.

**미확인**

- 수정 설정의 배송 데모는 제어기당 1회뿐이다(성공률 미측정). 약국 목표 변경이 RPP 10회 성공률에 주는 영향도 다시 재지 않았다.
- 약국 노드가 취소를 로그에 남기지 않아, 시간 초과 뒤 `CancelPreparation`이 약국에서 처리됐는지 로그로 확인하지 못했다.
- 봉투 QR 판독 재시도 간격·자세 보정. (`run_delivery_demo.sh` 상태 구독 경쟁은 `feat/hospital-lobby-world`에서 고쳤다: 위 로비형 병원 월드 기록.)
- 사람이 움직이는 장면에서의 MPPI, 제어 연산 시간.

## 약국 목표 변경 뒤 RPP 전체 배송 10회 — 2026-11-23

**조건**: `main` 4a4fe37(약국 목표 (10.6, 6.9)), RPP, 기본 탐색 전략(fixed), 실행마다 새 `data_dir`·격리된 `ROS_DOMAIN_ID`/`GZ_PARTITION`, 띄운 프로세스 그룹만 정리. 실행기는 `run_delivery_demo.sh`와 같은 흐름에 상태 구독 재시도만 더한 로컬 복사본(Git 제외). launch 뒤 `/delivery/start`까지 대기는 1–3회 75 s, 4–10회 45 s(미션은 Nav2 활성화를 스스로 기다리므로 결과에는 영향 없음). 서버 load average 10 안팎.

| 결과 | 횟수 | 처방 QR → 인계 | 비고 |
|---|---|---|---|
| `done` (`virtual_handover`) | 9 / 10 | 130.7–135.7 s (7회), 151.3·151.8 s (2회) | 인계 뒤 36.4–37.4 s에 출발점 도착 |
| `failed` | 1 / 10 | 19.6 s | 5회차 `nav_failed:pharmacy:status=6` |

- 성공 9회 모두 obs_1 HOLD(최고 0.183–0.210) → obs_2 MATCH(0.889–0.896) → 2.5 m 재확인 MATCH(0.889–0.900) → 1.0 m 인계. 약국 봉투 QR 판독 실패 0회.
- 이전 위치((10.6, 7.1), 2026-11-22)의 10회는 9회 성공 144.9–146.2 s였다. 이번에 시간이 짧은 것은 `/delivery/start` 시각부터 잰 값이라 Nav2 대기가 빠진 차이도 섞여 있어, 약국 위치 변경의 효과로 해석하지 않는다.
- **Nav2 시작 단계 문제 3/10 (감시 노드 개입이 있는 전체 데모를 처음 관찰)**
  - 9·10회차: `map_server` change_state 응답 유실("failed to send response ... (timeout)"). 45 s 뒤 감시 노드가 `map_server`·`amcl`을 직접 activate("localization: all active"), 3 s 뒤 미션이 Nav2 준비를 확인하고 정상 진행해 `done`. 대기 약 20 s만큼 미션 시간이 길다(151 s).
  - 5회차: `controller_server` change_state 응답 유실. 감시 노드가 `controller_server`·`planner_server`·`behavior_server`·`bt_navigator`를 차례로 켜 `bt_navigator`가 active가 됐지만, 미션이 그 직후 보낸 약국 목표가 "Initial robot pose is not available"(TF "extrapolation into the past")로 바로 중단됐다. 재시도도 0.1 s 뒤 같은 이유로 중단되어 미션이 실패했다. 이어서 보낸 출발점 복귀 목표도 같은 오류였고, 로봇은 출발점에서 움직이지 않았다.
  - 즉 감시 노드 복구 자체는 세 번 모두 동작했다. 남은 구멍은 미션이 `bt_navigator` active만 보고 바로 목표를 보내는 것이다. 주행 그룹이 늦게 켜진 직후에는 로봇 위치 TF가 아직 맞지 않을 수 있다.
- 응답 유실 빈도가 이전 측정(1/10)보다 높다. 이번에는 서버 부하가 높았지만(load average 10 안팎) 관계는 확인하지 못했다.

**미확인 / 다음 후보**

- 미션의 Nav2 준비 판단에 위치(TF `map→base_link`) 확인을 더하거나, "Initial robot pose is not available"로 중단되면 지연 뒤 재시도하는 수정(코드 변경, 아직 안 함).
- change_state 응답 유실 빈도와 서버 부하의 관계.

## 늦게 켜진 Nav2에 바로 보낸 목표 중단 수정 — 2026-11-23

- 증상(앞 절 10회 중 5회차): 감시 노드가 `bt_navigator`를 configure→activate한 지 0.36 s 뒤 미션 목표가 도착해 "Initial robot pose is not available"로 중단됐다. TF 오류는 "Requested time 62.118 but the earliest data is at time 62.800 (base_link → map)"였다.
- 원인: AMCL은 `map→odom`을 `transform_tolerance`(1.0 s)만큼 앞선 시각으로 발행한다. 막 configure된 `bt_navigator`의 TF 버퍼에는 그 뒤 시각의 데이터만 있어 약 1 s 동안 현재 시각의 로봇 위치를 찾지 못한다. 수명주기 관리자는 configure와 activate 사이에 약 2.6 s를 두어 드러나지 않았고, 감시 노드는 노드를 차례로 바로 켜 0.16 s 만에 activate했다.
- 재현(서버, `hospital.launch.py` + `nav2.launch.py`, RPP, 로컬 스크립트):
  - 관리자 RESET → STARTUP 뒤 바로 목표: 4/4 성공.
  - 관리자 RESET 뒤 감시 노드처럼 `controller_server`→`planner_server`→`behavior_server`→`bt_navigator`를 직접 configure·activate하고 바로 목표: 2/2 중단(status 6, "Initial robot pose is not available").
  - 같은 방식에서 3 s 뒤 목표: 2/2 성공.
- 수정(`delivery_mission/mission_node.py`): 미션이 Nav2를 기다리는 동안 `bt_navigator`가 active가 아니거나 action server·상태 서비스가 없는 것을 한 번이라도 봤다면, active 확인 뒤 `nav2_settle_s`(기본 3.0 s)를 기다렸다가 목표를 보낸다. 첫 확인에서 이미 active였던 경우(평소 실행)는 기다리지 않는다.
- 확인(서버 Gazebo 전체 배송, RPP):
  - `/delivery/start` 뒤 Nav2 주행 그룹을 감시 노드 방식으로 켠 경우: "nav#1 Nav2 ready, settling 3.0 s" 뒤 진행해 `done`, 위치 TF 오류 0회. 2.5 m 재확인에서 MATCH(0.899)였지만 위치가 없어 관찰 지점으로 돌아간 뒤 다시 접근했다(기존 설계 동작).
  - 평소 실행 1회: 대기 없이 "Nav2 ready", `done` 131.2 s.
  - `colcon test --packages-select delivery_mission`: 35 tests, 0 failures(노드 코드는 단위 테스트 대상 아님).
- 미확인: 감시 노드가 Nav2를 켠 직후(미션 시작 전) `/delivery/start`가 들어오면 첫 확인에서 이미 active라 기다리지 않는다. 그 사이가 1 s 미만이면 같은 오류가 날 수 있다. 실제 응답 유실 상황에서 이 수정을 거친 전체 데모는 아직 없다(유실 빈도 약 1–3/10).

## 재확인 `no_position` 원인 로그 추가 — 2026-11-24

로비 월드 RPP 7회 중 2회에서 2.5 m 재확인 때 외형은 MATCH인데 위치가 없어(`no_position`) 다시 탐색했지만, 깊이/TF/정지 자세 중 무엇 때문인지 로그에 남지 않았다(위 로비 월드 기록 "미확인"). 원인은 두 곳에서 이유가 버려진 것이었다.

- `appearance_node`는 `_locate()`에서 `TargetObservation.reason`(예: `too_few_samples`, `rgb_depth_not_synchronized`, `tf_unavailable:...`)을 채우지만, `find` 로그는 위치 계산 전에 찍혀 그 이유가 로그에 없었다.
- `mission_node`는 위치가 무효면 관측을 `None`으로 바꾸면서 `observation.reason`을 버렸고, 미션 코어는 재탐색(`_approach_lost`)할 때 원인 문자열을 상태에 남기지 않았다.

**수정**

- `appearance_node`: MATCH마다 `locate <id>: ok pos=(x,y) depth=… samples=… bbox=[…] cam=(x,y,yaw)` 또는 `locate <id>: no_position reason=… samples=… bbox=[…] cam=(…)`(WARN)을 남긴다. `cam`은 그 순간 카메라 프레임의 `map` 기준 최신 TF 자세(로그 전용)다.
- `mission_node`: MATCH인데 위치가 무효면 이유를 `no_position:<observation.reason>`으로 넘긴다.
- 미션 코어: 재탐색 상태 이유에 원인을 붙인다. 예: `search_move point=obs_2 round=0 after=verify_failed:no_position:too_few_samples`. 관찰 단계의 위치 없는 MATCH도 `no_position:<이유>`로 다음 지점에 넘긴다(전에는 `ok`가 넘어갔다).
- `run_delivery_demo.sh` 요약의 외형 비교 절에 `locate` 줄을 넣었다.
- 단위 테스트 1개 추가, 기존 위치 없는 MATCH 테스트에 상태 이유 확인 추가. `delivery_mission`·`patient_perception` 테스트 65개 통과.

**서버 확인 (RPP 로비 월드 1회, 이 브랜치)**

`bash scripts/sim/run_delivery_demo.sh layout:=hospital_lobby_layout.yaml controller:=rpp` → `done virtual_handover`, 처방 QR → 인계 약 176 s, "Failed to make progress" 0회, 남은 프로세스 0. 새 로그:

```
locate …: ok pos=(5.39,10.82) depth=2.87m samples=3120 bbox=[304,96,402,437] cam=(4.40,8.12,-0.22rad)   # obs_2
locate …: ok pos=(5.40,10.79) depth=2.44m samples=4356 bbox=[160,71,276,474] cam=(4.67,8.42,-0.44rad)   # 2.5 m 재확인
```

- 이번 회차는 `no_position`이 나오지 않아 실패 쪽 로그(`locate … no_position reason=…`)와 `after=verify_failed:…` 상태 이유는 서버에서 아직 보지 못했다(단위 테스트로만 확인). 원인 구분은 이 로그로 다음 반복 실행에서 한다.
- 대상 위치 추정은 두 관측에서 3 cm 안으로 같았다. 재확인 때 카메라 방향은 -0.44 rad였고 사람이 화면 왼쪽(bbox x 160–276)에 있었다.

## 재확인 `no_position` 원인과 수정, 첫 주행 목표 수락 시간 초과 — 2026-11-27~28

브랜치 `fix/verify-no-position`(`main` 0d192d6 기반, #40 원인 로그 포함). 로비 월드, `run_delivery_demo.sh layout:=hospital_lobby_layout.yaml controller:=…`, 실행마다 새 `data_dir`·격리 값, 남은 프로세스 0. 원시 출력은 Git 제외 경로 `data/runtime/nopos_probe/`.

**원인 1: 최신 RGB와 최신 깊이가 다른 프레임 (`rgb_depth_not_synchronized`)**

- #40 로그로 처음 잡힌 원인(2026-11-24 RPP, obs_2 관찰): `locate …: no_position reason=rgb_depth_not_synchronized samples=0`. 1 s 뒤 같은 지점 재관찰에서 위치를 얻었다. 재확인은 관찰이 1번뿐이라 같은 일이 나면 바로 재탐색한다.
- 측정: 배송 1회 동안 `/camera/image`·`/camera/depth_image`의 각 최신 메시지 시각을 0.137 s마다 비교(`appearance_node`와 같은 방식). 표본 1096개 중 231개(21.1 %)에서 차이가 0.05 s(`max_rgb_depth_dt_s`)를 넘었다. 차이 분포: 0.0 s 865, ±0.1 s 203, ±0.2 s 22, 0.3–0.4 s 6. RGB가 새것 125, 깊이가 새것 106. 한 프레임의 두 영상 중 깊이가 늘 먼저 왔다(1223프레임). RGB-D 센서(`rgbd_camera`, 10 Hz)는 두 영상에 같은 시각을 붙이지만 토픽이 따로라, 각 토픽의 최신 메시지를 짝지으면 다른 프레임이 섞인다. 재확인 실패율(로비 월드 18회 중 5회, 약 28 %)과 비슷하다.
- 수정(`patient_perception/appearance_node.py`, `target_navigation/core/depth.py`): 최근 RGB·깊이를 8프레임씩 보관하고, `find`에서 시각 차가 0.05 s 안인 짝이 있는 가장 새 RGB 프레임으로 검출과 위치 계산을 한다(`newest_synced_pair`, ROS 무관 단위 테스트). 짝이 없으면 예전처럼 최신 RGB와 최신 깊이를 쓰고 거부 이유를 남긴다. `locate` 로그에 `pair=synced|latest`.

**원인 2: 서비스 콜백 안의 TF 대기가 TF를 받지 못함 (`tf_unavailable`)**

- 원인 1 수정 뒤 10회 중 1회(MPPI) 재확인에서 `no_position:tf_unavailable: Lookup would require extrapolation into the future. Requested time 207.300 but the latest data is at time 207.298`. 영상보다 최신 TF가 2 ms 늦었고, `tf_timeout_s` 0.3 s를 기다린 뒤 실패했다(`find` → `locate` 308 ms, 다른 위치 계산은 1–3 ms).
- `TransformListener`의 기본값 `spin_thread=False`에서는 TF 구독을 노드의 실행기가 처리한다. `_locate`는 `find` 서비스 콜백 안에서 기다리므로 그동안 실행기가 막혀 새 TF가 들어오지 않는다. rclpy `Buffer` 소스와 [Robotics StackExchange 398316](https://answers.ros.org/question/398316/)도 콜백 안 블로킹 조회가 TF 수신을 막는다고 적고 있다.
- 수정: `TransformListener(self.tf_buffer, self, spin_thread=True)`. `approach_planner_node`는 기다리지 않고 최신 TF(`Time()`)만 조회해 바꾸지 않았다.

**원인 3(별건): 첫 주행 목표 수락 시간 초과로 배송 실패**

- 2026-11-24 RPP 1회: 약국 주행 시작 1 s 뒤 `Timed out while waiting for action server to acknowledge goal request for follow_path` → `Goal failed`. 같은 시각 `controller_server` 루프 3.98 Hz(목표 10 Hz). 미션이 곧바로 다시 보낸 목표도 50 ms 만에 같은 이유로 실패해 `failed nav_failed:pharmacy:status=6`(이후 복귀는 성공).
- Jazzy `BtActionNode`는 틱마다 최대 `bt_loop_duration`/2(5 ms)만 기다리고, 합계가 `default_server_timeout`(20 ms, Nav2 기본값)을 넘으면 실패한다(`/opt/ros/jazzy/include/nav2_behavior_tree/bt_action_node.hpp`). 참고: [navigation2 #4278](https://github.com/ros-navigation/navigation2/issues/4278)(같은 경고, 100 ms에서도 간헐 발생 보고), [navigation2 PR #2320](https://github.com/ros-navigation/navigation2/pull/2320)(이 값을 매개변수로 노출), [BT Navigator 설정 문서](https://docs.nav2.org/configuration/packages/configuring-bt-navigator.html).
- 수정: `default_server_timeout` 20 → 100 ms(rpp·mppi·dwb). 미션의 주행 재시도는 2 s 뒤에 보낸다(`MissionConfig.nav_retry_delay_s`, `Navigate.delay_s`, `mission_node`가 벽시계로 기다리고 그 사이 새 목표가 오면 버림, 단위 테스트 1개).

**확인**

| 단계 | 회차 | 배송 | 복귀 | 위치 계산 | `no_position` | 재확인 재탐색 |
|---|---|---|---|---|---|---|
| 수정 전(로비 월드 누적) | 18 | 18/18 | — | — | — | 5 (RPP 4/10, MPPI 1/8) |
| 원인 1 수정 | 10 (RPP 5, MPPI 5) | 10/10 | 10/10 | 20회 모두 `pair=synced` | 1 (`tf_unavailable`) | 1 (MPPI) |
| 원인 1·2 수정 | 6 (RPP 3, MPPI 3) | 6/6 | 6/6 | 12회 모두 `pair=synced`, 1–2 ms | 0 | 0 |

- 16회 모두 "목표 수락 시간 초과" 0회, 주행 재시도 0회. 재탐색 없는 15회의 처방 QR → 인계 175.8–183.5 s(평균 177.6 s), 복귀 52.2–53.3 s, AMCL 기준 출발점까지 0.048–0.157 m.
- 원인 1 수정 뒤 10회차 MPPI에서 재탐색 중 "Failed to make progress" 1회(재확인 위치 → obs_2 되돌아가기, 회복 동작 없이 도착). 앞 MPPI 사례와 같은 구간이다.
- 단위 테스트: `delivery_mission`·`hospital_sim`·`target_navigation`·`patient_perception` 108개 통과.
- 각 실행 끝의 `appearance_node` 등 Traceback(`RCLError: … rcl_shutdown() was called`)은 SIGINT 정리 때 나며 수정 전에도 같았다.
- 서버 중단 2회: 2026-11-24 03:16 시스템 절전(`systemd-logind: The system will suspend now!`, 원인 로그 없음, 깨어나지 못함), 2026-11-27 02:24 nouveau `TRAP_MP_EXEC … [TIMEOUT]`(채널 `gnome-shell`) 뒤 다운. 각각 진행 중이던 1회를 버리고 다시 돌렸다.

**미확인**

- 원인 2 수정의 효과는 6회(위치 계산 12번)뿐이다. 수정 전 TF 실패는 위치 계산 약 20번에 1번이라 횟수로는 아직 입증되지 않았다.
- 원인 3: 목표 수락 시간 초과가 원래 약 30회에 1회라 16회 무발생으로는 효과를 말할 수 없다. 2 s 뒤 재시도 경로는 서버에서 실행되지 않았다(단위 테스트만).
- 짝이 맞는 프레임이 없을 때(`pair=latest`)는 16회에서 나오지 않았다.

## TurtleBot 4 로봇 옵션 — 2026-11-27

TurtleBot 3 대신 TurtleBot 4를 고른 이유: OAK-D(RGB-D)가 기본 센서이고 ROS 2 Jazzy·Gazebo Harmonic 공식 시뮬레이터가 있다. 기존 `delivery_bot`은 기본값으로 두고 `robot:=turtlebot4`를 추가했다. 자세한 표와 설치 방법은 `ros2_ws/src/hospital_sim/README.md` "로봇 선택".

**현재 상태 (2026-11-30 기준 요약)**: 서버에서 스폰 자세, DiffDrive 속도 한계, 800x600 렌더링 주기(8.3 Hz)와 RTF(0.97), 카메라 TF, 낮은 시점의 사람 검출·QR 판독·`locate`, Nav2(RPP) 주행을 확인했다. 수정 뒤 TB4 로비 2회, TB4 소형 1회, `delivery_bot` 로비 1회 전체 배송이 모두 `done`이다. 이 절 맨 아래 "남은 것" 세 가지(MPPI/DWB, #44를 합친 뒤 TB4 재실행, 기울기 변경 시 QR 판독)는 아래 "TurtleBot 4 남은 확인" 절(2026-11-30)에서 확인했다. 아래 중간 단계의 "미검증"·"남은 것"은 작성 당시 기록이다.

**구현**

- `hospital_sim/config/robots.yaml`: 로봇 프로필(모델, 브리지, Nav2 덮어쓰기, `footprint_radius`, 라이다·카메라 자세). `hospital.launch.py`·`nav2.launch.py`·`delivery_demo.launch.py`에 `robot` 인자(`delivery_bot`|`turtlebot4`, 기본 `delivery_bot`)를 추가했다. 기본 실행의 스폰·브리지·TF 값은 이전과 같다.
- `models/turtlebot4/model.sdf`: TurtleBot 4 Standard 치수 모델(Create 3 바퀴 간격 0.233 m, 반지름 0.03575 m, 최고 0.306 m/s, RPLIDAR `rplidar_link` 높이 0.193 m, OAK-D `oakd_rgb_camera_frame` (-0.0596, 0, 0.2435)). 공식 패키지에 의존하지 않는다.
- `config/turtlebot4_bridge.yaml`: Gazebo `/oakd/rgb/preview/{image,depth_image,camera_info}`, `/model/turtlebot4/tf`를 기존 ROS 토픽(`/camera/*`, `/tf`)으로 연결한다. 인식·QR·접근·미션 노드는 바꾸지 않았다. 위치는 depth 헤더의 `frame_id`(`oakd_rgb_camera_optical_frame`)와 TF로 계산하므로 카메라 기울기도 TF로 처리된다.
- `hospital_bringup/config/nav2_turtlebot4.yaml`: `nav2_<controller>.yaml` 뒤에 덮어쓴다. `robot_radius` 0.18 m, AMCL 라이다 범위 0.164–12 m. 제어기 설정은 로봇 비교를 위해 공유한다(속도 한계 0.26 m/s·1.0 rad/s는 TurtleBot 4 한계 안).
- 공식 설정과 다른 점(시뮬레이션 조정): OAK-D를 위로 0.25 rad 기울였다. 높이 0.24 m에서 수평이면 처방 QR(높이 1.0 m)·약 봉투 QR(0.85 m) 위쪽과 2.5 m 재확인 때 사람 머리가 화면 밖이다. 영상은 800x600·HFOV 1.047(공식 320x240·HFOV 1.25)로 QR 모듈당 처방 3.5 px, 봉투 4.3 px이다(`delivery_bot` 3.4, 4.4). 기존 기준 3 px에 HFOV 1.25·640x480은 2.4 px, HFOV 1.047·640x480은 2.9 px로 미달했다. 타워 상판은 기울인 카메라 시야를 가려서 넣지 않았다.

**확인 (클라우드, ROS·Gazebo 없음)**

- `hospital_sim` 테스트 32개 통과, 1개 건너뜀(기존). 새 `test_robots.py`: 프로필 ↔ SDF 센서 자세·프레임·영상 크기, 브리지 ROS 토픽 집합, `/tf` 원천, AMCL 범위, Nav2 반지름 ≥ 몸체. `test_layout.py`의 시야 검사를 카메라 기울기까지 넣은 핀홀 투영으로 바꾸고 로봇마다 실행한다(등록 QR·사람, 약 봉투 QR, 관찰 지점 좌석, 2.5 m 재확인 전신). TurtleBot 4 카메라를 수평으로 두거나 640x480으로 바꾸면 이 검사가 실패하는 것을 확인했다.
- 세 launch 파일의 `robot` 처리(스폰 이름·SDF, 브리지 파일, 고정 TF, Nav2 덮어쓰기, `footprint_radius`, 잘못된 이름 오류)를 ROS 모듈 대역으로 실행해 확인했다. 실제 `ros2 launch`는 실행하지 않았다.

**서버에서 확인할 것 (작성 당시 계획, 결과는 아래 "서버 확인 (2026-11-28)")**

```bash
source /opt/ros/jazzy/setup.bash && cd ros2_ws && colcon build --packages-up-to hospital_bringup && source install/setup.bash && cd ..
ros2 launch hospital_sim hospital.launch.py robot:=turtlebot4
ros2 topic hz /camera/image                                   # 800x600 소프트웨어 렌더링 주기
ros2 run tf2_ros tf2_echo base_link oakd_rgb_camera_optical_frame
python3 scripts/sim/grab_frame.py data/runtime/tb4_frame         # 처방 QR·환자 A가 화면 안인지
python3 scripts/sim/scan_peek.py                               # 라이다가 몸체를 찍지 않는지
bash scripts/sim/run_delivery_demo.sh robot:=turtlebot4
```

- Gazebo에서 모델이 기울지 않고 서는지(`gz model -m turtlebot4 -p`), DiffDrive `max_linear_velocity`·`max_angular_velocity`가 Harmonic에서 적용되는지.
- 800x600 카메라 + 라이다의 real-time factor와 `/camera/image` 주기. 느리면 `robots.yaml`·`model.sdf`의 영상 크기를 함께 바꾸고 `test_layout.py`의 QR 기준을 다시 본다.
- 낮고 기울어진 시점에서 YOLO 사람 검출, 상·하의 영역 분리, QR 디코딩, 2.5 m 재확인 위치(`locate … ok`)가 `delivery_bot`처럼 나오는지. 외형 기준값은 `delivery_bot` 장면에서 정했다.
- 좁은 곳 통과와 RPP/MPPI/DWB 동작은 작은 반지름으로 달라질 수 있다.
- 공식 `ros-jazzy-turtlebot4-simulator` 설치 여부(이 브랜치는 필요 없음).

**서버 확인 (2026-11-28, 이 브랜치, 워크트리에서 격리 실행)**

조건: 다른 시뮬레이션 없음(시작 시 load 0.9), `ROS_DOMAIN_ID`·`GZ_PARTITION` 격리, `LIBGL_ALWAYS_SOFTWARE=1`, 가중치 `yolo26n.onnx`, 제어기 RPP(기본).

- 빌드·테스트: `colcon build --packages-up-to hospital_bringup` 성공. `hospital_sim` 테스트 33개 통과(서버에서는 건너뛴 것 없음).
- 단독 실행(`hospital_small`, 20 s씩):

  | 항목 | `turtlebot4` | `delivery_bot` |
  |---|---|---|
  | `/camera/image` | 8.3 Hz (800x600) | 8.6 Hz (640x480) |
  | `/scan` | 9.7 Hz | 9.8 Hz |
  | RTF (`/clock` 대 벽시계) | 0.97 | 0.98 |

- 자세: 스폰 뒤 `gz model -m turtlebot4 -p` (0.5, 1.5, 0.0), roll·pitch 0. `/cmd_vel` 1.0 m/s·3.0 rad/s를 넣으면 `/odom` 최대 0.306 m/s·1.9 rad/s로, DiffDrive 한계가 Harmonic에서 적용된다. 주행 뒤에도 z·roll·pitch 0.
- TF `base_link → oakd_rgb_camera_optical_frame`: (-0.060, 0, 0.243), 광축(optical z)이 `base_link`에서 (0.969, 0, 0.247), 즉 앞쪽 위로 14.3°.
- `grab_frame.py`: RGB 800x600 `rgb8`, `frame_id` `oakd_rgb_camera_optical_frame`. 등록 위치에서 처방 QR 판과 환자 A 전신이 화면 안(두 월드 모두).
- `scan_peek.py`: 360개 모두 유효, 최소 0.377 m(뒤쪽 벽). 0.3 m 아래 값 없음, 몸체를 찍지 않는다.
- 전체 배송, `hospital_small`: `done virtual_handover`. 처방 QR → 인계 135 s, 처방·봉투 QR 각각 1회에 판독, obs_1 HOLD(0.213, 0.194) → obs_2 MATCH 0.854 → 2.5 m 재확인 MATCH 0.870 → 인계. `locate` 2회 모두 `ok`(깊이 3.06 m, 2.77 m), "Failed to make progress" 0회, 인계 37.0 s 뒤 출발점(AMCL 0.11 m 안).
- 전체 배송, `hospital_lobby` 1차: `failed prescription_unreadable:no_qr`. QR은 화면 안에 다 보이는데 OpenCV 4.6 `detect()`는 위치를 찾고 전체 화면 디코딩은 실패했다(실시간 프레임 120장 중 0장). `detectMulti()`는 위치도 못 찾았다. 같은 화면에서 찾은 위치 주변을 잘라 2배로 키우면 판독된다. `delivery_bot`의 로비 등록 화면은 그대로 판독된다.
  - 수정: `delivery_mission/core/qr.py` `decode_qr`가 기존 두 방법(전체·흰 여백) 모두 실패하면 `detectMulti`(없으면 `detect`)로 찾은 코드 주변(한 변의 25% 여백)을 잘라 2배로 키워 다시 읽는다. 단위 테스트 1개 추가(전체 화면 판독 실패를 흉내 냄), `delivery_mission` 테스트 37개 통과. 서버 프레임 3장(TB4 소형·로비, `delivery_bot` 로비) 모두 판독.
- 전체 배송, `hospital_lobby` 2차(QR 수정 뒤): 처방·봉투 QR 모두 1회에 판독. 그러나 `failed target_not_found:below_min_score`. obs_1–3 두 바퀴 최고 점수 0.556(환자 A), 기준 0.6 미달. 인계 없이 59.2 s 뒤 출발점 도착(0.14 m 안). "Failed to make progress" 0회.
  - 원인: 등록 때 저장한 기준 외형이 상반신만이다. 로비 접수 화면에서 `yolo26n`이 환자 A를 상반신 상자 [288, 143, 401, 277] 점수 0.71로 내고, 전신 상자 [280, 144, 402, 536]은 0.12로 임계값(0.4) 아래다(`drop_contained`와 무관). 그래서 기준 `upper` 영역이 얼굴, `lower` 영역이 상의가 됐다. 같은 TB4 시점의 소형 월드 등록 화면은 전신 상자 0.80이 나온다. 낮은 시점(0.24 m)에서 올려다볼 때 다리 뒤에 접수 데스크·의자가 겹치는 것이 차이로 보인다(`delivery_bot` 로비 등록은 전신 0.63).
  - 등록은 `require_all_parts_at_registration`만 보므로 상반신 상자에서도 두 영역이 "유효"로 통과한다. 이 브랜치에서는 고치지 않았다.

**남은 것 (2026-11-28 당시, 아래 2026-11-29·30 절에서 해결)**

- TB4 로비 등록: 전신이 아닌 상자를 등록에서 거부하고 다시 관찰하는 검사(예: 상자 아래 끝이 바닥 근처인지, 세로/가로 비)와, 로비에서 TB4로 전신이 잡히는 등록 자세(거리·카메라 기울기) 중 무엇으로 갈지 결정이 필요하다. 로비 1회만 실행했다.
- 로비 TB4 데모 재시도는 위 결정 뒤. MPPI/DWB 비교는 하지 않았다.

**등록 전신 검사 (2026-11-29, 클라우드에서 구현, 서버 확인은 아래 2026-11-30 절)**

로비 TB4 2차 실패(`target_not_found:below_min_score`)의 원인은 등록 때 상반신 상자만 저장된 것이었다. 사용자 결정에 따라 (1) 상반신만 잡힌 상자는 등록에서 거부하고 다시 관찰하며, (2) 로비에서 TB4가 전신을 잡도록 등록 자세를 바꾼다. 이번에 (1)을 넣었고, (2)는 서버 화면을 보고 정한다.

- `target_navigation.core.depth.body_extent`: 상자 아래·위 가장자리의 가운데 픽셀 광선을, 사람 몸통 점을 지나며 카메라를 향한 수직면과 만나게 해 바닥 기준 높이를 구한다. 카메라 높이와 기울기는 TF로 들어와서 로봇과 상관없다. `full_body_reason`: 발 높이가 0.3 m보다 높거나 키가 1.2 m보다 작으면 `partial_body:feet=…m,height=…m`.
- `appearance_node` 등록: 외형 검사 뒤 `_locate` 깊이·TF로 위를 계산한다. 실패하면 이유를 응답하고 로그 `register <id>: partial_body… bbox=[…] score=…`를 남긴다. 성공 때도 `register body: feet=… top=…`. 매개변수 `require_full_body_at_registration`(기본 true), `max_feet_height_m` 0.3, `min_body_height_m` 1.2.
- 미션: `partial_body`는 등록 시도 횟수(기본 3회)를 쓰며 다시 관찰한다. 깊이·TF가 아직 없는 `body_check_unavailable`은 카메라 준비 대기와 같이 시도 횟수를 쓰지 않고 기다린다.
- 테스트: `target_navigation` 17개(전신·상반신 상자를 delivery_bot·TB4 카메라, 2.5·3 m, 회전한 카메라로 확인), `delivery_mission` 38개, `patient_perception` 29개, `hospital_sim` 32개 통과.
- 서버에서 볼 것: delivery_bot 소형·로비 등록이 그대로 통과하는지(`register body` 로그의 발·머리 높이), TB4 로비에서 `partial_body`로 거부되는지, 그리고 (2) 등록 자세 조정.

**서버 확인: 등록 전신 검사와 로비 접수 위치 (2026-11-30, 이 브랜치, 워크트리에서 격리 실행)**

조건: 다른 시뮬레이션 없음(시작 시 load 1.05), `run_delivery_demo.sh` 기본 격리, RPP, `yolo26n.onnx`. `aa03596` 위에서 빌드, 테스트 `target_navigation` 17, `patient_perception` 29, `delivery_mission` 38, `hospital_sim` 33개 통과.

1. 전신 검사 회귀(`aa03596`, 레이아웃 변경 전)
   - `delivery_bot` 소형: `done`, 처방 QR → 인계 132 s. `register body: feet=-0.03m top=1.74m -> ok`. obs_2 MATCH 0.892, 재확인 0.898, `locate` 2회 `ok`. 복귀 37.0 s(0.12 m).
   - `delivery_bot` 로비: `done`, 177 s. `feet=-0.03m top=1.74m -> ok`. MATCH 0.882, 0.876, `locate` 2회 `ok`. 복귀 52.2 s(0.08 m).
   - TB4 로비: 상반신 상자 [288,143,401,277](0.71)가 `partial_body:feet=1.10m,height=0.65m`로 3회 거부돼 `failed appearance_registration_failed:partial_body…`. 잘못된 기준 외형은 저장하지 않는다. 등록 중 `body_check_unavailable:rgb_depth_not_synchronized`가 2번 나왔지만 시도 횟수 없이 기다렸다.
2. TB4가 로비에서 전신을 잡게 하기
   - 카메라 기울기(로봇별): 0.25–0.35 rad를 두 월드에서 보았다. 로비 전신 상자는 0.30(0.86)에서만 나오고 0.27·0.28·0.32는 상반신, 처방 QR은 0.25 말고는 소형 월드에서 판독되지 않았다(QR 무늬 앨리어싱). 기울기는 결과가 들쭉날쭉해서 쓰지 않았다.
   - 로봇 등록 자세: 출발점에서 옆으로 옮기면 QR이 화면 밖이나 사람 앞에 가려져 판독이 대부분 실패했다.
   - 환자 A 접수 위치(로비 레이아웃만): 출발점·QR·기울기는 그대로 두고 `set_pose`로 환자 A를 옮겨 두 로봇에서 YOLO(임계 0.4)와 전신 검사(`body_extent`, 발 ≤ 0.3 m, 키 ≥ 1.2 m), 처방 QR을 보았다. 원래 (4.0, 3.2)는 다리 뒤에 접수 데스크가 겹친다. (3.6–3.8, 3.6–3.8) 0.1 m 격자 9곳 모두 두 로봇 전신 1개, 전신 검사 통과, QR 판독(TB4 0.83–0.90, `delivery_bot` 0.88–0.91). 가운데 (3.7, 3.7)로 옮겼다(`hospital_lobby_layout.yaml`, `generate_world.py`로 월드 재생성). (3.45, 3.65) 근처도 검출은 됐지만 `test_layout.py`에서 `delivery_bot` 발이 화면 아래 끝(476/480 px)이라 실패해 버렸다. 소형 월드·`delivery_bot` 기본값·로봇 설정은 바꾸지 않았다. `test_layout.py`는 두 로봇·두 레이아웃 모두 통과(33개).
3. 변경 뒤 전체 배송 (모두 `done virtual_handover`, "Failed to make progress" 0회, 처방·봉투 QR 각 1회에 판독)

   | 실행 | QR → 인계 | 등록 상자 / 몸 높이 | obs MATCH → 재확인 MATCH | `locate` | 복귀 |
   |---|---|---|---|---|---|
   | TB4 로비 1 | 178 s | [151,109,280,559] / 발 -0.04, 위 1.74 m | 0.857 → 0.871 | 2/2 ok | 52.7 s, 0.07 m |
   | TB4 로비 2 | 180 s | 같음 / 발 -0.04, 위 1.74 m | 0.851 → 0.877 | 2/2 ok | 52.4 s, 0.11 m |
   | TB4 소형 | 145 s | [286,142,401,540] / 발 -0.00, 위 1.74 m | 0.792 → 0.881(no_position) → 0.711 → 0.879 | 3/4 ok | 37.1 s, 0.13 m |
   | `delivery_bot` 로비 | 191 s | [100,74,211,469] / 발 -0.03, 위 1.74 m | 0.882 → 0.879(no_position) → 0.824/0.883 | 3/5 ok | 52.6 s, 0.14 m |

   - 재확인 `no_position` 2회는 모두 `rgb_depth_not_synchronized`다. 이 브랜치에는 `fix/verify-no-position`(같은 프레임 RGB·깊이 쌍)이 없어서 생긴 기존 문제이고, 관찰 지점으로 돌아가 다시 확인해 끝났다.

**남은 것**

- 로비 TB4 2회, 소형 1회만 실행했다. MPPI/DWB는 하지 않았다.
- `fix/verify-no-position`(#44)은 `main`에 병합돼 이 브랜치에 합쳤다(등록 전신 검사도 같은 프레임 RGB·깊이 짝을 쓰게 했다). 합친 뒤 TB4로는 아직 실행하지 않아 `rgb_depth_not_synchronized` 재확인 실패가 사라지는지는 미확인이다.
- TB4 기울기를 바꾸면 처방 QR이 앨리어싱으로 판독되지 않는 문제(이번에는 기울기를 바꾸지 않아 영향 없음).

## 전체 배송 반복·실패 주입 하네스 — 2026-11-30

2026-11-23 측정의 반복 실행·진단 스크립트가 Git 제외 경로(`data/runtime/tools`, `/tmp`)에 흩어져 있었다(재부팅으로 `/tmp`가 지워짐, 회차마다 기동 대기가 달랐음, 결과를 launch 로그에서 손으로 뽑음). 이를 `scripts/sim`에 정리했다. 사용법은 `scripts/sim/README.md`.

- `demo_harness.py`: 시나리오(`normal`, `mppi`, `coverage_cost`, `prep_timeout`, `late_nav2`)를 N회씩 `run_delivery_demo.sh`로 차례로 실행하고 `results/demo/<타임스탬프>/`(Git 제외)에 `runs.csv`(회차마다 저장)와 `summary.md`(기대 결과 횟수, 미션·복귀 시간, Nav2 시작 문제, 외형 점수, 기대와 다른 실행)를 만든다. `--parse-only`로 기존 실행 폴더를 다시 요약한다.
- `demo_log_parse.py`: 실행 폴더 → 기록 한 줄(ROS 불필요). 종료 후 정리 단계의 프로세스 종료(gz -11 등)는 실패로 세지 않는다.
- `inject_nav2.py`: 주행 그룹 `reset`(수명주기 관리자 RESET)과 `direct-up`(감시 노드처럼 configure→activate 바로).
- `run_delivery_demo.sh`: `PRE_START_HOOK`·`POST_START_HOOK`(시작 직전·직후 같은 도메인에서 실행, `hook.log`), 정리 때 격리 도메인의 `ros2 daemon stop`.

**확인**

- 단위 테스트: `pytest scripts/sim` 9 passed(새 `test_demo_log_parse.py` 6개 포함).
- `--parse-only`로 2026-11-23 RPP 10회 폴더를 다시 요약: 9/10, 실패 `nav_failed:pharmacy:status=6` 1회, 응답 유실 3회(`controller_server`, `map_server`), "Initial robot pose is not available" 3회, 미션 130.7–151.8 s, 복귀 36.4–37.4 s. 앞 절의 손 분석과 같다.
- 서버 Gazebo(`main` 058419e + 이 변경, colcon build 후, `demo_harness.py normal prep_timeout late_nav2 --runs 1`):

| 시나리오 | 결과 | 미션 | 출발점 복귀 | 비고 |
|---|---|---|---|---|
| `normal` | `done virtual_handover` (기대대로) | 130.8 s | 성공 37.0 s, 0.056 m | obs_1 HOLD 0.188 → obs_2 MATCH 0.895·0.896 |
| `prep_timeout` | `failed preparation_timeout` (기대대로) | 81.6 s | 성공 54.3 s, 0.120 m | |
| `late_nav2` | `done virtual_handover` (기대대로) | 147.6 s | 성공 37.0 s, 0.094 m | 주입 `reset`·`direct-up` 모두 success, 미션 "settling 3.0 s", 위치 TF 오류 0회 |

- 실행당 실제 시간 209–258 s. 세 실행의 `ros2 daemon`은 정리됐다(남은 daemon 7개는 이 실행 전 00:40–01:36에 다른 도메인으로 시작된 것).

**미확인**

- `mppi`·`coverage_cost` 시나리오는 이번에 하네스로 돌리지 않았다(launch 인자만 다르고 같은 경로).
- 로그 문구가 바뀌면 파서가 조용히 빈 값을 낼 수 있다(`state=unknown`·notes로 드러나게 했지만 필드별 검사는 없음).

## 하네스 반복 측정과 QR 재판독 대기 — 2026-11-30

**측정 조건**: 서버 Gazebo, `scripts/sim/demo_harness.py`(실행마다 새 `data_dir`, 격리 도메인, 한 번에 1회). 기본·MPPI·coverage_cost는 `main` e7e01fb(PR #46까지) 빌드, 늦은 Nav2·검증 실행은 이 브랜치(origin/main d8d79c0 + 아래 수정) 빌드. 절전 방지 `systemd-inhibit`(설정 변경 없음). 결과 원본은 Git 제외 `results/demo/` 아래 각 폴더의 `runs.csv`·`summary.md`.

| 시나리오 | 결과 | 미션 (실제 s) | 출발점 복귀 | Nav2 시작 문제 | 관찰 지점 |
|---|---|---|---|---|---|
| `normal` (RPP, fixed) × 10 | 10/10 `done` | 130.3–133.9 (중앙 131.8) | 10/10, 36.8–37.2 s, 0.065–0.147 m | 응답 유실 0, 감시 노드 0 | obs_1→obs_2 (10) |
| `mppi` × 3 | 3/3 `done` | 133.2, 133.6, 157.6 | 3/3, 36.9–37.8 s, 0.049–0.094 m | 0 | obs_1→obs_2 (2), +obs_2 재방문 (1) |
| `coverage_cost` × 3 | 3/3 `done` | 117.2–121.3 | 3/3, 36.3–36.7 s, 0.105–0.112 m | 0 | obs_3 (3) |
| `late_nav2_nosettle` × 3 | 3/3 `done` | 144.7–148.0 | 3/3, 36.8–36.9 s | 주입, "Initial robot pose is not available" 3/3 | obs_1→obs_2 (3) |
| `normal` × 1 (이 브랜치) | `done` | 131.6 | 37.0 s | 0 | obs_1→obs_2 |

- 외형 점수: 첫 HOLD 최고 0.184–0.202, MATCH 0.882–0.899. "Failed to make progress"는 MPPI 1회뿐(아래).
- 이번 10회는 Nav2 change_state 응답 유실이 0회였다(2026-11-23 10회에서는 3회, 그때 서버 부하 load average 10 안팎). 유실이 없으니 PR #34 대기 수정의 실전 개입은 이번에도 관찰하지 못했다.
- coverage_cost는 obs_3 한 곳에서 찾아 fixed보다 약 14 s 짧다(2026-11-22 비교와 같은 경향).
- MPPI 3회차(157.6 s): 2.5 m 재확인에서 `locate …: no_position reason=tf_unavailable:Lookup would require extrapolation into the future`(영상 시각이 TF보다 앞섬)로 위치를 못 얻어 obs_2로 돌아갔다(설계대로). 되돌아가는 주행에서 "Failed to make progress" 1회 뒤 회복해 15 s 만에 도착, 재접근해 인계. PR #44가 다룬 원인(`rgb_depth_not_synchronized`)과 다른 경우다.

**늦게 켜진 Nav2의 남은 구멍 확인 (`late_nav2_nosettle`)**

- 2026-11-23 수정(PR #34)은 미션이 Nav2를 기다리는 동안 비활성 상태를 봤을 때만 3 s 기다린다. 감시 노드가 Nav2를 켠 직후 미션이 시작되면 이 대기가 없다.
- 이 경우를 만들려고 `delivery_demo.launch.py`에 `nav2_settle_s` 인자(기본 3.0)를 추가하고, 하네스에 대기를 끈 시나리오 `late_nav2_nosettle`을 넣었다.
- 결과: 3회 모두 첫 목표가 `bt_navigator` activate 0.37 s 뒤 "Initial robot pose is not available"로 중단됐고(재현 3/3), 미션의 주행 재시도(`nav_retry_delay_s` 2 s, 2026-11-24 추가)가 "nav#2 … after 2.0 s"로 다시 보내 3회 모두 배송을 마쳤다.
- 결론: 미션 코드 추가 수정은 필요 없다. 3 s 대기가 첫 중단을 피하고, 대기가 없는 경우는 2 s 재시도가 막는다.

**QR 재판독 대기 (`delivery_mission/core/mission.py`)**

- 처방·봉투 QR을 읽지 못하면 `scan_retry_s`(기본 1.0 s) 뒤 다시 읽는다. 지금까지는 `max_scan_attempts` 3회가 0.2 s 안에 같은 프레임을 읽어, 도착 직후 회전 중 프레임(2026-11-23 MPPI 약국)이면 재시도가 의미 없었다. 카메라 준비 전 대기(`sensor_retry_s`)와 봉투 불일치(재시도 없음)는 그대로다.
- 단위 테스트 1개 추가(첫 판독은 대기 없음, 재판독은 `scan_retry_s` 뒤, 3회 실패 시 `bag_unreadable`, 음수 거부). 수정 전 코드에서는 실패함을 확인했다.
- 확인: `colcon test --packages-select delivery_mission` 40 tests 0 failures, `pytest scripts/sim` 9 passed, Gazebo `normal` 1회 `done`(봉투 첫 판독 성공).

**미확인**

- QR 재판독 대기가 실제 판독 실패를 살리는 장면은 Gazebo에서 보지 못했다(이번 실행은 모두 첫 판독 성공, 판독 실패 주입 없음).
- MPPI 재확인의 `tf_unavailable`(영상 시각이 TF보다 앞섬) 빈도와, 재확인에서 짧게 기다려 다시 위치를 구하는 보완.
- MPPI 배송은 3회뿐이다(RPP 10회와 횟수가 다름).

## TurtleBot 4 남은 확인: #44 뒤 재실행, MPPI·DWB, 기울기별 QR 판독 — 2026-11-30

**조건**: 서버 Gazebo, `scripts/sim/demo_harness.py`(실행마다 새 `data_dir`, 격리 도메인, 한 번에 1회), `yolo26n.onnx`, 절전 방지 `systemd-inhibit`(설정 변경 없음). 배송 9회는 `main` 970472b(#44 포함) 빌드, 하네스에 `dwb` 시나리오(`controller:=dwb`)만 추가. 결과 원본은 Git 제외 `results/demo/20261130-103023`, `-105449`, `-110454`(수정 전), `-113722`, `-114123`, `-114627`, `-115026`(수정 뒤).

**1. #44 뒤 TB4 재실행, 2. MPPI·DWB (수정 전 `main`)**

| 실행 | 결과 | 미션 (실제 s) | 출발점 복귀 | `locate` | MATCH |
|---|---|---|---|---|---|
| TB4 소형 RPP × 2 | 2/2 `done` | 132.8, 133.2 | 2/2, 37.0–37.3 s, 0.090–0.099 m | 4/4 ok | 0.832–0.883 |
| TB4 소형 MPPI × 2 | 2/2 `done` | 134.6, 135.3 | 2/2, 37.5–37.7 s, 0.010–0.049 m | 4/4 ok | 0.815–0.871 |
| TB4 소형 DWB × 2 | 2/2 `done` | 136.1, 138.4 | 2/2, 38.3–38.4 s, 0.092–0.106 m | 4/4 ok | — |
| TB4 로비 RPP × 2 | 2/2 `done` | 176.9, 179.8 | 2/2, 53.3–53.5 s, 0.108–0.135 m | 4/4 ok | 0.789–0.875 |
| `delivery_bot` 소형 RPP × 1 | `done` | 154.6 | 36.8 s, 0.098 m | 2/2 ok | 0.893–0.896 |

- TB4 8회 모두 `no_position`(`rgb_depth_not_synchronized`·`tf_unavailable`) 0회, `locate`는 모두 `pair=synced`. 2026-11-30 TB4 절의 재확인 실패(소형 1회, `delivery_bot` 로비 1회)는 이번에 나오지 않았다. 관찰 지점은 모두 obs_1(HOLD) → obs_2(MATCH), "Failed to make progress" 0회.
- MPPI·DWB 모두 TB4 반지름(0.18 m)으로 좁은 곳을 지나 배송을 마쳤다. DWB가 RPP보다 미션 약 4 s, 복귀 약 1 s 길다. 각 2회뿐이다.
- `delivery_bot` 1회는 `map_server` change_state 응답 유실로 감시 노드가 Nav2를 켰고(미션 `nav2_settle_s` 대기 1회), 등록이 `map` 프레임이 생길 때까지 `body_check_unavailable:tf_unavailable` 13회로 기다린 뒤 통과했다(설계대로, 미션 시간이 약 20 s 길어진 이유).

**3. 카메라 기울기를 바꾸면 처방 QR이 안 읽히는 문제**

설치된 `turtlebot4/model.sdf`의 OAK-D pitch만 바꿔(실행 뒤 원복) `hospital.launch.py robot:=turtlebot4`를 띄우고, 출발점(등록 자세)에서 `/camera/image` 25장을 0.4 s 간격으로 받아 `main`의 `decode_qr`과 수정본으로 읽었다.

| 기울기 (rad) | 0.25 | 0.27 | 0.28 | 0.30 | 0.32 | 0.35 |
|---|---|---|---|---|---|---|
| 소형, `main` | 25 | 0 | 0 | 0 | 0 | 0 |
| 소형, 판독기 수정 | 25 | 25 | 25 | 25 | 0 | 0 |
| 소형, 판독기 + QR판 수정 | 25 | 25 | 25 | 25 | 25 | 25 |
| 로비, `main` | 25 | 0 | 0 | 25 | 0 | 0 |
| 로비, 판독기 수정 | 25 | 25 | 25 | 25 | 0 | 0 |
| 로비, 판독기 + QR판 수정 | 25 | 25 | 25 | 25 | 25 | 25 |

(QR판 수정 뒤 `main` 판독기만으로는 소형 0.25·0.30·0.32·0.35, 로비 0.30·0.32 25장, 나머지 0장.) 원인은 둘이었다.

- **모듈 앨리어싱**: 처방 QR은 모듈당 약 3.5 px이다. 이 크기에서 OpenCV 4.6 `QRCodeDetector`는 모듈과 픽셀 격자의 위치 관계에 따라 같은 장면도 읽거나 못 읽는다. 합성 영상(실제 텍스처, 800x600, 약한 원근·회전, 40장씩)에서 2.6/3.0/3.5/4.3 px/모듈 판독이 1–31/40이었고, 같은 영상(표본화 3종 × 크기 4종, 480장)을 `cv2.wechat_qrcode_WeChatQRCode`(opencv contrib, CNN 모델 파일 없이)는 479장 읽었다(장당 평균 5–84 ms). 기울기가 바뀌면 이 위치 관계가 바뀌어 0.25에서만 우연히 읽혔던 것이다.
  - 수정: `delivery_mission/core/qr.py` `decode_qr`의 마지막 대체 경로로 WeChatQRCode를 쓴다(기존 세 방법이 읽으면 결과·속도 그대로). Ubuntu `python3-opencv`(이미 `exec_depend`)가 `libopencv-contrib`에 의존해 서버에 들어 있다. contrib가 없는 OpenCV에서는 이 단계를 건너뛴다. 단위 테스트 1개(3.2 px/모듈, 원근, 최근접 표본화 3장: 수정 전 실패, 수정 뒤 통과).
- **QR판 뒷판 z-fighting**: 0.32 rad 이상에서는 판독기와 상관없이 QR 면의 삼각형 하나에 뒤쪽 어두운 판이 줄무늬로 비쳤다(화면 확인). QR 면과 뒷판 앞면 간격이 1 mm였다.
  - 수정: `generate_world.py` QR판 뒷판을 1 cm 뒤로(`-0.011` → `-0.02`), 두 월드 재생성. 텍스처는 그대로.

**수정 뒤 전체 배송 (각 1회, RPP)**: TB4 소형 `done` 132.7 s, TB4 로비 `done` 179.5 s, `delivery_bot` 소형 `done` 132.3 s, `delivery_bot` 로비 `done` 174.8 s. 네 실행 모두 처방·봉투 QR 1회에 판독, `locate` 2/2 ok, 출발점 복귀 성공(36.8–53.4 s).

**확인**: `hospital_sim` 33, `delivery_mission` 41, `scripts/sim` 9 테스트 통과. `colcon build --packages-up-to hospital_bringup` 성공.

**미확인**

- 기울기를 바꾼 TB4로 전체 배송은 하지 않았다(등록 자세 QR만 확인). 기울기는 0.25 rad 그대로 둔다. 로비 전신 상자가 0.30에서만 나왔던 것(2026-11-30 TB4 절)은 다시 보지 않았다.
- 약 봉투 QR(약국 자세)의 기울기별 판독, MPPI·DWB 반복 횟수(각 2회).
- WeChatQRCode는 기존 방법이 모두 실패할 때만 돈다. 그때 한 장에 기존 방법 약 200 ms가 먼저 든다.

## 움직이는 행인 + 장식 인물에서 RPP vs MPPI 전체 배송 5회 — 2026-12-01

브랜치 `claude/project-thread-3slutk` 1e4038e. 연구 초점을 VLM 판정에서 "움직이는 사람이 있는 복도에서 Nav2 제어기 비교"로 옮겼다(VLM은 시연 판정에서 뺌, SAM 2는 오프라인 비교 결과로만 사용).

**장면** (`hospital_lobby_layout.yaml`, `walkers:=true decor:=true`, 기본값은 둘 다 false라 이전 실행과 같은 장면)

- `scripts/passerby_walker.py`: `passersby.*.walk` 경로를 시뮬레이션 시간으로 왕복. 로봇이 약국으로 출발(`to_pharmacy`)할 때 시작하고 그전에는 레이아웃 `pose`에 서 있다. `/world/<w>/set_pose`를 gz-transport Python(서버에서 사용 확인)으로 10 Hz 호출.
  - passerby_1: 복도 중앙 (9,16)↔(9,7), 0.8 m/s, 로봇과 정면으로 마주침
  - passerby_2: 로비 (11,4.8)↔(6.8,4.8), 0.6 m/s, 복도 입구 앞을 가로지름
  - 로봇이 행인 정면 0.8 m(중심 간) 안이면 행인이 멈춘다. 정적 모델을 순간이동하므로 겹치면 물리가 로봇을 민다.
  - 평가 전용: 행인–`base_link`(AMCL `map` TF) 중심 간 최소 거리와 멈춤 시간을 1 s마다 `passerby_dist`로 로그. 로봇 제어에는 쓰지 않는다.
- 장식 인물 4명(`decor`, `worlds/hospital_lobby_decor.sdf`, 지도에는 없음): 로비 입구 양쪽 구석 (1.0,0.6)·(1.0,5.4), 복도 동쪽 벽 간호사 (11.0,12.5), 약국 문 옆 (6.9,17.2). 색 변형 `nurse_blue`·`visitor_white`·`visitor_brown` 추가(`prepare_assets.py` 재실행 필요). 테스트가 home·관찰 지점 카메라 시야(벽 가림 포함) 밖, 대기실 밖, 행인 경로에서 1.5 m 이상인지 확인한다.
- 첫 실행 실패와 수정: 처음에는 행인 노드가 시작하자마자 passerby_2를 경로 시작점 (11,4.8)에 세웠고, home 카메라에 patient_a 뒤로 보여 등록이 `appearance_registration_failed:multiple_people:2`로 끝났다(`~/Robot_Project-walkers/data/runtime/demo/20261201-202830/launch.log` 213–214행). 출발 전에는 원래 자리에 두도록 고쳤다.

**서버 점검** (headless, 소프트웨어 렌더링)

- 라이다: passerby_2를 로봇 1.5 m 앞 (2.5,3.0)에 세우면 −5…−3°에서 1.46–1.47 m, +5…+6°에서 1.49 m(두 다리). 치우면 4.4–4.6 m. 0°는 다리 사이라 4.74 m.
- 행인+장식: `/scan` 9.80 Hz, `/camera/image` 9.05 Hz, RTF 평균 0.963(297 표본). home 프레임에는 patient_a만 보임.
- 테스트: hospital_sim 39 통과(1 건너뜀: decor 없는 레이아웃), `test_demo_log_parse.py` 7 통과.

**결과** (`python3 scripts/sim/demo_harness.py walk_rpp walk_mppi --runs 5 --extra layout:=hospital_lobby_layout.yaml`, 원본 `~/Robot_Project-walkers/results/demo/20261201-204845/summary.md`·`runs.csv`, 구간 시간 `results/demo/legs_20261201-204845.txt`, 실행 폴더 `data/runtime/demo/20261201-{204845,205345,205848,210402,210907}`(RPP)·`{211416,211917,212419,212923,213425}`(MPPI))

| 항목 | RPP | MPPI |
|---|---|---|
| 성공 | 5/5 | 5/5 |
| 미션 시간 (실제 s) | 175.6–190.0, 평균 182.6 | 177.7–180.2, 평균 178.7 |
| 약국 구간 (sim s, to_pharmacy → wait_ready) | 78.8–80.1 | 78.7–81.1 |
| 대기실 이동 + obs_1 도착 (sim s) | 66.1–78.2 | 66.8–69.2 |
| passerby_1 최소 거리 (중심 간, m) | 0.43–0.54 | 0.56–0.83 |
| passerby_2 최소 거리 (m) | 0.77–1.11 | 0.77–1.18 |
| 행인 멈춤 합계 (s) | 4.7–17.0 | 0.0–6.0 |
| Nav2 회복 동작 | spin 2회(2개 실행) | 0 |
| "collision ahead" 경고가 난 실행 | 3 | 0 |
| Failed to make progress | 0 | 0 |
| 출발점 복귀 (성공 / 오차) | 5/5, 0.091–0.128 m | 5/5, 0.066–0.135 m |
| MATCH 점수 | 0.874–0.882 | 0.876–0.883 |

- 차이는 약국 → 대기실 구간(복도를 내려오며 passerby_1과 마주침)에서 났다. RPP 3회(205848, 210402, 210907)에서 `RegulatedPurePursuitController detected collision ahead!`가 반복됐고(205848 `launch.log` 413행부터), 그중 2회 spin(1.57 rad)이 돌았다(205848 457–461행). 이때 passerby_1이 16–17 s 멈춰, 행인과 로봇이 서로 길을 막고 기다린 것으로 본다.
- MPPI는 더 일찍 비켜 갔다: passerby_1 최소 거리가 넓고, 경고·회복 0, 미션 시간 범위 2.5 s(RPP 14.4 s).
- 구간별 sim/real 비율 0.983–0.988(10회). 측정 중 `/stats`는 수집하지 않았다.
- 종료 시 `process has died`·Traceback은 모두 `done` 이후 하네스 정리 중에 나왔다(gz −11 포함, 기존 노드 종료 처리).

**미확인**

- 접촉 여부: RPP는 5회 모두 중심 간 0.43–0.54 m. 로봇 반경 0.2 m, 행인 충돌 박스는 원점에서 최대 0.34 m라 방향에 따라 닿았을 수 있다. 로봇이 밀린 흔적(복귀 오차, 진행 실패)은 없다. 거리는 AMCL 추정 위치 기준이며, 확정하려면 gz contact 센서나 실제 자세 기록이 필요하다. → 2026-12-02 실제 자세 기록으로 다시 쟀다: 5회 중 2회(3·5회차, 둘 다 spin) 최대 10.7 cm 겹침. 아래 "RPP 행인 실제 접촉과 LLM 성공률" 참고.
- 행인 없는 같은 레이아웃의 비교 기준은 장식 인물·patient_a 위치(2026-11-29 이동)가 달라 직접 비교하지 않았다.
- 행인이 미끄러지듯 움직인다(걷기 애니메이션 없음, Gazebo actor 미사용). 각 5회라 분포는 거칠다.

## LLM 복약 안내와 로봇 화면 — 2026-12-01~02

브랜치 `claude/project-thread-3slutk` 4605e71(+ 시간 제한 30 s, 종료 traceback 정리). LoRA 없이 LLM API만 쓰고, 병원 내부 소형 모델(LoRA)로 바꾸는 것은 향후 계획이다(`core/guidance.py`의 `Backend` 자리).

**구성**

- `data/examples/records/MOCK-RX-001.json`: 병원 시스템을 대신하는 약사 확인 기록(용량 1캡슐, 하루 3회, 식후 30분, 5일, 주의사항). 가상 환자·의사·약. `scripts/make_mock_documents.py`가 같은 값으로 모의 처방전·진단서 PNG를 만든다("[모의 문서 - 시뮬레이션 전용]" 표시).
- `core/guidance.py`: 문장 틀, 숫자 검사(안내문의 숫자가 기록에 없는 값이거나 용량·횟수·기간이 빠지면 거부), `GeminiBackend`(urllib, 키는 `GEMINI_API_KEY` 또는 `~/.config/robot_project/gemini_api_key`). 실패·시간 초과·키 없음·문서 없음은 모두 문장 틀.
- `guidance_node`: `to_waiting_room`(봉투 대조 성공 뒤)에 delivery DB에서 처방 번호를 찾아 별도 스레드로 안내문을 만들고 `/delivery/guidance`(latched)와 `<data_dir>/runtime/guidance/<delivery_id>.json`에 남긴다. `handover`에서 `guidance shown ...` 로그와 재발행. 미션은 기다리지 않는다.
- `robot_screen_node`(`screen:=true`): http://localhost:8090. 미션 상태마다 제목이 바뀌고 `handover`·`done`에서 안내문과 출처("AI 안내 (약사 확인 값과 대조됨)" / "표준 안내문")를 보여 준다.
- launch: `llm`(기본 false = 문장 틀, API 호출 없음), `llm_model`(기본 `gemini-3-flash-preview`), `screen`.

**서버 확인** (Remote Control, `~/Robot_Project-walkers`)

- colcon build 6개 패키지, `pytest ros2_ws/src/delivery_mission/test` 52 통과.
- 단독 호출 3회(모의 문서 2장 + 기록): 모두 문장 틀로 대체. TimeoutError 15.2 s, TimeoutError 15.18 s, HTTP 503 7.33 s. 원본 서버 scratchpad `llm/call_1.txt`–`call_3.txt`(Remote Control 세션 임시 폴더, Git 제외).
- 전체 배송 1회(`demo_harness.py walk_mppi --runs 1 --extra layout:=hospital_lobby_layout.yaml --extra llm:=true --extra screen:=true`): `done virtual_handover`, 미션 178.5 s, 복귀 성공 52.9 s(0.084 m), 회복 동작 0, 행인 최소 거리 0.83 / 0.99 m.
  - `guidance ready ... source=llm reason=- latency=13.24s model=gemini-3-flash-preview`(launch.log 438행), 인계보다 약 81 s 먼저. 인계 때 `guidance shown ... source=llm`(632행), handover 633행, done 638행.
  - 저장된 안내(`data/runtime/guidance/DLV-20261201-155539-2d6b8a.json`): "급성 기관지염 치료를 위해 모의항생제A 캡슐 500mg을 가져왔습니다. 1회 1캡슐씩 하루 3회 식후 30분에 5일 동안 복용하시고, 증상이 나아져도 처방된 기간 동안 모두 복용하세요." 숫자는 기록과 모두 같고, 진단서의 병명이 들어갔다.
  - 원본: `~/Robot_Project-walkers/results/demo/20261202-005453/summary.md`, `data/runtime/demo/20261202-005453/`.
- 화면: 배송 중 폴링 스크립트가 없는 키를 기준으로 짜여 기록을 못 했다. Gemini를 다시 부르지 않고 저장된 안내와 상태(approaching → handover)를 토픽으로 넣어 재현했다. approaching에서는 안내 없음, handover에서 "약 전달" + 안내문 + "AI 안내 (약사 확인 값과 대조됨)". 캡처는 서버 scratchpad `llm/screen_handover.png`.
- 수정: 무료 등급 응답이 13–15 s 이상이라 `timeout_s` 기본값을 15 → 30 s로 올렸다(대기실 이동이 66 s 이상이라 미션 시간에는 영향 없음). `robot_screen_node`·`guidance_node` 종료 시 RCLError traceback을 잡았다.

**main 병합 뒤 재실행** (main 3f551c2, 같은 명령, 2026-12-02)

- `done virtual_handover`, 미션 177.0 s, 복귀 성공, 회복 동작 0, passerby_1 최소 거리 0.62 m.
- `guidance ready ... source=llm latency=11.52s`, 인계보다 약 82 s 먼저. 숫자는 기록과 같다.
- 이번에는 배송 중 화면을 폴링해 실제 상태 순서대로 캡처했다. "약 전달"(handover)은 약 3 s만 보이고 "전달 완료"로 바뀌었다(안내문은 done 화면에도 남음). 캡처는 서버 Remote Control scratchpad `llm2/screen_handover.png`.
- 원본: `~/Robot_Project-walkers/results/demo/20261202-015853/`, `data/runtime/demo/20261202-015853/`, 저장된 안내 `DLV-20261201-165940-3589ee.json`.
- 수정(이 기록 뒤): 시연 영상에서 인계 화면이 너무 짧아 `handover_wait_s` 기본값을 3 → 10 s로 올리고 `delivery_demo.launch.py`의 `handover_wait_s` 인자로 바꿀 수 있게 했다. 미션 시간(처방 QR → done)이 약 7 s 늘어난다.
- 수정 확인(ab5bea1, 같은 명령 1회): `done virtual_handover`, 미션 184.2 s, 복귀 성공 52.3 s(0.112 m), 회복 동작 0, 행인 최소 0.77 / 0.90 m. handover → done 시뮬 10.00 s(status.log), 실제 10.25 s(launch.log 627→639행), 화면 폴링(0.5 s 간격)으로 "약 전달" 9.92 s. 이번 회차 Gemini는 `llm_error:TimeoutError ... latency=30.26s`로 문장 틀 표시(인계 약 62 s 전에 준비). 오늘 배송 중 LLM 성공 2/3. 원본: `~/Robot_Project-walkers/results/demo/20261202-021035/`, `data/runtime/demo/20261202-021035/`.

**미확인**

- 30 s 시간 제한에서의 LLM 성공률: 아래 "RPP 행인 실제 접촉과 LLM 성공률" 참고(처방 10개 중 1개 성공, 실패는 모두 Gemini 503·시간 초과).
- TTS 없음.

## RPP 행인 실제 접촉과 LLM 성공률 — 2026-12-02

main b5e3c5f. Remote Control로 서버(`~/Robot_Project-walkers`)에서 측정했다. 측정 스크립트는 서버 임시 폴더에만 있고 저장소에는 넣지 않았다.

**RPP 행인 접촉** (`demo_harness.py walk_rpp --runs 5`, 행인 + 장식 인물)

- 방법: 하네스가 도는 동안 Gazebo `/world/hospital_lobby/pose/info`에서 로봇과 행인의 실제 위치를 약 20 Hz로 기록했다. 틈 = 로봇 충돌 원(반경 0.20 m)과 행인 충돌 박스(모델 기준 x −0.11~+0.34, y −0.30~+0.20 m) 사이 거리. 0 이하이면 충돌 형상이 겹친 것이다. Gazebo 접촉 센서로 확인한 것은 아니다.
- 결과: 5/5 `done`, 미션 182.5–197.5 s, 회복 동작 spin 2회(3·5회차).

| 회차 | 미션 | passerby_1 최소 틈 | passerby_2 최소 틈 | 회복 동작 |
|---|---|---|---|---|
| 1 | 185.8 s | +0.172 m | +0.614 m | – |
| 2 | 182.5 s | +0.020 m | −0.005 m (표본 1개) | – |
| 3 | 190.4 s | −0.076 m (78개 표본) | +0.509 m | spin |
| 4 | 197.5 s | +0.022 m | −0.003 m (표본 1개) | – |
| 5 | 196.1 s | −0.107 m (156개 표본) | +0.039 m | spin |

- 3·5회차는 분명한 겹침이다. 2·4회차의 −3~−5 mm는 0.05 s 표본 1개라 측정 오차 수준이다.
- 5회차 경과(시뮬 시간): 약국 → 대기실 복도에서 passerby_1과 정면으로 만났다. 134 s에 행인이 멈춤 규칙대로 (9.00, 15.68)에서 섰지만, 로봇이 x≈8.7–8.8로 옆을 스치며 내려와 135 s에 10.5 cm 겹쳤다. 137–141 s spin 동안 −1 cm 안팎으로 맞닿았다. 144 s에 행인이 다시 걸으며 −6 cm(행인 뒤쪽의 로봇은 멈춤 규칙 대상이 아님), 162 s 다음 왕복에서 다시 −6 cm. 로봇 최고 속도 0.26 m/s로 평소와 같고 튕김은 없었다.
- AMCL 기준 최소 중심 거리 0.43–0.74 m, 실제 위치 기준 0.485–0.675 m. 위치 추정 오차는 수 cm지만, 중심 거리만으로는 접촉 여부를 판단할 수 없다.
- 추정 원인: RPP 경로가 멈춘 행인 중심에서 0.2–0.3 m 옆을 지났다. 데모는 MPPI를 쓴다. RPP는 inflation 반경이나 로봇 반경 여유를 늘리는 실험이 필요하다.

**MPPI 행인 접촉** (같은 방법, `walk_mppi --runs 5`, 2026-12-02 09:34–10:00, 절전 방지 잠금 아래 백그라운드 실행)

| 회차 | 미션 | passerby_1 최소 틈 | passerby_2 최소 틈 | 회복 동작 | 최소 중심 거리 AMCL / 실제 |
|---|---|---|---|---|---|
| 1 | 186.8 s | +0.271 m | +1.036 m | – | 0.76 / 0.744 m |
| 2 | 189.1 s | +0.136 m | +1.094 m | – | 0.68 / 0.677 m |
| 3 | 208.7 s | +0.147 m | +0.927 m | – | 0.64 / 0.663 m |
| 4 | 185.4 s | +0.236 m | +0.572 m | – | 0.74 / 0.722 m |
| 5 | 186.5 s | −0.001 m (표본 2개) | +0.549 m | – | 0.55 / 0.596 m |

- 5/5 `done virtual_handover`, 복귀 오차 0.059–0.212 m, 진행 실패 0, 회복 동작 0. 3회차가 약 20 s 긴 원인은 확인하지 않았다(회복 동작·추가 관찰 없음).
- 분명한 겹침 0회. 5회차 −1 mm는 0.05 s 순간 스침으로 측정 오차 수준.

| 항목 (각 5회) | RPP | MPPI |
|---|---|---|
| passerby_1 최소 틈 | −0.107 ~ +0.172 m | −0.001 ~ +0.271 m |
| 분명한 겹침(수 cm, 여러 표본) | 2회 | 0회 |
| 순간 스침(표본 1–2개, mm) | 2회 | 1회 |
| 회복 동작(spin) | 2회 | 0회 |
| 실제 최소 중심 거리 | 0.485–0.675 m | 0.596–0.744 m |

- AMCL 추정과 실제 중심 거리 차이는 두 제어기 모두 수 cm 이내.
- 원본: `~/Robot_Project-walkers/results/demo/20261202-093417/`, 실행 디렉터리 `data/runtime/demo/20261202-093417`, `093928`, `094442`, `095014`, `095523`. 위치 기록·분석은 서버 Remote Control scratchpad `contact/poses_mppi/`, `contact_summary_mppi.txt`. 서버 절전으로 약 1분 만에 멈춘 실행(`20261202-032944`)은 제외했다.
- 원본: `~/Robot_Project-walkers/results/demo/20261202-023314/`, 실행 디렉터리 `data/runtime/demo/20261202-023314`, `023823`, `024328`, `024842`, `025403`. 위치 기록·분석은 서버 Remote Control scratchpad `contact/`(`poses/<회차>.csv`, `contact_summary.txt`, `pose_logger.py`, `analyze.py`).

**LLM 성공률** (시뮬레이션 없이 단독 호출, 서로 다른 모의 처방 10개 × 1회, 시간 제한 30 s, 2026-12-02 02:3x KST)

- Gemini 문장 채택 1/10(MOCK-RX-011 철분제, 8.89 s, 숫자 대조 통과).
- 실패 9/10은 모두 Gemini 쪽 오류: HTTP 503 7회, 30 s 시간 초과 2회. 숫자가 틀려 거부된 경우 0회. 9개 모두 문장 틀로 대체됐고, 2약제 처방도 두 약이 모두 문장에 들어갔다.
- 같은 날 배송 중 호출은 2/3 성공. 무료 등급은 시간대에 따라 과부하가 심하다. 시연에는 유료 키나 다른 API를 검토한다.
- 측정 중 발견: `scripts/make_mock_documents.py`가 페이지 높이를 1100 px로 고정해, 약이 2개인 처방전은 두 번째 약의 일수와 주의사항이 잘렸다. 행 수에 맞춰 높이를 늘리도록 고쳤다(약 1개 처방은 그대로 1100 px). 측정은 서버 임시 사본으로 했다.
- 원본: 서버 Remote Control scratchpad `llmeval/results.jsonl`.

## 만남 조건을 고정한 RPP vs MPPI 행인 접촉 — 2026-12-02

브랜치 `claude/project-thread-oeo0sa` 954fd9e. Remote Control로 서버(`~/Robot_Project-walkers`, `colcon build --symlink-install`, 빠른 테스트 10 통과)에서 측정했다.

**왜 다시 쟀나**: 위 두 측정(walk_rpp·walk_mppi)은 행인이 `to_pharmacy`(약국으로 출발)에 걷기 시작해, 로봇이 약국을 나오는 시각에 따라 만나는 곳이 달랐다. RPP 5회 중 4회는 시뮬 약 135 s에 약국 문 앞(y≈16)에 멈춘 passerby_1을 만났고, MPPI 5회 중 4회는 151–170 s에 복도 중간(y≈12.7)에서 만났다. MPPI가 135 s에 만난 1회(5회차)는 −1 mm였다. 그래서 "RPP 겹침 2 vs MPPI 0"은 제어기 차이와 만남 조건 차이를 구분하지 못한다.

**변경**

- `hospital.launch.py`·`delivery_demo.launch.py`: `walkers_start`(기본 `to_pharmacy`, 이전과 같음). `to_waiting_room`이면 로봇이 약국을 떠날 때(봉투 대조 뒤) 행인이 걷기 시작한다(`passerby_walker`의 `start_on_state`).
- `demo_harness.py`: `walkfix_rpp`, `walkfix_mppi` = `walk_*` + `walkers_start:=to_waiting_room`.

**측정**: `python3 scripts/sim/demo_harness.py walkfix_rpp walkfix_mppi --runs 5 --extra layout:=hospital_lobby_layout.yaml`, 2026-12-02 12:15–13:07, 절전 방지 잠금. 하네스 옆에서 `pose_logger.py`로 Gazebo 실제 자세 약 20 Hz 기록, `analyze.py`로 틈 계산(방법은 위 "RPP 행인 실제 접촉"과 같음: 로봇 원 r 0.20 m와 행인 충돌 박스 사이 거리, 0 이하 = 겹침, 접촉 센서 확인 아님).

| 회차 (실행 폴더) | 제어기 | passerby_1 최소 틈 | 겹침 표본 / 기간 | 최소 중심 거리 | passerby_2 최소 틈 | "collision ahead" 줄 수 |
|---|---|---|---|---|---|---|
| 121539 | RPP | −0.094 m | 106 / 5.32 s | 0.495 m | −0.008 m (2 / 0.05 s) | 15 |
| 122052 | RPP | −0.127 m | 167 / 8.42 s | 0.457 m | −0.028 m (15 / 0.96 s) | 17 |
| 122609 | RPP | −0.126 m | 125 / 6.29 s | 0.469 m | −0.002 m (1) | 9 |
| 123124 | RPP | −0.063 m | 21 / 1.02 s | 0.523 m | +0.648 m | 0 |
| 123637 | RPP | −0.127 m | 116 / 6.79 s | 0.464 m | +0.266 m | 11 |
| 124150 | MPPI | +0.071 m | 0 | 0.667 m | +0.983 m | – |
| 124701 | MPPI | −0.066 m | 49 / 2.43 s | 0.521 m | +0.407 m | – |
| 125212 | MPPI | +0.042 m | 0 | 0.638 m | +0.670 m | – |
| 125723 | MPPI | −0.041 m | 18 / 0.85 s | 0.555 m | +0.416 m | – |
| 130235 | MPPI | −0.050 m | 21 / 1.01 s | 0.544 m | +0.557 m | – |

| 항목 (각 5회) | RPP | MPPI |
|---|---|---|
| 결과 | 5/5 `done virtual_handover` | 5/5 |
| 미션 시간 (실제 s) | 187.3–192.5 (중앙 191.0) | 185.9–188.8 (중앙 187.3) |
| 출발점 복귀 | 5/5, 52.5–53.2 s, 0.066–0.136 m | 5/5, 52.9–53.1 s, 0.043–0.165 m |
| passerby_1 겹침(수 cm, 여러 표본) | 5회 | 3회 |
| passerby_1 최소 틈 | −0.127 ~ −0.063 m | −0.066 ~ +0.071 m |
| 겹침 기간 | 1.02–8.42 s | 0–2.43 s |
| 실제 최소 중심 거리 | 0.457–0.523 m | 0.521–0.667 m |
| 행인 멈춤 합계 (하네스) | 3.8–10.4 s | 3.3–6.8 s |
| Nav2 회복 동작 / 진행 실패 | 0 / 0 | 0 / 0 |

- passerby_1 최근접 시각이 10회 모두 시뮬 143.4–145.8 s로 모였다. 만남 조건 고정이 동작했다(10개 launch.log 모두 `passerby_walker: start on to_waiting_room` 1회).
- 같은 조건에서는 두 제어기 모두 passerby_1과 겹쳤다. MPPI가 덜 깊고(최대 6.6 cm vs 12.7 cm) 짧다(최대 2.4 s vs 8.4 s). 위 두 측정의 "겹침 RPP 2 vs MPPI 0"은 만남 조건 차이가 섞인 결과로 고쳐 읽는다.
- 불편 거리(틈 0.2 m 미만, CrowdNav discomfort) 안에 머문 시간(passerby_1+2 합): RPP 3.24–13.81 s, MPPI 2.16–5.36 s. 로봇 주행 거리: RPP 51.14–51.58 m, MPPI 52.07–52.32 m(약 0.8 m 길게 돌아감). `scripts/sim/plot_walker_contact.py` 출력, 입력 `~/Robot_Project/results/contact_poses_walkfix_20261202/walkfix_20261202_extract.json`(sha256 566d8f5f…0402c1), 그림 같은 폴더 `charts/`.
- 이번에는 RPP도 spin이 없었다. "collision ahead" 경고는 RPP 4회에서 9–17줄. MPPI는 이 경고를 내지 않는 제어기라 0은 비교 근거가 아니다.
- 원본: 하네스 `~/Robot_Project-walkers/results/demo/20261202-121539/`(summary.md, runs.csv, harness.log), 실행 폴더 `~/Robot_Project-walkers/data/runtime/demo/20261202-{121539,122052,122609,123124,123637,124150,124701,125212,125723,130235}`, 위치 기록·분석 `~/Robot_Project/results/contact_poses_walkfix_20261202/`(`poses_rpp/`, `poses_mppi/`, `contact_summary.txt`, Git 제외).

**미확인**

- 원인: 행인은 로봇이 앞 0.8 m 안에 들어오면 멈추는데(`pause_dist`), 멈춘 행인 옆을 지나는 경로가 행인 충돌 박스(앞쪽 0.34 m)와 겹친다. costmap inflation·로봇 반경 여유를 늘리면 줄어드는지는 재지 않았다.
- 행인은 set_pose로 옮기는 정적 모델이라 겹쳐도 밀리지 않는다. "충돌"이 아니라 "충돌 형상 겹침"이다.
- 5회씩이라 겹침 5/5 vs 3/5의 차이는 통계적으로 유의하지 않다(Fisher 정확 검정 양측 p≈0.44). passerby_1 최소 틈(위 표, RPP −0.127 ~ −0.063 m, MPPI −0.066 ~ +0.071 m)은 Mann-Whitney 정확 검정 양측 p = 0.016(U = 24/25, 2026-12-03 계산)으로 MPPI가 덜 가까이 갔다. 깊이·기간도 분포가 겹친다: MPPI 가장 깊은 회차(−6.6 cm, 2.43 s)가 RPP 가장 얕은 회차(−6.3 cm, 1.02 s)보다 깊고 길다.

## 복도 행인 4명에서 RPP vs MPPI 행인 접촉 — 2026-12-02

브랜치 `claude/project-thread-oeo0sa` 6eea985. Remote Control로 서버(`~/Robot_Project-walkers`, `colcon build --symlink-install`, `test_layout.py` 41 통과 1 건너뜀)에서 측정했다. 위 "만남 조건을 고정한" 측정과 같은 조건(`walkfix_*`, 행인은 로봇이 약국을 떠날 때 출발)에 걷는 행인만 2명 더했다.

**변경**

- `config/hospital_lobby_crowd_layout.yaml`(world `hospital_lobby_crowd`): 로비 레이아웃 사본 + passerby_3(x 7.6, y 15.0↔11.0, 0.7 m/s), passerby_4(x 10.4, y 11.0↔7.0, 0.6 m/s). 월드·지도는 `generate_world.py --layout hospital_lobby_crowd_layout.yaml`로 생성(지도는 `hospital_lobby.pgm`과 바이트 단위 동일).
- 첫 확인 실행(실행 폴더 `20261202-154821`)은 `appearance_registration_failed:multiple_people:2`로 실패했다. passerby_4가 (10.4, 7.0)에 서 있으면 출발점 카메라 정면 23°, 10.2 m로 복도 입구를 통해 보인다. 시작점을 북쪽 끝 (10.4, 11.0)으로 옮기고, 서 있는 행인이 출발점 카메라에 보이면 실패하는 `test_standing_passersby_out_of_home_view`를 더했다(옛 위치에서 실패, 새 위치에서 통과).
- `plot_walker_contact.py`: 원본 폴더 이름 인자, 불편 거리 시간은 모든 `passerby_*` 합계.

**측정**: `demo_harness.py walkfix_rpp`·`walkfix_mppi` 각 `--runs 5 --extra layout:=hospital_lobby_crowd_layout.yaml`, 2026-12-02 15:56–16:49, 절전 방지 잠금. 자세 기록·틈 계산 방법은 위와 같다(대상 passerby_1–4). 실시간 대비 0.980–0.981(자세 기록 sim/wall). 확인 실행(`20261202-155131`, MPPI)은 192.3 s 성공, 겹침 없음.

틈: 최소 틈(cm) / 겹친 시간(s, 틈 ≤ 0) / 20 cm 미만 시간(s).

| 회차 (실행 폴더) | 제어기 | 미션 (s) | 회복 동작 | passerby_1 | passerby_2 | passerby_3 | passerby_4 최소 틈 | 20 cm 미만 합계 (s) |
|---|---|---|---|---|---|---|---|---|
| 155649 | RPP | 196.4 | 0 | −12.7 / 9.40 / 11.02 | +63.4 / 0 / 0 | +1.0 / 0 / 6.24 | +176.1 | 17.26 |
| 160208 | RPP | 184.0 | 0 | −8.9 / 1.66 / 6.42 | +72.3 / 0 / 0 | +20.1 / 0 / 0 | +192.1 | 6.42 |
| 160718 | RPP | 191.8 | 0 | −12.7 / 8.45 / 10.92 | +1.9 / 0 / 2.43 | +9.0 / 0 / 2.53 | +178.4 | 15.88 |
| 161233 | RPP | 220.4 | spin·wait·backup·spin | −12.0 / 26.02 / 32.50 | +1.1 / 0 / 1.94 | −0.7 / 0.10 / 12.41 | +213.9 | 46.85 |
| 161817 | RPP | 190.8 | 0 | −12.1 / 5.37 / 8.52 | +0.1 / 0 / 0.86 | +8.1 / 0 / 3.79 | +178.9 | 13.17 |
| 162334 | MPPI | 188.7 | 0 | +5.5 / 0 / 4.34 | +28.0 / 0 / 0 | +10.1 / 0 / 2.22 | +199.8 | 6.56 |
| 162846 | MPPI | 186.2 | 0 | −6.3 / 1.16 / 3.47 | +97.4 / 0 / 0 | +11.5 / 0 / 2.01 | +201.6 | 5.48 |
| 163356 | MPPI | 187.3 | 0 | −0.5 / 0.30 / 2.91 | +73.8 / 0 / 0 | +9.2 / 0 / 7.47 | +209.2 | 10.38 |
| 163912 | MPPI | 187.2 | 0 | +4.4 / 0 / 2.91 | +75.4 / 0 / 0 | +11.5 / 0 / 1.97 | +202.4 | 4.88 |
| 164423 | MPPI | 188.0 | 0 | −5.2 / 1.02 / 3.58 | +66.7 / 0 / 0 | +11.9 / 0 / 1.96 | +201.0 | 5.54 |

| 항목 (각 5회) | 행인 2명 RPP | 행인 2명 MPPI | 행인 4명 RPP | 행인 4명 MPPI |
|---|---|---|---|---|
| 결과 | 5/5 | 5/5 | 5/5 | 5/5 |
| 겹침(0.2 s 넘게) 회차 | 5 | 3 | 5 | 3 |
| passerby_1 최소 틈 | −12.7 ~ −6.3 cm | −6.6 ~ +7.1 cm | −12.7 ~ −8.9 cm | −6.3 ~ +5.5 cm |
| passerby_1 겹친 시간 | 1.02–8.42 s | 0–2.43 s | 1.66–26.02 s | 0–1.16 s |
| 20 cm 미만 시간(행인 합계) | 3.24–13.81 s | 2.16–5.36 s | 6.42–46.85 s (중앙 15.88) | 4.88–10.38 s (중앙 5.54) |
| 미션 시간 | 187.3–192.5 s | 185.9–188.8 s | 184.0–220.4 s (중앙 191.8) | 186.2–188.7 s (중앙 187.3) |
| Nav2 회복 동작 | 0 | 0 | 1회차(4가지) | 0 |
| 주행 거리 | 51.14–51.58 m | 52.07–52.32 m | 51.12–52.44 m | 51.92–52.24 m |

- 겹침 회차 수는 2명과 같다(5 vs 3). 사람이 늘자 RPP의 불편 거리 시간이 늘고(중앙 약 2배), 1회는 passerby_1과 26 s 겹친 채 회복 동작 4번을 하고 220 s가 걸렸다. MPPI는 2명 때와 거의 같다.
- 겹침은 모두 passerby_1(정면) 또는 passerby_3(RPP 4회차 0.10 s, 기준 0.2 s 미만)에서 생겼다. passerby_4는 시작점을 옮긴 뒤 모든 회차에서 1.7 m 넘게 떨어져 있어 사실상 만나지 않았다. 실제로 로봇과 만난 행인은 3명이다.
- walker 노드의 최소 중심 거리: RPP passerby_1 0.41–0.46 m, passerby_3 0.51–0.76 m. MPPI passerby_1 0.57–0.63 m, passerby_3 0.66–0.76 m.
- 원본: 하네스 `~/Robot_Project/results/contact_poses_crowd_20261202/harness_rpp/`, `harness_mppi/`(runs.csv, summary.md), 실행 폴더 `~/Robot_Project-walkers/data/runtime/demo/20261202-{155649,160208,160718,161233,161817,162334,162846,163356,163912,164423}`, 자세 기록·분석 `~/Robot_Project/results/contact_poses_crowd_20261202/`(`poses_rpp/`, `poses_mppi/`, `contact_summary.txt`, `crowd_20261202_extract.json`, `rtf.txt`, `passerby_dist.txt`, `charts/`, Git 제외). 첫 확인 실행 실패 기록은 같은 폴더 `smoke_fail1/`.

**미확인**

- passerby_4가 로봇과 만나지 않아 "행인 4명"은 사실상 3명과의 만남이다. 만나게 하려면 출발 시점이나 경로를 다시 잡아야 한다.
- 5회씩이라 겹침 5/5 vs 3/5는 유의하지 않다(Fisher p≈0.44). RPP 불편 거리 시간 증가는 4회차(46.85 s)의 영향이 크다.
- 원인 가설(멈춘 행인 옆 경로가 충돌 박스와 겹침)과 inflation을 늘렸을 때의 효과는 재지 않았다.

## 복도 행인 4명(passerby_4 경로 수정)에서 RPP vs MPPI — 2026-12-02 밤

브랜치 `claude/project-thread-oeo0sa` 6be4bc8. 위 "복도 행인 4명" 측정에서 passerby_4(동쪽 벽 x 10.4)가 로봇과 1.7 m 넘게 떨어져 사실상 3명 조건이었다. passerby_4를 아래쪽 복도 가로지르기(y 7.3, x 7.0↔11.0, 0.6 m/s, 서 있는 위치 (7.0, 7.3))로 옮기고, 모든 행인 경로가 로봇 격자 경로(출발점→약국→대기실→출발점, 벽에서 0.6 m) 1.5 m 안을 지나는지 보는 `test_walk_paths_meet_the_robot_route`를 더했다(옛 passerby_4 2.88 m로 실패). 서버 `test_layout.py` 43 통과 2 건너뜀.

**측정**: `walkfix_rpp`·`walkfix_mppi` 각 5회, `--extra layout:=hospital_lobby_crowd_layout.yaml`, 2026-12-02 21:33–22:27, 확인 실행 `20261202-212803`(MPPI 190.1 s 성공, passerby_4 최소 틈 +1.6 cm). 실시간 대비 0.980–0.982. 방법은 위와 같다. 하네스 회복 칸은 `done`까지만 세므로 복귀 구간 회복 동작은 launch.log에서 다시 셌다.

틈: 최소 틈(cm) / 겹친 시간(s, 틈 ≤ 0) / 20 cm 미만 시간(s).

| 회차 | 제어기 | 미션 (s) | 복귀 (s) | 회복 동작 | passerby_1 | passerby_3 | passerby_4 | 20 cm 미만 합계 (s) |
|---|---|---|---|---|---|---|---|---|
| 213319 | RPP | 187.6 | 59.3 | 0 | −12.1 / 4.35 / 8.10 | +13.7 / 0 / 2.54 | −12.7 / 6.98 / 14.02 | 24.66 |
| 213836 | RPP | 185.6 | 56.2 | 0 | −9.2 / 1.35 / 5.09 | +23.7 / 0 / 0 | −0.7 / 0.10 / 9.07 | 14.16 |
| 214349 | RPP | 182.7 | 57.3 | 0 | −10.3 / 1.42 / 4.25 | +20.8 / 0 / 0 | +4.9 / 0 / 8.31 | 12.56 |
| 214901 | RPP | 196.3 | 58.0 | spin 1 | −12.7 / 13.49 / 18.65 | +18.6 / 0 / 1.27 | +2.4 / 0 / 9.51 | 29.43 |
| 215426 | RPP | 211.8 | 52.8 | 0 | −8.5 / 5.02 / 10.08 | +17.5 / 0 / 2.13 | −7.7 / 3.12 / 9.35 | 21.56 |
| 220004 | MPPI | 187.9 | 116.1 | spin 1 (복귀 중) | −11.1 / 2.32 / 4.38 | +20.3 / 0 / 0 | +0.8 / 0 / 8.86 | 13.24 |
| 220618 | MPPI | 185.9 | 53.2 | 0 | −3.5 / 0.95 / 4.00 | +10.2 / 0 / 4.70 | +2.9 / 0 / 6.17 | 14.87 |
| 221127 | MPPI | 186.8 | 52.9 | 0 | −6.7 / 1.77 / 3.84 | +19.9 / 0 / 0.10 | +0.7 / 0 / 7.35 | 11.29 |
| 221638 | MPPI | 189.2 | 77.5 | 0 | +4.4 / 0 / 4.21 | +23.3 / 0 / 0 | −18.6 / 22.23 / 32.29 | 36.50 |
| 222216 | MPPI | 188.2 | 52.7 | 0 | +3.9 / 0 / 3.69 | +18.5 / 0 / 0.30 | +1.7 / 0 / 8.68 | 12.67 |

passerby_2 최소 틈은 10회 모두 +22.6 cm 이상(20 cm 미만 0 s). 215426은 행인 출발이 시뮬 145.7 s로 다른 회차(약 122 s)보다 늦었다.

- passerby_4는 두 번 만난다. ① 출발점→약국: 걷기 전 서 있는 passerby_4 옆을 1–5 cm 틈으로 지나며 10회 모두 20 cm 미만 4.3–4.6 s, 겹침 0. 제어기와 무관한 고정값이다. ② 대기실→출발점: 걷는 passerby_4와 마주침. 복귀 구간 20 cm 미만 / 겹침(s): RPP 9.50/6.98, 4.75/0.10, 3.93/0, 5.00/0, 4.89/3.12. MPPI 4.25/0, 1.67/0, 2.74/0, 27.73/22.23, 4.21/0.
- MPPI 221638은 복귀 중 passerby_4와 22.2 s 겹쳤다(최소 −18.6 cm, walker 노드 중심 거리 0.09 m, 행인 멈춤 25.1 s, 복귀 77.5 s).
- 검정(각 5회, 양측): passerby_1 최소 틈 RPP −12.7 ~ −8.5 cm, MPPI −11.1 ~ +4.4 cm, Mann-Whitney p = 0.056. 20 cm 미만 시간 4명 합계 p = 0.55, passerby_1–3만 RPP 4.3–19.9 s vs MPPI 3.9–8.7 s p = 0.056. 겹침 회차 passerby_1 기준 5/5 vs 3/5 Fisher p = 0.44, 누구든 5/5 vs 4/5 p = 1.0. 주행 거리 RPP 51.1–52.2 m, MPPI 52.0–54.4 m.
- 정리: MPPI가 정면·옆 행인(passerby_1–3)에게 덜 다가가는 경향은 남지만, 가로지르는 행인(passerby_4)에서는 MPPI도 크게 겹친 회차가 있어 4명 합계로는 차이가 없다.
- 원본: `~/Robot_Project/results/contact_poses_crowd2_20261202/`(`harness_rpp/`, `harness_mppi/`, `harness_smoke/`, `poses_*`, `contact_summary.txt`, `stats.txt`, `p4_legs.txt`, `rtf.txt`, `passerby_dist.txt`, `crowd2_20261202_extract.json`, `charts/`, Git 제외), 실행 폴더 `~/Robot_Project-walkers/data/runtime/demo/20261202-{212803,213319,213836,214349,214901,215426,220004,220618,221127,221638,222216}`.

**미확인**

- passerby_4의 서 있는 위치가 출발 경로 바로 옆이라 정지 접근(회당 약 4.5 s)이 4명 합계에 섞인다. 서 있는 위치를 동쪽 끝으로 옮기면 출발점 카메라 시야 검사를 다시 해야 한다.
- 그림 1–3은 passerby_1만, 그림 4는 4명 합계(정지 접근 포함)다.
- MPPI 221638의 큰 겹침 원인(행인이 멈춘 자리와 로봇 경로가 겹친 시점)은 영상으로 확인하지 않았다.

## 개선 A: 여유 거리 확대(inflation 0.9 m) — 2026-12-02~03

브랜치 `claude/project-thread-oeo0sa` 4cfc723. `nav2_extra:=nav2_wide_inflation.yaml`(local·global inflation_radius 0.9, cost_scaling_factor 2.0, 실행 중 `ros2 param get`으로 확인), 하네스 `wide_rpp`·`wide_mppi` 각 5회, 장면은 위 "passerby_4 경로 수정"(crowd2)과 같다. 2026-12-02 23:28–12-03 00:31, 실시간 대비 0.981–0.982. 확인 실행 `20261202-232101`(MPPI, 232.0 s, 두 문 모두 통과).

틈: 최소 틈(cm) / 겹친 시간(s) / 20 cm 미만 시간(s).

| 회차 | 제어기 | 미션 (s) | 복귀 (s) | 진행 실패 | 경로 (m) | passerby_1 | passerby_2 | passerby_3 | passerby_4 | 20 cm 미만 합계 (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| 232818 | RPP | 196.6 | 91.6 | 0 | 61.66 | −5.4 / 1.06 / 12.56 | +6.3 / 0 / 1.27 | +72.0 / 0 / 0 | +0.5 / 0 / 4.94 | 18.77 |
| 233419 | RPP | 197.1 | 120.3 | 0 | 66.27 | −2.4 / 3.16 / 12.49 | −4.1 / 1.52 / 4.01 | +76.7 / 0 / 0 | +7.8 / 0 / 5.14 | 21.64 |
| 234047 | RPP | 197.1 | 90.3 | 0 | 60.10 | −11.9 / 7.52 / 14.86 | +23.0 / 0 / 0 | +66.0 / 0 / 0 | +5.1 / 0 / 4.50 | 19.36 |
| 234644 | RPP | 235.4 | 86.1 | 1 | 61.62 | −5.1 / 8.29 / 22.21 | +46.2 / 0 / 0 | +21.5 / 0 / 0 | +28.4 / 0 / 0 | 22.21 |
| 235318 | RPP | 190.5 | 108.3 | 0 | 62.84 | −3.8 / 0.85 / 11.74 | +54.3 / 0 / 0 | +14.1 / 0 / 1.28 | +2.1 / 0 / 2.73 | 15.75 |
| 235930 | MPPI | 209.5 | 106.7 | 1 | 65.70 | −6.8 / 5.79 / 21.89 | +19.3 / 0 / 0.05 | +51.9 / 0 / 0 | +2.3 / 0 / 5.10 | 27.04 |
| 000558 | MPPI | 205.2 | 98.2 | 0 | 63.83 | −0.7 / 2.69 / 17.10 | +0.4 / 0 / 2.08 | +18.5 / 0 / 0.61 | −10.7 / 2.18 / 5.18 | 24.97 |
| 001212 | MPPI | 209.4 | 106.8 | 0 | 64.24 | +0.3 / 0 / 15.55 | +12.4 / 0 / 0.76 | +64.7 / 0 / 0 | +4.2 / 0 / 4.49 | 20.80 |
| 001840 | MPPI | 208.9 | 97.3 | 0 | 63.34 | +1.0 / 0 / 7.64 | −2.0 / 1.02 / 4.44 | +5.9 / 0 / 5.69 | +9.6 / 0 / 4.98 | 22.75 |
| 002459 | MPPI | 206.6 | 96.0 | 0 | 62.80 | −7.4 / 0.51 / 9.57 | +4.6 / 0 / 1.42 | −6.0 / 1.46 / 3.92 | −3.6 / 0.41 / 4.57 | 19.48 |

(000558–002459는 2026-12-03 실행 폴더.) Nav2 회복 동작은 복귀 구간 포함 10회 모두 0.

| 기본(crowd2) → 확대 (각 5회, Mann-Whitney 양측) | RPP | MPPI |
|---|---|---|
| passerby_1 겹침 회차 | 5 → 5 | 3 → 3 |
| passerby_1 최소 틈 | −12.7~−8.5 → −11.9~−2.4 cm (p 0.056) | −11.1~+4.4 → −7.4~+1.0 cm (p 0.84) |
| 20 cm 미만 시간, passerby_1–3 | 4.3–19.9 → 13.0–22.2 s (p 0.095) | 3.9–8.7 → 14.9–21.9 s (p 0.008) |
| 주행 거리 | 51.1–52.2 → 60.1–66.3 m (p 0.008) | 52.0–54.4 → 62.8–65.7 m (p 0.008) |
| 미션 시간 | 182.7–211.8 → 190.5–235.4 s (p 0.15) | 185.9–189.2 → 205.2–209.5 s (p 0.008) |
| 복귀 시간 | 52.8–59.3 → 86.1–120.3 s (p 0.008) | 52.7–116.1 → 96.0–106.8 s |

- 결론: 전역 inflation 확대는 겹침을 줄이지 못했고, 사람 가까이 머문 시간·경로·시간만 늘었다. 확대 조건 안에서 RPP와 MPPI는 모든 지표에서 유의한 차이가 없다(p ≥ 0.095).
- 원인(자세 기록): 늘어난 거리는 대부분 복귀 구간(약 11 m → 18–23 m). 로봇이 대기실 문 앞 (8, 8.3)에서 passerby_4 횡단선 앞을 머뭇거리고, 복도 동쪽(x≈10)으로 내려가 접수 데스크 남쪽으로 돌아 출발점에 간다. 기본 설정에서는 데스크 북쪽 약 1.6 m 틈을 지났다. 머뭇거리는 동안 passerby_1과 복귀 구간에서도 마주쳐 겹침이 생겼다.
- 좋아진 점: 출발 구간에서 서 있는 passerby_4와의 틈이 +1–5 cm에서 +33–37 cm로 늘었다(20 cm 미만 0 s). 정지한 사람에게는 효과가 있고, 움직이는 사람에게는 없다.
- 원본: `~/Robot_Project/results/contact_poses_wide_20261202/`(`harness_*`, `poses_*`, `contact_summary.txt`, `compare.txt`, `param_check.out`, `charts/`, Git 제외). 그림 3은 passerby_1 최근접 ±20 s라 일부 회차는 복귀 구간을 그린다.

**미확인**: local costmap만 키우거나 MPPI CostCritic 가중치를 바꾸는 방법은 재지 않았다.

## 시연 재식별 기본값 main 이식과 시연 구성 리허설 5회 — 2026-12-03

브랜치 `claude/project-thread-3slutk` adf2348 = main 01cb587 + `claude/project-thread-58ohc1`의 재식별 기본값(유채색 밝기 3구간 `chroma_val_bins: 3`, `min_score` 0.76, `min_common_parts` 2). 시연 구성: `demo_harness.py walk_mppi --runs 5 --extra layout:=hospital_lobby_layout.yaml --extra llm:=true --extra screen:=true`(MPPI, 행인, 장식 인물, LLM 안내, 로봇 화면). 서버 `~/Robot_Project-walkers`, `systemd-inhibit` + 분리 백그라운드.

| 회차 | 결과 | 미션 | obs_1 HOLD 최고 | obs_2 MATCH(+재확인) | 행인 최소(AMCL) / 멈춤 | 회복 | LLM |
|---|---|---|---|---|---|---|---|
| 1 | done | 185.6 s | 0.186 | 0.830, 0.835 | 0.73 m / 1.6 s | 0 | 문장 틀 (503, 3.01 s) |
| 2 | done | 186.6 s | 0.188 | 0.829, 0.836 | 0.71 m / 2.1 s | 0 | 문장 틀 (503, 6.61 s) |
| 3 | done | 185.4 s | 0.186 | 0.830, 0.834 | 0.88 m / 0 s | 0 | 문장 틀 (503, 5.03 s) |
| 4 | done | 185.0 s | 0.182 | 0.830, 0.831 | 0.81 m / 0 s | 0 | 문장 틀 (503, 10.71 s) |
| 5 | done | 185.0 s | 0.188 | 0.828, 0.836 | 0.87 m / 0 s | 0 | 문장 틀 (503, 3.68 s) |

- 5/5 `done virtual_handover`, 미션 185.0–186.6 s, 복귀 5/5(53.0–53.2 s, 0.061–0.161 m), 진행 실패 0, 감시 노드 개입 0.
- 외형 등록 특징 버전 `hsv-hist/0743ccf4d392`(5회 모두, DB `feature_version`). 이전 main 설정은 `hsv-hist/cb161b103c58`.
- MATCH 점수는 이전 설정 0.87–0.88에서 0.83대로 낮아졌지만 기준 0.76보다 높다. 방해 인물 HOLD 최고 0.182–0.188.
- LLM: 02:15–02:40 KST에 Gemini 무료 등급이 5회 모두 HTTP 503. 모두 문장 틀로 대체됐고 배송에는 영향이 없다. 시연 전 API(유료 키 등) 결정이 필요하다.
- 종료 단계(done 이후)에만 오류: gz sim exit −11 5/5, Python 노드 RCLError("context is not valid") 9건(qr_scanner 3, appearance 2, mission·pharmacy·approach_planner·scenario 각 1). 미션 중 오류 0건.
- 원본: `~/Robot_Project-walkers/results/demo/20261203-021442/`, 실행 디렉터리 `data/runtime/demo/20261203-021442`, `021953`, `022502`, `023012`, `023522`. 종료 오류 모음은 서버 Remote Control scratchpad `shutdown/shutdown_errors.txt`. 잘못된 커밋으로 시작했다 멈춘 실행(`20261203-021324`)은 제외.

**종료 오류 정리** (같은 브랜치, 리허설 뒤 수정)

- Python 노드 RCLError: launch가 SIGINT로 rclpy 컨텍스트를 먼저 닫은 뒤 `rclpy.spin()`이 한 번 더 돌며 `failed to initialize wait set: the given context is not valid`를 던졌다. `main()`이 KeyboardInterrupt·ExternalShutdownException만 잡아 새어 나갔다. passerby_walker·robot_screen·guidance와 같은 방식으로 나머지 노드(mission, qr_scanner, pharmacy, appearance, approach_planner, scenario_node, nav2_bringup_watchdog, check_depth)에도 "컨텍스트가 이미 닫혔으면 조용히 끝냄"을 넣었다. `test_shutdown_guard.py`가 `rclpy.spin(`을 쓰는 모든 노드에 이 처리가 있는지 검사한다. guidance_node는 LLM 응답 중 종료되면 발행하지 않고 끝낸다(저장 파일은 남음).
- gz sim exit −11: 직전 로그에 gz 자체 오류가 없고 SIGINT 종료 중에만 난다(5/5, 미션 중 0). 저장소 코드로 고칠 수 있는 부분을 찾지 못했다. 소프트웨어 렌더링(Ogre2)·센서 종료 순서 문제로 추정하며 미확인. 결과 판정에는 영향이 없다.
- 수정 확인(9aefc20, `walk_mppi --runs 1 --extra layout:=hospital_lobby_layout.yaml --extra screen:=true`, LLM 끔): `done virtual_handover` 184.6 s, launch.log Traceback 0건(리허설 5회는 9건). 'process has died'는 gz sim −11 1줄뿐이고 나머지 23개 프로세스는 "finished cleanly". 원본 `~/Robot_Project-walkers/results/demo/20261203-024320/`.

## 하네스 판정 보강 (Codex 리뷰 대조) — 2026-12-03

main abfff73 기준 하네스 검토(Codex) 지적 4건을 코드에서 확인했고 모두 맞았다. 브랜치 `claude/project-thread-xm2dj2`에서 고쳤다.

- `prep_timeout`: 기대 판정이 종료 상태(`failed preparation_timeout`)만 봤다. 이제 출발점 복귀 성공도 요구한다.
- `late_nav2`·`late_nav2_nosettle`: `run_delivery_demo.sh`가 주입 명령의 종료 코드를 버렸다. 이제 `hook.log`에 `== pre-start exit=N`을 남기고, 0이 아니면 어떤 시나리오든 실패로 센다. 주입이 효과가 없었던 실행(Nav2 대기 약 0.1 s)도 실패로 세도록 Nav2 대기 ≥ 2 s를 요구한다.
- 복귀 결과: 셸과 파서가 `return_home` 줄 뒤의 첫 `bt_navigator` 결과를 썼다. 취소된 이전 목표의 `Goal canceled`가 먼저 오면 복귀 실패로 기록됐다. 이제 복귀 목표로 시작한 `Begin navigating ... to (x, y)` 줄 뒤의 첫 결과를 쓴다(`demo_log_parse.find_return`, 셸은 `demo_log_parse.py --return`을 호출).
- 종료 코드: `--parse-only`와 반복 실행이 결과와 관계없이 0을 반환했다. 이제 기대와 다른 실행이 있거나 실행이 없으면 1이다.
- 검증: 클라우드 컨테이너(ROS 없음) `pytest scripts/sim` 18 passed(새 합성 로그 테스트: 취소 뒤 복귀 성공, 복귀 취소된 prep_timeout, 주입 실패·미적용, 종료 코드).
- 이전 결과에 대한 영향: `done` 실행은 복귀 직전 목표(전달 접근)가 이미 성공으로 끝나 취소 결과가 끼지 않으므로 복귀 집계가 바뀌지 않는다. 2026-11-30 하네스 기록의 `prep_timeout`·`late_nav2` 1회씩은 복귀 성공과 주입 성공을 따로 확인해 적었다. 서버 원본 로그를 새 파서로 다시 읽지는 않았다.
- 서버 확인(b935ebb, 작업 폴더 `~/Robot_Project-pr60`, colcon build 6개 패키지 오류 0): apt OpenCV 4.6.0에서 delivery_mission 54 passed(QR 5개 포함), 나머지 패키지와 `scripts/sim` 123 passed·2 skipped. 하네스 3회 모두 종료 코드 0, 기대 결과 1/1.
  - `walk_mppi`(로비, `llm:=true screen:=true`): `done virtual_handover`, 복귀 succeeded 53.0 s(0.099 m). Gemini 503 → 문장 틀, `guidance shown ... source=template`. `results/demo/20261203-234143`.
  - `prep_timeout`: `failed preparation_timeout` + 복귀 succeeded 54.6 s(0.091 m). 이 실행은 planner_server change_state 응답 유실로 감시 노드가 1회 개입해 Nav2 대기 19.0 s. `--parse-only ... --expect-return` 종료 코드 0, `--expect done` 1. `results/demo/20261203-234714`.
  - `late_nav2`: 주입 reset·direct-up 모두 exit=0, Nav2 대기 16.0 s, `done` + 복귀 succeeded 36.8 s(0.094 m). `results/demo/20261203-235121`.
  - 세 실행 모두 `return_home -> home (x, y)`와 `Begin navigating ... to (x, y)` 좌표 표기가 같아 복귀 결과가 `no_result` 없이 읽혔다.

## 기본 로봇 TurtleBot 4 전환과 TB4 시연 구성 검증 — 2026-12-06~07

사용자 결정으로 로봇을 TurtleBot 4로 고정했다. 이전 리허설 5회(2026-12-03)와 하네스 판정 보강 확인은 모두 `delivery_bot`이었으므로 같은 항목을 TB4로 다시 확인했다. 브랜치 `claude/project-thread-0b8ld8`(main 3ef851a + 1ce3847), 서버 `~/Robot_Project-pr60`, `colcon build --symlink-install`, `systemd-inhibit` + 분리 백그라운드, 한 번에 1회.

**바꾼 것 (1ce3847)**: `hospital.launch.py`·`nav2.launch.py`·`delivery_demo.launch.py`의 `robot` 기본값을 `turtlebot4`로(choices 순서도 turtlebot4 먼저), `robots.yaml`에서 turtlebot4를 맨 앞에, `test_robots.py`의 기본 로봇 확인, README·`hospital_sim/README.md`·주석 예시. `delivery_bot`은 `robot:=delivery_bot`으로 남는다. 서버에서 `ros2 launch ... --show-args` 세 파일 모두 `(default: 'turtlebot4')`.

**빌드·테스트**: colcon build 6개 패키지 오류 0. pytest delivery_mission 54, hospital_sim 57 passed·2 skipped, patient_perception 30, target_navigation 18, `scripts/sim` 18 passed(이전과 같은 177개).

**TB4 확인 근거**: 아래 모든 실행의 `launch.log`에 `/model/turtlebot4/tf` 브리지 줄이 1개, `delivery_bot` 줄 0개. 23:51·23:57 두 회는 `robot:=turtlebot4`를 붙였고, 01:02 이후 8회는 `robot:=` 없이 바뀐 기본값으로 떴다(`env.txt`의 args).

**시연 구성** `walk_mppi`(MPPI, 행인, 장식 인물) + `layout:=hospital_lobby_layout.yaml llm:=true screen:=true`

| 실행 | robot 인자 | 결과 | 미션 | 처방/봉투 QR | 등록 전신 검사 | obs_1 HOLD 최고 | MATCH(+재확인) | 안내 출처(지연) | 행인 최소 / 멈춤 | 회복 | 복귀 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 20261206-235159 | turtlebot4 | done | 186.9 s | 1/1, 1/1 | 발 -0.04, 위 1.74 m ok | 0.210 | 0.788, 0.818 | llm (11.61 s) | 0.77 m / 1.4 s | 0 | 53.1 s, 0.085 m |
| 20261206-235712 | turtlebot4 | done | 186.7 s | 1/1, 1/1 | 같음 | 0.210 | 0.786, 0.816 | llm (7.46 s) | 0.76 m / 1.3 s | 0 | 53.0 s, 0.171 m |
| 20261207-010259 | 없음(기본) | done | 187.4 s | 1/1, 1/1 | 같음 | 0.207 | 0.786, 0.818 | llm (4.54 s) | 0.77 m / 1.1 s | 0 | 53.2 s, 0.113 m |
| 20261207-010811 | 없음(기본) | done | 186.7 s | 1/1, 1/1 | 같음 | 0.209 | 0.800, 0.819 | llm (13.07 s) | 0.63 m / 4.1 s | 0 | 52.8 s, 0.093 m |
| 20261207-011322 | 없음(기본) | done | 185.8 s | 1/1, 1/1 | 같음 | 0.208 | 0.783, 0.815 | llm (11.80 s) | 0.76 m / 1.2 s | 0 | 53.5 s, 0.107 m |

- 5/5 `done virtual_handover`, 미션 185.8–187.4 s(`delivery_bot` 리허설 185.0–186.6 s), 복귀 5/5, `partial_body` 거부 0, `locate` 10/10 ok, Failed to make progress 0, Nav2 회복 동작 0, change_state 응답 유실 0.
- 재식별: MATCH 0.783–0.819로 `delivery_bot`(0.828–0.836)보다 낮고 기준 0.76과의 차이가 최소 0.023이다. 방해 인물 HOLD 최고 0.207–0.210(`delivery_bot` 0.182–0.188). 대상과 방해 인물 사이 간격은 0.57 이상.
- LLM: Gemini 3 Flash 5/5 `source=llm`(지연 4.5–13.1 s), `guidance shown ... source=llm` 5/5.
- 로봇 화면: `localhost:8090/state.json`을 2초마다 기록(`results/tb4/screen_poll_20261207.jsonl`, 01:02 이후 3회와 아래 예외 시나리오 3회). 배송 실행마다 대기 중 → 약국으로 이동 → 대기실로 이동 → 환자 찾는 중 → 환자에게 이동 → 약 전달(안내 llm) → 전달 완료 순서로 바뀌었다. 약 전달 화면은 약 10 s(`handover_wait_s`) 유지.
- 종료: 5회 모두 Traceback 0, 'process has died'는 gz sim −11 1줄뿐(이전과 같은 종료 단계 문제).
- 로그 하나씩 확인: 약 봉투 대조 `virtual_pharmacy: bag check <id>: ok` 5/5. `locate` 위치 (5.35–5.47, 10.76–10.85)로 모두 환자 A 좌석 (5.5, 11.0) 근처(방해 인물은 1.5·3.5 m 좌석). 등록 때 `body_check_unavailable` 0회. DB `deliveries` 상태 `done`, 특징 버전 `hsv-hist/0743ccf4d392`(12/3 `delivery_bot` 리허설과 같음), 이벤트 순서 registered → … → handover → done 5회 같음. 안내 문장(`data/runtime/guidance/<id>.json`)의 약 이름·용량·횟수·시점·기간이 `data/examples/records/MOCK-RX-001.json`(모의항생제A 500mg, 1캡슐, 1일 3회, 식후 30분, 5일)과 맞고 `rejected_text` 없음.
- [ERROR] 줄: 5회 모두 gz sim −11 1줄. [WARN] 줄: controller_server 시작 시 설정 안내 3줄(verbose 없음, goal/progress checker 기본값)과 1회의 'Control loop missed its desired rate' 1줄뿐.

**예외 시나리오** (같은 extra, robot 인자 없음)

| 시나리오 | 실행 | 결과 | 주입 exit | Nav2 대기 | 복귀 | 판정 |
|---|---|---|---|---|---|---|
| prep_timeout | 20261207-011832 | failed preparation_timeout (113.3 s) | — | 0 s | 85.3 s, 0.128 m | 통과 |
| late_nav2 | 20261207-012301 | done | pre 1, post 1 | 0 s | 52.7 s | 판정 불가(아래) |
| late_nav2 | 20261207-013452 | done (200.0 s) | 0, 0 | 13.0 s | 52.9 s, 0.091 m | 통과 |
| late_nav2 | 20261207-014020 | done (199.9 s) | 0, 0 | 12.0 s | 53.4 s, 0.130 m | 통과 |
| late_nav2_nosettle | 20261207-012843 | done (199.9 s) | 0, 0 | 12.0 s | 52.5 s, 0.068 m | 통과 |

- prep_timeout 화면 기록: 약국으로 이동 → 조제 대기 → 전달 실패. 복귀 85.3 s는 로비 약국(9.0, 18.8)에서 출발점까지라 길다(가는 길 82 s와 비슷). 12/3 `delivery_bot` 54.6 s는 소형 월드였다.
- late_nav2 첫 회: 기동 중 amcl·planner_server의 change_state 응답이 유실돼 lifecycle_manager_navigation이 응답하지 않았고, 주입 `reset`이 30 s 시간 초과(exit 1)로 실패했다. 감시 노드가 Nav2를 켜서 배송은 끝났지만 주입이 적용되지 않아 하네스가 기대와 다름으로 셌다. 같은 시나리오를 2회 다시 돌려 2/2 통과. 이번 TB4 11회 중 응답 유실은 2회(이 실행과 아래 무효 실행)다.
- 예외 시나리오 4회 모두 안내 `source=llm`, Traceback 0. [ERROR] 줄: late_nav2_nosettle의 'Initial robot pose is not available'과 좌표 변환 외삽 1줄(이 시나리오가 일부러 만드는 상황, 주행 재시도로 완료), late_nav2 첫 회의 'Unable to start transition'(이미 켜진 노드에 주입한 direct-up), 나머지는 gz sim −11뿐. 약 봉투 대조는 배송 4회 모두 ok, prep_timeout은 조제 전에 끝나 봉투 단계 없음.

**무효로 뺀 실행**

- `20261206-234714`(TB4, done 205.6 s): 실행 중 내가 `run_delivery_demo.sh` 주석을 고쳐 bash가 103번째 줄에서 문법 오류를 내고 정리 트랩이 복귀 9.8 s 만에 launch를 끝냈다(`harness.out`). 같은 시각 사용자가 띄운 `delivery_bot` 실행(`20261206-234440`, `headless:=false`, 도메인 0)이 8090 포트를 쓰고 있어 이 실행의 robot_screen_node가 시작 직후 죽었다. map_server change_state 응답 유실로 감시 노드 개입 1회.

**미확인**

- Gazebo 화면(`headless:=false`)과 화면 녹화를 함께 켠 TB4 실행 시간. 위 결과는 모두 headless다.
- MATCH 여유(최소 0.023)가 다른 조명·각도에서 유지되는지.

- 원본: 하네스 `~/Robot_Project-pr60/results/demo/20261206-234714/`, `20261207-010259/`, `20261207-011832/`, `20261207-013452/`(runs.csv, summary.md), 하네스 로그 `~/Robot_Project-pr60/results/tb4/`(`harness_20261206.log`, `batch2_20261207.log`, `batch3_late_nav2_20261207.log`, `screen_poll_20261207.jsonl`), 실행 폴더 `~/Robot_Project-pr60/data/runtime/demo/<실행>/`(launch.log, status.log, summary.txt, env.txt, hook.log).

## Gazebo 화면 측정, Chrome 서버 정지, 시연 화면 보완과 구성 통일 — 2026-12-07 새벽

브랜치 `claude/project-thread-0b8ld8`, 서버 `~/Robot_Project-pr60`. 모두 TurtleBot 4.

**Gazebo 화면을 켠 측정** (`headless:=false` + RViz, 브라우저·화면 녹화 없음, 02:35–02:51): `walk_mppi` 로비 `llm:=true screen:=true` 3/3 `done`, 미션 186.8 / 187.6 / 187.4 s(headless 5회 185.8–187.4 s), 복귀 3/3(52.9–53.7 s), 안내 3/3 `source=llm`, MATCH 0.785–0.821, 회복 0, Traceback 0, 감시 노드 개입 0. 부하(loadavg 1분) 최대 26.3(32코어). 원본 `results/demo/20261207-023529/`, 실행 `data/runtime/demo/20261207-{023529,024043,024557}`, 부하 `results/tb4/gui/loadavg_*0235*.txt`.

**Chrome이 서버를 두 번 멈춤** (원인 확인, 사용 중단)

- 02:20(재부팅 02:22): 로봇 화면용 `google-chrome --app=http://localhost:8090`가 뜬 직후 커널 `nouveau ... gr: TRAP_CCACHE [FAULT] ... ch 9 [chrome[34310]]`, `chrome failed to idle channel`, PGRAPH TLB flush timeout이 이어지고 시스템이 멈췄다.
- 02:25(재부팅 02:30): `--disable-gpu`와 `LIBGL_ALWAYS_SOFTWARE=1`을 줘도 같은 오류(`chrome[4892]`). 두 번 모두 오류를 낸 프로세스는 Chrome뿐이고 Gazebo·RViz·GNOME 화면 녹화(D-Bus `ScreencastArea`)는 그 전 50 s 동안 오류가 없었다.
- 원본 `results/tb4/gui/crash_20261207-0219/`, `crash_20261207-0224/`(kernel_nouveau.txt 등). 이 서버(G210, nouveau)에서는 Chrome을 쓰지 않는다. 화면 녹화는 사용자 요청으로 하지 않았다.
- Firefox(snap 147, 전용 프로필 `~/firefox-robot-screen`, `gfx.webrender.software`·`layers.acceleration.disabled`·`webgl.disabled`): 03:06부터 켜 두는 동안 nouveau 오류 0건(확인 계속). 이 세션(Claude 앱 AppArmor 제약)에서는 snap Firefox에 신호를 보낼 수 없어(`kill` 허가 거부) 오류 감시 후 강제 종료는 사용자가 직접 실행할 때만 동작한다.

**시연 화면 보완** (사용자 요청)

- 환자 A 걷기: `scenario_node`가 layout `seat_walk`가 있으면 등록 뒤 접수대 → 로비 → 복도 → 대기실 문 → 의자까지 sim 시간 0.9 m/s로 걷고 의자 앞에 서서 멈춘다(로봇이 앞 0.8 m 안이면 기다림). 첫 실행 14.5 s 걸어 도착, 멈춤 0 s, 배송 `done` 190.2 s, MATCH 0.800/0.819(`data/runtime/demo/20261207-025645`).
- 시연용 RViz `hospital_bringup/rviz/demo.rviz`, `delivery_demo.launch.py rviz:=true`: 지도, AMCL 화살표, footprint, 전역·지역 경로, costmap, 라이다, 로봇 카메라, `/perception/debug_image`, MPPI 후보·최적 궤적(`nav2_extra:=nav2_mppi_visualize.yaml`, `/trajectories`). 소프트웨어 GL에서 RViz가 `indexed_8bit_image` 셰이더 링크 경고 1줄을 낸다(`MESA_GL_VERSION_OVERRIDE`로도 같음). 지도가 실제로 그려지는지는 화면으로 확인하지 못했다.
- Gazebo 화면이 로봇을 따라감: `headless:=false`이면 `/gui/follow`(+ offset −3, 0, 2.5). 로그 `gui_follow: following turtlebot4`.
- TB4 겉모습: 기둥·상판·약 보관함을 `visibility_flags`로 센서에서 빼려 했지만 rgbd_camera는 `visibility_mask`를 적용하지 않았다(출발점 RGB에서 상판이 화면 위쪽을 가림, `results/tb4/vis/compare.png`). 카메라 근평면(0.1 m) 뒤(x ≤ −0.07)로 기둥 2개와 약 보관함(높이 약 0.56 m)을 옮기고 다시 비교: 깊이 동일, RGB는 48만 화소 중 7화소만 최대 6/255 차이, 라이다 차이는 같은 모델 두 실행 사이와 같은 잡음 수준(`results/tb4/vis/{before,after2,after2b}`).
- 환자용 로봇 화면(`robot_screen_node`): 6단계 진행 표시, 상태별 환자 문구(가린 이름 "김*록님"), 등록 프레임에서 자른 옷차림 사진(DB `appearance_path`), 약 전달 때 약사 확인 기록(`records`)의 약·1회량·횟수·시점·기간 카드와 안내 문장. 내부 용어(LLM, 점수, 배송 번호)는 화면에 없다. 실제 배송 기록으로 그린 스크린샷 `results/tb4/ui/ui_*.png`(Firefox headless, nouveau 오류 0).

**시연 구성 통일**: `scripts/sim/demo_args.txt` 한 곳(robot turtlebot4, 로비, MPPI + 궤적 표시, 행인·장식, LLM, 로봇 화면 노드, Gazebo 화면, RViz). `scripts/sim/run_demo.sh`가 절전 방지로 1회 실행하고 50 s 뒤 `open_robot_screen.sh`(Firefox)를 연다. `demo_harness.py`의 모든 시나리오가 이 목록에서 시작하고 시나리오·`--extra`가 같은 키를 덮어쓴다(`--no-demo-base`면 이전 기본값). 이 구성으로 시연 5회 + prep_timeout + late_nav2 2회 + late_nav2_nosettle 검증을 03:15에 시작했다(결과는 다음 기록).

**미확인**: RViz 지도·costmap이 소프트웨어 GL에서 실제로 보이는지(사용자 화면 확인 필요), Firefox 장시간 안정성, 통일 구성 반복 결과.

## 공식 검증: TB4 + 기둥 통일 시나리오, MPPI vs RPP 각 20회 — 2026-12-07

브랜치 `claude/project-thread-0b8ld8`, 서버 `~/Robot_Project-pr60`. 모든 회차는 `scripts/sim/demo_args.txt`의 같은 시나리오를 썼다(로봇 `turtlebot4_mast`, 로비, 행인·장식 인물, LLM 안내, 로봇 화면, Gazebo·RViz 화면, 환자 A QR 보여 주기 → 물러서기 → 등록 → 대기실까지 걷기, 복귀 뒤 A 외형 삭제와 다음 환자 B의 QR·등록). 차이는 제어기뿐이다. MPPI는 `controller:=mppi nav2_extra:=nav2_mppi_visualize.yaml`, RPP는 `controller:=rpp`로 돌렸다.

**실행 이력**: MPPI 20회와 예외 4회는 04:11–06:50에 끝났다. 처음 RPP 20회는 빈 인자 `nav2_extra:=`를 ros2 launch가 거부해 모두 기동 중 종료됐다(무효, `results/demo/official_20261207/rpp_failed_launch/`). 3950543로 고친 뒤 08:26에 다시 돌렸다. 08:38에 서버가 멈춰 재부팅됐다(커널 `nouveau ... TRAP_MP_EXEC ... gnome-shell`; Gazebo·RViz·Firefox 화면 실행 중 스크린샷 작업이 겹친 때). 그래서 08:48부터 3~20회를 이어서 돌렸다. RPP 5회차(09:11)부터는 배송 초기화 뒤 행인을 멈추는 수정(6e23231)과 화면 문구 수정이 들어갔다. 이 둘은 배송이 끝난 뒤에만 영향을 준다.

| 항목 | MPPI (20) | RPP (20) | Mann–Whitney p |
|---|---|---|---|
| 배송 `done` | 20/20 | 20/20 | |
| 미션 시간 s | 191.7–209.7, 중앙 193.2 | 193.7–214.8, 중앙 195.7 | 0.0002 |
| 복귀(summary.txt) | 20/20, 52.7–116.5 s, 중앙 53.3 | 20/20, 53.4–61.1 s, 중앙 53.9 | <0.0001 |
| 복귀 위치 오차 m | 0.04–0.16, 중앙 0.11 | 0.06–0.17, 중앙 0.12 | |
| 행인 최소 거리 m (중심 간) | 0.55–0.79, 중앙 0.77 | 0.39–0.69, 중앙 0.48 | <0.0001 |
| 행인 멈춤 s | 0–4.9, 중앙 1.35 | 2.4–7.6, 중앙 5.1 | <0.0001 |
| Nav2 회복 동작 / 진행 실패 | 0 / 4 (1회차, 복귀 116.5 s) | 0 / 0 | |
| change_state 응답 유실 | 1회 | 1회 | |
| MATCH | 0.82–0.84 (n=42) | 0.83–0.84 (n=41) | |
| 첫 HOLD 최고(다른 사람) | 0.18–0.19 | 0.18–0.20 | |
| 환자 A 위치 추정 오차 최대 m | 0.20–0.26 | 0.20–0.25 | |
| 처방 QR 첫 시도 / 봉투 대조 / 전신 등록 | 20 / 20 / 20 | 20 / 20 / 20 | |
| 안내 출처 | llm 2, 기본 18 | llm 1, 기본 19 | |
| A 외형 삭제 | 20/20 | 20/20 | |
| 다음 환자 B 등록 | 18/20 | 15/20 | |
| Traceback / 미션 중 프로세스 종료 | 0 / 0 | 0 / 0 | |

- 둘 다 배송 20/20, 맞는 환자 20/20이다. 재식별 점수는 제어기와 관계없이 같았다(MATCH 0.82–0.84, 다른 사람 0.18–0.20, 기준 0.76).
- MPPI가 미션이 중앙값 약 2.5 s 짧고, 행인과의 최소 거리가 크다(중앙 0.77 m vs 0.48 m). 행인은 로봇이 앞 0.8 m 안이면 멈추게 돼 있는데, 그 멈춤 시간도 MPPI가 짧다(1.35 s vs 5.1 s). RPP는 경로를 그대로 따라가면서 행인 쪽으로 더 다가가고, 행인이 비켜 서서 기다리는 시간이 길다.
- MPPI는 1회 복귀 중 진행 실패 4번 끝에 116.5 s로 돌아왔다(`data/runtime/demo/20261207-045952`). RPP는 진행 실패가 0이다.
- 안내가 대부분 기본 안내문인 것은 Gemini 무료 등급 일일 한도(HTTP 429) 때문이다. 대체 동작은 정상이었다.
- 다음 환자 B 등록 실패 8회 중 7회는 `multiple_people`(배송이 끝난 뒤에도 행인이 걸어 B 등록 화면에 두 사람)였다. 6e23231 반영 뒤 RPP 14회에서는 13/14가 성공했고, 남은 1회는 `partial_body`(발 0.35 m)였다(`20261207-091653`).
- RViz 비정상 종료(−6/−11)는 16회 있었지만 모두 launch 종료 신호 뒤였다(배송 중 0). gz sim −11과 같은 종료 단계 문제다.
- 하네스 runs.csv의 복귀 열은 B가 실패한 회차에서 B 미션의 복귀(0.1 s)를 잡는다. 위 표의 복귀는 B 장면 전에 쓰는 `summary.txt`의 `== 복귀` 줄로 다시 셌다.
- 원본: `results/demo/official_20261207/{mppi_01..20,rpp_01..20,exc_1,exc_2}/runs.csv`, 회차별 표·요약 `results/tb4/official_analysis.txt`(`results/tb4/tools/analyze_official.py`), 실행 폴더 `data/runtime/demo/20261207-0{41221..62210}`(MPPI·예외), `20261207-{082623..102533}`(RPP).

**예외 시나리오** (같은 시나리오): prep_timeout `failed preparation_timeout` + 복귀 85.9 s, late_nav2 2/2 `done`(Nav2 대기 ≥ 2 s), late_nav2_nosettle `done`. 4/4 기대대로 끝났다(`exc_1`, `exc_2`). 이 4회의 B 등록은 1/4였고, 행인 멈춤 수정 전이었다.

## 시연 RViz 표시 추가와 새 로봇 화면 최종 확인 — 2026-12-07 오전

**RViz 추가(349be17)**: `demo_markers_node`(rviz:=true일 때 실행)가 배치 파일 `locations`의 장소 핀·이름표, 로봇 옆 임무 상태 글자, 동쪽 빈 구역(14.75, 12.0)의 배송 번호·상태 배너를 `/demo/markers`로 낸다. `appearance_node`는 find_target마다 후보 전원을 depth+TF로 위치 계산해 `/perception/reid_markers`에 표시한다(초록 = MATCH 대상, 회색 = 다른 사람, 점수). 판정 뒤에 하는 표시 전용이다. `demo.rviz`에 AMCL 입자 구름(`nav2_rviz_plugins/ParticleCloud`, `/particle_cloud`)과 두 MarkerArray를 넣었다. RViz 글꼴에 한글 글리프가 없어 표시 글자는 영어다. 단위 테스트 4개 추가, 패키지 테스트 delivery_mission 64·patient_perception 30·hospital_sim 66(+2 skip)·target_navigation 18 통과.

**확인 실행 1(TB4 + 기둥, MPPI, 시연 구성, `data/runtime/demo/20261207-103654`)**: done, 복귀 succeeded 53.4 s, 목표까지 0.019 m. `ros2 topic echo`(도메인 177)로 본 값: `/demo/markers`에 장소 이름 6개(Reception (home), Pharmacy, Waiting room entrance, Viewpoint 1–3)와 상태 글자(to_pharmacy → to_waiting_room → search_move 순서로 갱신), `/particle_cloud` 입자 611개, `/perception/reid_markers`에 HOLD 때 회색 0.18–0.19, MATCH 때 초록 "MATCH 0.83"과 회색 0.17. 표시 위치는 (5.30, 10.85)·(3.36, 10.83)·(1.43, 10.82)로 좌석(5.5/3.5/1.5, 11.0) 앞이다. RViz 로그의 오류는 이전 실행에도 있던 `indexed_8bit_image.vert` 셰이더 1줄뿐이고 플러그인 적재 오류는 없었다. 화면 캡처는 GUI 실행과 겹치면 서버가 멈춘 적이 있어 하지 않았다.

**새 로봇 화면(PR 62, 7b75aaf) 병합(2c5f669)** 뒤 확인 실행 2(같은 구성, `data/runtime/demo/20261207-104327`): done, MATCH 0.824·0.836, 다른 사람 HOLD 0.175–0.176, 복귀 succeeded 53.3 s, 목표까지 0.125 m, 다음 환자 등록 완료(이전 외형 폴더 삭제 뒤 0개), Traceback 0. 안내는 Gemini 일일 한도로 기본 안내문(source=template)이었다. 이번 회차는 전신 등록이 첫 확인 실행보다 14 s 늦었다: 등록 시도 9번이 `body_check_unavailable:tf_unavailable:"map" ... does not exist`, 1번이 TF 과거 외삽으로 미뤄진 뒤 성공했다(launch.log). 시작 시점에 AMCL의 map TF가 아직 없었던 것으로, 미션은 설계대로 다시 관찰했다. 화면 문구(맞이 "다음 분, 어서 오세요", 완료 "{n}, 약 잘 챙겨 드시고 안녕히 가세요", 완료 화면 복약 카드 없음)는 병합 뒤 `robot_screen_node.py`에서 그대로임을 확인했다.

## 로봇 화면 UI/UX 5가지(PR 63) 반영 확인 — 2026-12-07 오전

PR 63(6e2d66b, 거리별 화면·본인 확인·한 장에 하나씩·상태 색·신뢰 표시, 시연 구성 `handover_wait_s` 10 → 22 s)을 시연 브랜치에 반영했다(fast-forward). delivery_mission 테스트 69개 통과.

**확인 실행(TB4 + 기둥, MPPI, 시연 구성, `data/runtime/demo/20261207-112321`)**: done, MATCH 0.825·0.835, handover 22 s(전이 1796610445 → 완료 1796610467), 복귀 succeeded 52.8 s, 목표까지 0.120 m, 다음 환자 등록 완료(이전 외형 폴더 삭제 뒤 0개), Traceback 0, robot_screen WARN/ERROR 0. 22 s 약 전달로 하네스 판정(`expect_reason virtual_handover`, TIMEOUT 900 s)은 바뀌지 않았다.

**서버 Firefox 모습**: 시뮬레이션을 끈 뒤 robot_screen_node만 포트 8095(도메인 199)로 띄우고, 직전 실행 DB(`20261207-104327`, 두 번째 환자 MOCK-RX-002)를 상태별로 넣어 headless Firefox로 1280×800 캡처했다(`results/tb4/ui/shoot_screen63.py`, `results/tb4/ui/shots_pr63/`, 15장). 이동 화면 파랑 바탕, 본인 확인(옷차림 사진, 네/아니요, 자동 넘김 안내), 약 봉투, 한 장에 하나("2 / 3 7일 동안 드세요"), "다 이해하셨나요? [확인]", 초기화 뒤 "다음 분, 어서 오세요"와 "이전 분 옷차림 자료 삭제 완료"가 의도대로 보였다. 약 전달 장면 전환은 서버 경과 시간(`elapsed`)으로 정해져 새로고침해도 같은 장면이다. 효과음·한국어 음성(`?sound=1`, `?tts=1`)은 확인하지 않았다.

## 시연 RViz 네 묶음 정리(SLAM, Navigation, Perception, Decision) — 2026-12-07 낮

사용자 요청으로 장소 이름표·임무 상태 글자를 빼고 시연 RViz를 네 묶음으로 나눴다. SLAM(지도, 라이다, AMCL 위치·입자), Navigation(전역 경로, 전역·지역 costmap, 지역 경로, MPPI 궤적), Perception(YOLO 상자 화면, 로봇 카메라, 간추린 RGB-D 점구름), Decision(환자 후보 표시, 처방 QR·봉투 QR·재식별 판정 글). 점구름은 서버가 CPU·소프트웨어 렌더링뿐이라 전체 640×480·10 Hz 대신 `depth_cloud_node`가 6픽셀마다·2 Hz로 줄여 낸다(`/camera/points_preview`). 판정 글은 `demo_markers_node`가 `/delivery/status`와 appearance_node의 `/perception/reid_decision`(표시 전용 JSON)으로 만든다. 측면 재관찰은 시연 구성에 없어 표시하지 않는다. 테스트 delivery_mission 69, patient_perception 32 통과.

**확인 실행(TB4 + 기둥, MPPI, 시연 구성, `data/runtime/demo/20261207-115808`)**: done, MATCH 0.833(margin 0.671), 복귀 succeeded 52.5 s, 목표까지 0.091 m, 다음 환자 등록 완료, Traceback 0. `ros2 topic hz`(도메인 182)로 점구름 평균 1.898 Hz, 한 장 5557점. to_pharmacy → handover 175 s로 직전 실행(`20261207-104327`, 175 s)과 같아 점구름·판정 글로 느려지지 않았다. RViz 오류는 이전과 같은 셰이더 1줄뿐이다. 판정 글은 실행 중 22번 발행을 확인했고, 글 내용은 실행 뒤 노드만 따로 띄워 상태·판정을 넣어 "Prescription QR: verified / Bag QR: matches prescription / Re-ID: 2 candidate(s) -> MATCH 0.83, margin 0.67"로 확인했다. GUI 실행 중 화면 캡처는 서버 정지 위험 때문에 하지 않았다.

## 로봇 화면 디자인 틀(PR 64), 처음 화면 복귀, 음성 안내, 디자인 파일 분리 — 2026-12-07 낮

- **PR 64 병합(c7a0293)**: Pretendard(저장소 동봉, SIL OFL), 흰 바탕·민트·파스텔 블루, 둥근 카드. 글꼴 4개가 `share/delivery_mission/fonts`에 설치되고 `/fonts/Pretendard-Bold.subset.woff2`가 200 font/woff2(270784 B)로 나갔다. 서버 headless Firefox 캡처 `results/tb4/ui/shots_pr64/`. 확인 실행 `data/runtime/demo/20261207-121318`: done, 복귀 0.098 m, 다음 환자 등록 완료, Traceback 0.
- **처음 화면 복귀·음성 안내(8fb791d)**: 초기화(idle/reset) 뒤 "다음 분, 어서 오세요" 대신 처음 "안녕하세요" 화면과 같게(사용자 요청). 음성 안내는 서버 Firefox(speech-dispatcher + espeak-ng)의 한국어 목소리 lang이 `ko`라 이름이 Korean인 목소리를 직접 고르게 했고, `open_robot_screen.sh`가 `?tts=1`로 연다. headless Firefox에서 목소리 목록에 Korean 계열이 보였고, 시험 문장이 `voice=Korean ko` → start → end로 끝났다(`~/ff-tts-test/speak.png`). 스피커로 실제 들리는지는 확인하지 못했다. 확인 실행 `20261207-122139`: done, MATCH 0.826/0.832, 복귀 0.113 m, 다음 환자 등록 완료, Traceback 0.
- **디자인 파일 분리(747357b)**: 화면 HTML·CSS·JS를 `delivery_mission/web/`(index.html, style.css, app.js)로 옮기고 노드는 첫 상태(INIT)와 약 전달 장면 초(TIMING)만 채워 내보낸다(요청마다 파일을 읽음). 분리 전후 캡처 15장(`shots_pr64` vs `shots_split`) 차이는 0.01–0.94 %로 시계와 진행 막대 애니메이션 위치뿐이었고, 초기화 화면(2.34 %)은 의도한 변경이다. 테스트 71개 통과. 확인 실행 `20261207-123042`: done, MATCH 0.827/0.832, 복귀 0.119 m, 다음 환자 등록 완료, Traceback 0, robot_screen WARN/ERROR 0.
- 캡처에서 진행 막대 로봇 표시가 왼쪽 끝에 보이는 장은 headless Firefox가 페이지를 연 직후(이동 애니메이션 전) 찍어서다.
