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

## 다음 단계

1. 서버 접속 정보 확보 → `check_linux_server.sh` 결과 기록 → ROS/Gazebo 조합 확정 (단계 A 완료 조건 중 서버 부분).
2. 서버에서 `colcon build --packages-select patient_perception`와 `colcon test`로 core 이식 확인.
3. 단계 C: 빈 월드 + TurtleBot3 + RGB-D, 사람 1명에서 YOLO26n CPU 지연과 RGB/Depth 정렬 측정.
4. 서버 없이 가능한 작업: Gazebo가 아닌 공개 사람 사진 몇 장으로 YOLO26n(CPU) → core 연결 스크립트를 Mac에서 먼저 시험(가중치는 Git 제외).
