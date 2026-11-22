# 로비형 병원 월드 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `hospital_small`을 그대로 두고, 레이아웃 파일 하나로 고를 수 있는 `hospital_lobby` 월드(18 × 22 m, 로비·폭 5 m 복도·대기실·약국, 정지 행인 2명)를 추가한다.

**Architecture:** 기존 생성기(`generate_world.py`)가 레이아웃 YAML에서 월드 SDF·지도·QR을 만든다. 생성기와 launch가 레이아웃 파일 이름을 인자로 받게 하고, 새 레이아웃 YAML을 추가한다. 행인은 `people`(환자)과 분리된 `passersby` 키로 둔다.

**Tech Stack:** Python 3.12, PyYAML, NumPy, OpenCV, unittest(pytest 실행), ROS 2 Jazzy launch, Gazebo Sim 8.

**Spec:** `docs/superpowers/specs/2026-11-22-hospital-lobby-world-design.md`

## Global Constraints

- 기본값(`layout` 인자 없음)은 `hospital_layout.yaml`이며, `hospital_small.sdf`·`.pgm`·`.yaml` 생성물이 바이트 단위로 바뀌지 않는다.
- 지도에는 벽과 가구만 넣는다. 사람(환자·행인)은 넣지 않는다.
- 행인 옷 색은 환자 색(초록 0.10/0.65/0.15, 빨강 0.85/0.10/0.10, 노랑 0.90/0.80/0.10)과 달라야 한다.
- 서버 실측 없이 Gazebo 실행 성공을 기록하지 않는다.

## Review Focus

- `layout:=`에 없는 파일을 주면 → launch가 파일 경로를 담은 오류로 즉시 멈춘다 (Task 4 테스트).
- 행인이 복도를 막아 로봇이 못 지나가면 → 레이아웃 테스트가 실패한다 (Task 3 `test_passersby_leave_corridor_passable`).
- 행인이 환자 좌석으로 잘못 취급되면 → 시야 테스트가 실패한다 (Task 3: 좌석 검사는 `people`만 사용).
- AMCL 초기 위치가 새 월드의 `robot_spawn`과 다르면 → 시작 위치 불일치 (Task 4: launch가 `robot_spawn`을 파라미터로 덮어씀).
- 새 생성기 키(`sign`, `passersby`)가 없는 기존 레이아웃 → 출력이 기존과 같다 (Task 1 `test_committed_files_match_layout`).

---

### Task 1: 생성기에 레이아웃 선택·표지·행인 추가

**Files:**
- Modify: `ros2_ws/src/hospital_sim/scripts/generate_world.py`
- Modify: `ros2_ws/src/hospital_sim/test/test_layout.py`

**Interfaces:**
- Produces: `load_layout(path: Path) -> dict`, `world_sdf(layout) -> str`(행인·`sign` 처리), CLI `generate_world.py [--layout config/<file>.yaml]`. 레이아웃 선택 키 `sign: [x, y, z]`(없으면 `[2, 0.08, 1.8]`), `passersby: {name: {pose: [x, y, yaw], asset: str}}`.

- [ ] **Step 1:** `test_layout.py`를 레이아웃 목록 `LAYOUTS = ["hospital_layout.yaml", "hospital_lobby_layout.yaml"]`에 대해 돌도록 바꾼다(기반 클래스 + 레이아웃별 하위 클래스, 지도·월드 경로는 `world_name`으로). 새 레이아웃 파일이 아직 없으므로 lobby 쪽은 실패한다. 새 테스트 `test_sign_and_passersby_in_world`: `passersby`가 있으면 각 이름이 `world_sdf` 출력의 `<name>`에 들어 있는지.
- [ ] **Step 2:** `python3 -m pytest test/test_layout.py -q` → small 통과, lobby 실패 확인.
- [ ] **Step 3:** 생성기 구현: `--layout`, `sign`, `passersby`(`mannequin_model` 재사용), 출력 경로는 `world_name` 기준.
- [ ] **Step 4:** `python3 scripts/generate_world.py` 실행 뒤 `git status --short ros2_ws/src/hospital_sim/worlds ros2_ws/src/hospital_sim/maps` 출력 없음(기존 생성물 불변).

### Task 2: 행인 옷 색 자산

**Files:**
- Modify: `ros2_ws/src/hospital_sim/scripts/prepare_assets.py`
- Modify: `ros2_ws/src/hospital_sim/test/test_public_assets.py`

**Interfaces:**
- Produces: `PASSERBY_VARIANTS = [('passerby_gray', (0.50, 0.50, 0.50)), ('passerby_navy', (0.10, 0.15, 0.45))]`. 준비 루프는 `PATIENT_VARIANTS + PASSERBY_VARIANTS`를 만든다.

- [ ] **Step 1:** `test_person_variants_match_layouts`: 두 레이아웃 모두에서 `people`의 `asset`은 `PATIENT_VARIANTS`, `passersby`의 `asset`은 `PASSERBY_VARIANTS`에 있고, 행인 색은 어떤 환자 색과도 같지 않다.
- [ ] **Step 2:** 구현 후 `python3 -m pytest test/test_public_assets.py -q` 통과.
- [ ] **Step 3:** 서버에서 `python3 ros2_ws/src/hospital_sim/scripts/prepare_assets.py --offline`(캐시 있으면) 실행, `models/public_assets/passerby_*` 생성 확인.

### Task 3: `hospital_lobby` 레이아웃과 생성물

**Files:**
- Create: `ros2_ws/src/hospital_sim/config/hospital_lobby_layout.yaml` (값은 설계 문서 "배치" 절 그대로)
- Create(생성): `worlds/hospital_lobby.sdf`, `maps/hospital_lobby.pgm`, `maps/hospital_lobby.yaml`
- Modify: `ros2_ws/src/hospital_sim/test/test_layout.py`

- [ ] **Step 1:** 테스트 `test_passersby_leave_corridor_passable`: 각 행인 위치에서 x 방향으로 지도 빈 칸을 따라 가장 넓은 빈 구간에서 행인 반폭 0.3 m를 뺀 쪽 여유가 0.6 m 이상. `test_public_models...`는 `passersby` 자산명도 확인.
- [ ] **Step 2:** 레이아웃 작성, `python3 scripts/generate_world.py --layout config/hospital_lobby_layout.yaml` 실행.
- [ ] **Step 3:** `python3 -m pytest test -q` 전체 통과(두 레이아웃의 도달성·QR 시야·좌석 시야·QR 디코딩).
- [ ] **Step 4:** 커밋.

### Task 4: launch `layout` 인자

**Files:**
- Modify: `ros2_ws/src/hospital_sim/launch/hospital.launch.py`, `ros2_ws/src/hospital_bringup/launch/nav2.launch.py`, `ros2_ws/src/hospital_bringup/launch/delivery_demo.launch.py`

**Interfaces:**
- `hospital.launch.py`: `layout`(기본 `hospital_layout.yaml`, `share/hospital_sim/config/` 기준 파일 이름). `OpaqueFunction`으로 읽고, 없으면 `RuntimeError(f"layout not found: {path}")`.
- `nav2.launch.py`: `layout` 인자 추가. `map` 기본값은 레이아웃 `world_name`의 지도. AMCL 파라미터에 `{"initial_pose": {x, y, z: 0, yaw}}`를 `robot_spawn`으로 덮어쓴다. 명시한 `map:=`가 우선.
- `delivery_demo.launch.py`: `layout`을 hospital·nav2 include와 `mission_node`의 `layout_file`에 전달.

- [ ] **Step 1:** `colcon build --packages-select hospital_sim hospital_bringup` 성공.
- [ ] **Step 2:** `ros2 launch hospital_sim hospital.launch.py layout:=nope.yaml`이 경로를 담은 오류로 끝나는지.
- [ ] **Step 3:** 커밋.

### Task 5: 서버 실행 확인과 기록

- [ ] **Step 1:** `layout:=hospital_lobby_layout.yaml`로 시뮬레이션 실행, RTF·`/camera/image` Hz·`/scan` Hz 측정, 접수대·카운터 방향 확인.
- [ ] **Step 2:** 가능하면 전체 배송 데모 1회. 결과·미검증 항목을 `docs/08-implementation-log.md`, `hospital_sim/README.md`에 기록하고 커밋.
