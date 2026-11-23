# 정면·측면 재관찰 장면 검증 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 파랑 상의 두 사람이 정면에서 HOLD, 측면에서 대상 MATCH가 되는지 Gazebo 프레임으로 숫자 확인.

**Architecture:** 옷 변형 상·하의 분리 → 칸막이를 지원하는 생성기와 새 레이아웃 → launch + `set_pose` + `grab_frame.py`로 세 프레임 촬영 → ROS 없는 비교 스크립트가 `patient_perception.core`로 판정.

**Tech Stack:** Python 3.12, OpenCV 4.6, PyYAML, ROS 2 Jazzy, Gazebo Harmonic, YOLO26n ONNX.

**Spec:** `docs/superpowers/specs/2026-11-24-reobserve-scene-check-design.md`

## Global Constraints

- `hospital_small` 레이아웃·월드·지도와 기존 옷 변형 생성물은 바이트 단위로 그대로.
- `appearance_features.yaml`, `min_score` 0.6, `min_margin` 0.1 변경 금지.
- 결과물은 `results/reobserve/`(Git 제외). 가중치는 `weights/`(Git 제외).
- 다른 시뮬레이션 프로세스를 죽이지 않는다. 실행마다 `ROS_DOMAIN_ID`·`GZ_PARTITION` 분리.
- push·PR은 사용자 확인 뒤.

## Review Focus

- 감지 0명 또는 2명 이상인 등록 프레임 → 등록 실패를 명확히 기록하고 비교를 진행하지 않음.
- 후보 한 명만 감지된 관찰 프레임 → margin 없음(`None`)으로 기록, MATCH/HOLD는 `match_candidates` 그대로.
- 하의 ROI가 잘려 무효(`truncated`)인 후보 → 점수는 상의만으로, 표에 유효성 표시.
- launch 실패·카메라 무응답 → 스크립트가 시간 제한 후 자기 프로세스만 정리하고 실패 종료.
- 기존 변형 순서·색 값이 바뀌어 생성물이 달라짐 → 변경 전후 `diff -r`.

---

### Task 1: 옷 변형 상·하의 분리

**Files:** Modify `ros2_ws/src/hospital_sim/scripts/prepare_assets.py`, `ros2_ws/src/hospital_sim/test/test_public_assets.py`

- [ ] 변형을 `(name, upper_rgb, lower_rgb)`로 바꾸고 `patient_blue_black`, `patient_blue_beige` 추가. MTL에는 `clothing_upper`에 상의, `clothing_lower`에 하의 색.
- [ ] 테스트: `test_person_variants_match_layouts`가 `upper`/`lower`를 각각 비교하고 세 레이아웃을 본다. `test_variant_mtl_uses_separate_colours`(작은 가짜 MaleVisitor로 `prepare`의 MTL 출력 확인 대신, MTL 문자열 함수 `clothing_mtl(upper, lower) -> str` 단위 테스트).
- [ ] 변경 전 생성물과 `prepare_assets.py --offline --output <tmp>` 결과를 `diff -r`로 비교(새 변형 두 폴더만 추가).
- [ ] `python3 -m pytest ros2_ws/src/hospital_sim/test -q` 통과 후 커밋.

### Task 2: 칸막이 생성기와 재관찰 레이아웃

**Files:** Modify `generate_world.py`, `test_layout.py`; Create `config/hospital_reobserve_layout.yaml`, 생성물 `worlds/hospital_reobserve.sdf`, `maps/hospital_reobserve.{pgm,yaml}`

- [ ] `partitions_model(layout) -> str`(키 없으면 빈 문자열)과 `occupancy`의 칸막이 사각형 추가.
- [ ] `ReobserveLayoutTests(LayoutChecks)`: 공통 검사 + `test_front_view_hides_both_lower_bodies`(칸막이 그림자 높이 ≥ 0.92 at both people, 두 사람 화각 안), `test_side_view_shows_target_lower_body`(대상 하의 시선이 칸막이와 교차하지 않음, 두 사람 방위 간격 > 반폭 합), `test_people_use_reobserve_assets`.
- [ ] `generate_world.py --layout hospital_reobserve_layout.yaml`; `git diff --stat`로 `hospital_small` 생성물 변화 없음 확인; 테스트 통과 후 커밋.

### Task 3: 촬영·비교 스크립트

**Files:** Create `scripts/sim/reobserve_capture.sh`, `scripts/sim/reobserve_compare.py`, `scripts/sim/test_reobserve_compare.py`; Modify `scripts/sim/README.md`, `.gitignore`(`/results/reobserve/`)

- [ ] `reobserve_compare.py`: `register_reference(image, detector, feature_cfg) -> (Appearance, Detection)`, `evaluate_view(image, dets, reference, feature_cfg, match_cfg) -> dict`(후보 행 목록, decision, reason, best_index, best_score, second_score, margin), CLI `--frames <dir> --weights <onnx> --config <yaml> --out <dir>`.
- [ ] 테스트(합성 이미지 + 가짜 Detection): 같은 옷 두 후보 → HOLD ambiguous; 하의만 다른 두 후보 → 대상 MATCH; 행에 상·하의 점수, `visible_fraction`, detection score가 들어감.
- [ ] `reobserve_capture.sh`: 인자 출력 폴더; 무작위 `ROS_DOMAIN_ID`·`GZ_PARTITION`, `setsid`로 launch, 카메라 대기, `set_pose` 3회 + `grab_frame.py`, trap으로 자기 프로세스 그룹만 종료.
- [ ] 테스트 통과 후 커밋.

### Task 4: 서버 실행과 기록

- [ ] `prepare_assets.py --offline`, `colcon build --packages-select hospital_sim`(+ `patient_perception`).
- [ ] `reobserve_capture.sh` 실행 → `reobserve_compare.py`. 2회 반복해 같은 판정인지 확인.
- [ ] `docs/08`에 새 절(표, `docs/figures/reobserve_*.png`, 원인 분석, 미확인), 커밋.
