# 정면·측면 재관찰 장면 검증 설계 — 2026-11-24

## 의도

12월 8일 발표의 차별점으로 "대상 환자를 정면에서 구분하기 어려우면 측면 지점으로 한 번 이동해 다시 보고 판단하는" 재관찰 시연을 계획했다. 그 전제인 장면이 아직 검증되지 않았다. 이번 작업은 그 장면이 성립하는지 숫자로 확인하는 첫 단계다.

- 장면: 비슷한 상의(파랑)를 입은 두 사람. 정면에서는 낮은 칸막이가 하의를 가려 구분되지 않고, 측면에서는 대상의 하의(검정)가 보여 구분된다.
- 상태 머신(`delivery_mission`), VLM, Rerun은 건드리지 않는다.
- 외형 비교 설정(`appearance_features.yaml`)과 임계값(`min_score` 0.6, `min_margin` 0.1)은 바꾸지 않는다. 바꿀 필요가 보이면 제안만 한다.

## 성공 기준

- 정면: HOLD (1·2위 차이 < 0.1).
- 측면: 대상 MATCH (점수 ≥ 0.6, 1·2위 차이 ≥ 0.1).
- 정면에서 HOLD 대신 상의나 칸막이 색으로 잘못 확신(MATCH)하면 숨기지 않고 기록하고 원인을 분석한다. 하의 ROI는 YOLO 박스 높이의 55~90%로 정해지고 가림을 감지하지 않으므로 이 결과가 나올 수 있다.

## 변경

### 1. 옷 변형의 상·하의 색 분리 (`hospital_sim/scripts/prepare_assets.py`)

- `PATIENT_VARIANTS`·`PASSERBY_VARIANTS`를 `(이름, 상의 RGB, 하의 RGB)`로 바꾼다. 기존 변형(`patient_green/red/yellow`, `passerby_gray/navy`)은 상·하의에 지금과 같은 값을 넣어 생성 결과가 바이트 단위로 같다(변경 전후 생성물 `diff -r`로 확인).
- 새 변형 두 개:
  - `patient_blue_black` (대상): 상의 파랑 (0.10, 0.30, 0.80), 하의 검정 (0.05, 0.05, 0.05)
  - `patient_blue_beige` (비교 인물): 상의 파랑 (0.10, 0.30, 0.80), 하의 밝은 베이지 (0.92, 0.88, 0.78) — 채도 약 0.15라 특징 추출에서 대부분 무채색 "밝음" 칸에 들어간다.
- `test_public_assets.py`: 레이아웃의 `upper`/`lower`가 변형의 상의/하의와 각각 같은지, 새 레이아웃까지 확인한다.

### 2. 레이아웃 `hospital_sim/config/hospital_reobserve_layout.yaml`

`hospital_small`의 벽·가구·QR·위치를 그대로 쓰고 사람과 칸막이만 바꾼다. `world_name: hospital_reobserve`, `layout:=hospital_reobserve_layout.yaml`로 고른다. `hospital_small`의 레이아웃과 생성물은 바이트 단위로 그대로 둔다.

인물 메시(MaleVisitorStatic) 실측: 하의 면 z 0.36~0.92 m, 상의 면 z 0.92~1.51 m, 키 1.74 m. 정면(+x)이 yaw -π/2로 대기실 입구(-y)를 본다.

| 항목 | 값 (m, rad) | 비고 |
| --- | --- | --- |
| `patient_a` (대상) | 접수 (3.5, 1.7, π) → 좌석 (4.0, 8.6, -π/2) | 기존 patient_a와 같은 접수→좌석 이동 |
| `patient_b` (비교) | (2.0, 8.6, -π/2) | 대상과 2.0 m 간격으로 나란히 |
| 칸막이 `partitions.reobserve_screen` | x 1.65~4.35, y 8.17~8.23, 높이 0.95, 색 (0.70, 0.70, 0.68) | 두 사람 앞 0.4 m. 지도에도 장애물로 들어감 |
| `reobserve_front` | (3.0, 5.6, π/2) | 카메라 (3.0, 5.7), 두 사람까지 약 3.0 m |
| `reobserve_side` | (6.4, 7.0, 두 사람 가운데를 보는 yaw) | 카메라에서 대상 약 2.8 m |

계산 근거(카메라 높이 1.0 m, 기준 로봇 앞 0.10 m, 피치 0, HFOV 1.047, 640×480 → VFOV 약 46.8°):

- 정면: 카메라에서 칸막이까지 약 2.47 m, 사람까지 약 2.9 m. 칸막이 위끝(0.95 m)을 지나는 시선이 사람 위치에서 닿는 높이는 약 0.94 m이므로 그 아래(하의 0.36~0.92 m 전체)가 가려진다. 두 사람 방위각 ±약 18°로 수평 화각(±30°) 안이다.
- 측면: 카메라에서 대상까지의 시선이 칸막이 면(y 8.17)을 지나는 x가 칸막이 끝(4.35)보다 약 0.29 m 바깥이라 대상 전신이 보인다. 두 사람의 화면상 방위 간격이 몸 반폭 합보다 약 7° 커서 겹치지 않는다(반폭 0.21 m 가정).
- 측면에서도 비교 인물의 하의는 칸막이에 가린다(대상 쪽으로 더 돌면 두 사람이 겹친다). 이번 장면은 "측면에서 대상의 하의가 보인다"만 만족한다. 비교 인물의 측면 하의 ROI에는 칸막이가 들어간다.
- 위 조건은 `test_layout.py`의 재관찰 레이아웃 테스트로 고정한다.

### 3. 생성기 (`generate_world.py`)

- 선택 키 `partitions: {이름: [x1, y1, x2, y2, 높이]}`와 `partition_color`를 읽어 정적 상자로 월드에 넣고 지도 장애물에 더한다. 키가 없으면 출력이 지금과 같다.
- 월드와 지도는 `generate_world.py --layout hospital_reobserve_layout.yaml`로 만든다.

### 4. 촬영·비교 스크립트 (`scripts/sim/`)

방식은 PR #13·#15와 같다: `hospital.launch.py layout:=hospital_reobserve_layout.yaml scenario:=false`, `gz service set_pose`로 로봇(과 대상)을 배치, `grab_frame.py`로 RGB 저장.

- `reobserve_capture.sh`: launch → 세 프레임 촬영 → 종료. 실행마다 `ROS_DOMAIN_ID`·`GZ_PARTITION`을 따로 정하고, 자기가 띄운 프로세스 그룹만 종료한다.
  - (a) `register`: 대상 접수 위치, 로봇 `home`
  - (b) `front`: 대상 좌석, 로봇 `reobserve_front`
  - (c) `side`: 대상 좌석, 로봇 `reobserve_side`
- `reobserve_compare.py` (ROS 없이 실행): `OnnxPersonDetector`(YOLO26n, Git 제외 경로 가중치)와 `appearance_features.yaml`로
  - (a)에서 사람 1명을 기준 특징으로 등록,
  - (b)(c)에서 후보별 YOLO 신뢰도, 상·하의 점수와 `visible_fraction`, 가중 점수, 1·2위 차이, MATCH/HOLD(`match_candidates`)를 `results.json`·`results.csv`로 저장하고, 후보별 하의 ROI 크롭과 박스·ROI를 그린 주석 이미지를 저장한다.
- 결과물은 `results/reobserve/<시각>/`(Git 제외)에 둔다.
- 순수 함수(후보 표 만들기, 판정 요약)는 `scripts/sim/test_reobserve_compare.py`로 합성 이미지에서 테스트한다.

### 5. 기록

`docs/08-implementation-log.md`에 새 절: 표, 대표 이미지(`docs/figures/`), 미확인 항목.

## 미확인으로 남길 것

- Nav2로 도착한 자세(오차 포함)에서의 결과, 반복 시행과 조명 변화, YOLO11n 비교, 상태 머신 안에서의 재관찰 흐름.
