# 9. 피드백용 진행 요약 — 2026-11-22

병원 약 배송 로봇 시뮬레이션의 현재 구현 범위, 서버 Gazebo 측정 결과, 결정이 필요한 사항을 한 곳에 모은다. 측정 세부와 미확인 항목은 [구현 기록](08-implementation-log.md)에 있다.

- 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15. GPU 가속 없이 소프트웨어 렌더링(`LIBGL_ALWAYS_SOFTWARE=1`), CPU 추론(YOLO26n ONNX).
- 범위: 로봇 1대(차동 구동 `delivery_bot`), 대기실 1개, 약국 1개, 정지 인물 3명(대상 1명은 약국 왕복 중 자리를 옮김). VLM 미사용.

## 1. 구현한 배송 흐름

```
/delivery/start
 → 처방 QR 읽기 (delivery_id 생성, SQLite 저장)
 → 대상 환자 외형 등록 (상·하의 HSV 히스토그램)
 → Nav2로 약국 이동 → 가상 조제 대기 → 약 봉투 QR 대조 (delivery_id 일치 확인)
 → 대기실로 이동 → 관찰 지점에서 사람 검출 + 저장된 외형과 비교 (MATCH / HOLD)
 → Depth·TF로 접근 목표 계산 → 2.5 m에서 재확인 → 1.0 m까지 접근 → 가상 인계
 → 출발점 복귀
```

- 재탐색에는 저장된 외형 특징만 쓴다. 단기 추적 ID나 시뮬레이터 정답 ID·위치는 쓰지 않는다.
- 후보가 불명확하거나(HOLD) 깊이가 유효하지 않으면 다시 관찰한다.
- 실패 경로: 봉투 불일치, 대상 미발견, 취소(진행 중 목표 취소 후 복귀), 조제 시간 초과(약국에서 30 s 대기 뒤 `failed preparation_timeout`, 출발점 복귀, 2026-11-23)를 서버에서 시연. 약국 거절은 단위 테스트만 있다.
- 시작 안정화: Nav2·카메라 준비 전 시작 시 대기, Nav2 수명주기 관리자가 시작을 포기하거나 멈췄을 때 감시 노드가 노드를 직접 활성화.

## 2. 측정 결과

### 2.1 전체 배송 반복 (RPP, 기본 설정)

| 측정 | 결과 |
|---|---|
| `main` 238dc94, 10회 | 9회 `done` (144.9–146.2 s), 1회 실패 |
| 실패 원인 | `controller_server` 상태 전환 응답 유실로 Nav2 주행 관리자가 멈춤 → 감시 노드를 직접 활성화 방식으로 수정 (PR #28) |
| 수정 후 | 전체 데모 2회 `done`, 관리자를 강제로 멈춘 시험에서 위치 추정·주행 모두 복구 |
| 외형 점수 | 1차 관찰(obs_1) HOLD 최고 0.18–0.21, 대상이 보이는 지점 MATCH 0.82–0.90, 2.5 m 재확인 0.88–0.90 |
| 복귀 | 인계 뒤 31–32 s에 출발점 0.3 m 안 |
| 약국 목표 변경 뒤 (`main` 4a4fe37), 10회 | 9회 `done` (130.7–135.7 s, Nav2 시작 복구 2회는 151 s), 봉투 QR 실패 0회 |
| 실패 1회 원인 | `controller_server` 응답 유실 → 감시 노드가 Nav2를 켰으나, 미션이 직후 보낸 목표가 로봇 위치 TF 미준비("Initial robot pose is not available")로 중단. 감시 노드 개입 3회 중 2회는 정상 완료 |
| 하네스 10회 (`main` e7e01fb, 2026-11-30) | 10회 `done` (130.3–133.9 s), 출발점 복귀 10/10 (36.8–37.2 s), Nav2 응답 유실 0회 |
| MPPI·coverage_cost 각 3회 | 모두 `done`. MPPI 133.2–157.6 s, coverage_cost 117.2–121.3 s(obs_3 한 곳에서 발견) |
| Nav2 늦은 시작 주입 | 미션 대기를 끈 경우에도 첫 목표 중단 3/3을 2 s 주행 재시도가 살려 3/3 `done` |

### 2.2 주행 제어기: RPP vs MPPI

같은 지도·목표·초기 상태에서 출발점 → 대기실 → 약국 → 출발점을 5바퀴(목표 15개) 반복. 시간은 시뮬레이션 시간, real-time factor 0.98. 약국 목표를 QR 판에서 0.2 m 물린 위치(아래 2.4)와 MPPI 목표 앞 정지 수정·yaw 허용치 0.1을 반영해 2026-11-23에 두 제어기를 다시 쟀다.

| 구간 | RPP 시간 평균 (최대) | MPPI 시간 평균 (최대) | 위치 오차 RPP / MPPI |
|---|---|---|---|
| 출발점 → 대기실 | 16.7 s (17.1) | 17.0 s (17.2) | 0.14 / 0.04 m |
| 대기실 → 약국 | 37.6 s (38.0) | 38.2 s (38.5) | 0.14 / 0.05 m |
| 약국 → 출발점 | 53.9 s (54.0) | 54.5 s (54.9) | 0.10 / 0.05 m |
| 한 바퀴 합계 | 108.2 s (24.8 m) | 109.7 s (25.6 m) | |
| 성공 / 진행 실패 | 15/15 / 0회 | 15/15 / 0회 | |

![RPP vs MPPI](figures/nav_rpp_mppi.png)

- 두 제어기의 이동 시간은 거의 같고(바퀴당 1.5 s 차이), MPPI가 목표에 더 정확히 멈춘다(위치 오차 1/3 수준). MPPI가 실제 경로를 조금 더 길게 간다(바퀴당 25.6 m vs 24.8 m).
- 수정 전 MPPI는 목표 15개 중 7개에서 목표 0.18–0.21 m 옆에 서서 "Failed to make progress"를 냈고 회복 동작(회전·대기·후진) 뒤 도착해 바퀴당 282.4 s였다. 목표 0.5 m 안에서 방향 맞추기 비용(GoalAngleCritic)이 켜져, 목표가 옆에 있는 차동 구동 로봇이 움직이지 않는 쪽을 골랐다. 켜지는 거리를 도착 허용 거리(0.15 m)로 줄여 해결했다([구현 기록](08-implementation-log.md), 그림 `figures/mppi_stuck_before.png`).
- MPPI의 장점(동적 장애물 회피)은 정지 장애물만 있는 현재 장면에서는 드러나지 않는다. 제어 연산 시간은 아직 측정하지 않았다.
- DWB는 비교에서 제외하기로 했다(아래 3절).

### 2.4 MPPI 전체 배송 데모와 약국 정지 위치 (2026-11-23)

| 제어기 | 결과 | 처방 QR → 인계 | 2.5 m 재확인 접근 | 1.0 m 인계 접근 | 인계 → 출발점 |
|---|---|---|---|---|---|
| RPP | `done` | 134.2 s | 7.2 s | 7.3 s | 36.3 s (0.11 m) |
| MPPI | `done` | 134.0 s | 4.6 s | 7.2 s | 37.4 s (0.05 m) |

- 두 제어기 모두 사람 접근 단계(2.5 m 재확인 → 1.0 m 인계)에서 진행 실패·회복 동작 없이 인계했다. 외형 점수 HOLD 0.19 안팎 → MATCH 0.89 안팎. 제어기당 1회다.
- 처음 MPPI 배송은 3회 모두 약국 봉투 QR을 읽지 못해 실패했다(`bag_unreadable:no_qr`). 카메라 프레임에서 QR이 잘렸다: yaw 허용치 0.25에서는 방향 오차로 옆이, 0.1로 줄인 뒤에는 MPPI가 목표에 정확히 서서 QR 판까지 0.85 m라 아래가 화면 밖으로 나갔다. RPP는 목표 0.1 m 앞에 멈춰 이 문제가 가려져 있었다. 약국 목표를 0.2 m 물리고(QR까지 약 1.1 m) MPPI yaw 허용치를 0.1로 둬 해결했다(그림 `figures/mppi_pharmacy_qr.png`).
- 제어기가 더 정확해지면 오히려 인식이 실패할 수 있다는 사례로, 정지 위치는 센서 시야 기준으로 정해야 한다.

### 2.3 대기실 탐색 전략: 고정 순서 vs 관찰 범위/이동 비용 (PR #27)

- `fixed`: obs_1 → obs_2 → obs_3 순서. `coverage_cost`: 아직 보지 않은 의자 수 ÷ 이동 거리가 가장 큰 관찰 지점부터. 의자 위치와 벽만 쓰고 사람 위치는 쓰지 않는다.
- 가시성(시야 60°, 6 m, 벽 가림): obs_1 = 의자 0·1, obs_2 = 의자 1·2, obs_3 = 의자 0·1·2.

| 전략 | 오프라인 이동 거리 평균/중앙 | Gazebo 결과 (전체 데모) | 관찰 지점 | 미션 시간 |
|---|---|---|---|---|
| fixed | 2.80 / 2.14 m | 3/3 `done` | obs_1 → obs_2 | 146.1–159.7 s |
| coverage_cost | 1.82 / 1.82 m | 3/3 `done` | obs_3 | 130.8–132.5 s |

![탐색 전략 오프라인 비교](figures/search_offline.png)

- `coverage_cost`는 세 의자를 모두 보는 obs_3에서 바로 대상을 찾아 약 15 s 빨랐다. 회당 3회로 표본이 작고, 대상이 옮겨 가는 의자가 한 곳이라 좌석을 바꾼 비교는 오프라인 계산뿐이다.

## 3. 결정한 사항과 결정이 필요한 사항

**결정**: 제어기 비교는 RPP·MPPI로 한다. [계획서](06-project-proposal.md)의 핵심 연구 질문은 "DWB와 MPPI 비교"였으나, 배송 목적·CPU 제약에서 성격이 다른 두 제어기(단순 경로 추종 vs 샘플링 최적화)를 비교하는 편이 의미 있고, DWB는 평가 항목이 많아 공정하게 튜닝하기 어렵다. 계획서와 달라진 점이므로 피드백 때 공유한다. DWB 설정(`nav2_dwb.yaml`)은 남겨 두어 필요하면 같은 조건으로 추가할 수 있다.

**결정 필요**:

1. **로봇 기종**: 현재 자체 차동 구동 모델(`delivery_bot`). TurtleBot3 등 공개 모델로 바꿀지.
   - 2026-11-27: TurtleBot 4를 선택 옵션(`robot:=turtlebot4`)으로 추가, 기본값은 `delivery_bot` 유지(docs/08 "TurtleBot 4 로봇 옵션").
2. **시나리오**: 이전 피드백의 방 ID 중심 시나리오(가상 수령 카드 ArUco 대조 등)를 반영할지, 현재 대기실 재탐색 시나리오를 유지할지.
3. **병원 월드 배치**: 현재 작은 병원(대기실·약국·복도). 동일 색상 인물, 부분 가림, 이동 인물 등 난이도 추가 범위.

## 4. 한계와 미확인

- 실험 반복 수가 작다(탐색 3회씩, 제어기 5바퀴). 의복 특징 "상의만 vs 상의+하의" 비교는 합성 데이터에서만 했다.
- MPPI는 목표 앞 정지·yaw 허용치만 고쳤고 그 밖의 튜닝은 하지 않았다. 제어 연산 시간·최소 이격 거리 미측정. MPPI 배송은 하네스로 3회(3/3 성공)뿐이라 RPP 10회와 횟수가 다르다.
- QR 판독 재시도는 2026-11-30부터 1 s 간격(같은 자세, 자세 보정 없음). 판독 실패를 살리는 장면은 Gazebo에서 아직 보지 못했다.
- Nav2 관리자 멈춤 복구: 2026-11-23 10회 측정에서 실제 응답 유실이 3회 났고 감시 노드가 모두 노드를 켰다. 2회는 배송 완료, 1회는 주행 그룹이 늦게 켜진 직후 로봇 위치 TF가 준비되지 않아 미션이 실패했다. 미션이 Nav2가 늦게 켜진 경우 3 s 기다린 뒤 목표를 보내도록 고쳐, 같은 상황을 만든 시험에서 배송 완료를 확인했다(실제 응답 유실 상황에서는 아직 미확인).
- 서버 GPU 가속 없음: 카메라·검출이 CPU에 묶여 real-time factor 0.98 수준이다.

## 5. 재현

```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
bash scripts/sim/run_delivery_demo.sh                       # 전체 배송 1회
ros2 launch hospital_bringup delivery_demo.launch.py controller:=mppi                 # MPPI 배송
ros2 launch hospital_bringup delivery_demo.launch.py prep_time_s:=600.0 prep_timeout_s:=30.0   # 조제 시간 초과
ros2 launch hospital_bringup delivery_demo.launch.py search_strategy:=coverage_cost   # PR #27
# 제어기 비교: scripts/sim/README.md (hospital.launch.py + nav2.launch.py controller:=rpp|mppi
#   → experiment_runner.py --controller <이름> → plot_experiment.py)
python3 scripts/sim/search_offline_eval.py                  # 탐색 오프라인 비교 (PR #27)
```

원시 CSV는 Git 제외 경로 `results/nav/`, `results/search/`에 저장된다(현재 표: `results/nav/ctrl_20261123-pharmacy69/`, 약국 목표 변경 전: RPP `results/nav/ctrl_20261122-215051/`, MPPI `results/nav/ctrl_20261123-mppi_goalangle/`).
