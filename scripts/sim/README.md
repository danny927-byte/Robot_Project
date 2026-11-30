## Nav2 제어기 비교

RPP와 MPPI는 2026-11-23 서버에서 각각 5바퀴를 측정했다. 결과와 실험 조건은 [피드백용 진행 요약](../../docs/09-feedback-summary.md#22-주행-제어기-rpp-vs-mppi)에 있다.

저장소 루트에서 시작한다. Jazzy 환경을 로드하고 워크스페이스를 빌드한 뒤 각 터미널에서 ROS와 빌드한 워크스페이스의 setup.bash를 source한다. Python 실험 도구에는 PyYAML, 그래프에는 matplotlib가 필요하다.

1. 별도 터미널에서 각각 `ros2 launch hospital_sim hospital.launch.py`와 `ros2 launch hospital_bringup nav2.launch.py controller:=rpp`를 실행한다.
2. 위치 추정과 Nav2 활성화를 확인하고 `python3 scripts/sim/experiment_runner.py --controller rpp`를 실행한다. 먼저 `--laps 1`로 점검한다. controller 옵션은 CSV 이름표이므로 launch 값에 맞춘다. 기본 실험은 waiting_room,pharmacy,home 순서로 5바퀴이며 목표당 제한은 시뮬레이션 시간 240초다. --goals, --laps, --timeout, --layout, --out으로 변경할 수 있다.
3. 실행한 launch 터미널에서 Ctrl-C로 종료하고 같은 초기 상태에서 `mppi`로 반복한다. MPPI에서는 활성 플러그인과 10 Hz 제어 주기 유지 여부를 확인한다.
4. `python3 scripts/sim/plot_experiment.py results/nav/*.csv`로 results/nav/comparison.png를 만든다. CSV에는 완료된 목표가 즉시 저장된다. 성공률은 전체 시행 기준이며 시간·오차·거리 통계는 성공 시행 기준이다.

## 대기실 탐색 전략 비교

배송 데모에 `search_strategy:=coverage_cost`를 주면 벽·수평 시야각·거리 기준으로
이번 라운드에서 새로 볼 좌석 수를 직선 이동 거리로 나눈 값이 큰 지점을 먼저 방문한다.
기본값 `fixed`는 기존 순서를 사용한다. 다음 라운드에서는 같은 좌석을 다시 관찰할 수 있다.
노드의 `search_max_range` 기본값은 6 m다.

저장소 루트에서 `python3 scripts/sim/search_offline_eval.py`를 실행하면
`results/search/`에 CSV와 PNG를 만든다. 기본값은 모든 좌석을 한 번씩 비교한다.
`--trials N --seed S`는 두 전략에 같은 무작위 좌석 표본을 사용한다.

이 결과는 기하 모델 기준 예상치다. 서버에서는 같은 제어기와 초기 상태로 두 전략을
실행한다. `/delivery/status`의 `to_waiting_room` 이후 탐색 시작 이벤트
`search_move`부터 최초 `plan_approach`까지 시뮬레이션 시간을 잰다.
같은 구간에서 `/odom`의 평면 이동 거리를 합산한다. 미발견 시행은
`target_not_found` 종료까지 기록한다. 로그의 `search strategy=...` 행에서
라운드와 방문 순번을 확인할 수 있다.

## 정면·측면 재관찰 장면 검증

설계: `docs/superpowers/specs/2026-11-24-reobserve-scene-check-design.md`. 자산 준비(`prepare_assets.py`)와
`colcon build` 뒤 저장소 루트에서 실행한다. 결과는 `results/reobserve/<시각>/`(Git 제외)에 남는다.

1. `bash scripts/sim/reobserve_capture.sh` — `hospital_reobserve` 월드를 띄우고 `register`·`front`·`side`
   세 프레임을 저장한 뒤 자기가 띄운 프로세스만 끈다. `ROS_DOMAIN_ID`·`GZ_PARTITION`은 실행마다 새로 정한다.
2. `python3 scripts/sim/reobserve_compare.py results/reobserve/<시각>` — YOLO26n(`weights/yolo26n.onnx`)과
   `appearance_features.yaml` 그대로 후보별 점수와 MATCH/HOLD를 `results.json`·`results.csv`,
   주석 이미지와 하의 ROI 크롭으로 저장한다.

## 전체 배송 반복·실패 주입 하네스 (`demo_harness.py`)

서버에서 저장소 루트, `colcon build` 뒤에 실행한다. 한 회는 `run_delivery_demo.sh` 1회(실행마다 새 `data_dir`, 전용 `ROS_DOMAIN_ID`·`GZ_PARTITION`, 띄운 프로세스 그룹만 정리)이고, 하네스는 이를 시나리오별로 차례로 반복해 결과를 모은다. 동시에 여러 회를 돌리지 않는다(소프트웨어 렌더링이라 real-time factor가 떨어져 시간 비교가 어려워진다).

```bash
python3 scripts/sim/demo_harness.py --list                         # 시나리오와 기대 결과
python3 scripts/sim/demo_harness.py normal --runs 10               # 성공률 10회
python3 scripts/sim/demo_harness.py normal mppi prep_timeout late_nav2 --runs 1   # 회귀 점검
python3 scripts/sim/demo_harness.py normal --runs 3 --extra layout:=hospital_lobby_layout.yaml
python3 scripts/sim/demo_harness.py --parse-only data/runtime/demo/<실행>... --expect done   # 기존 실행 다시 요약
```

| 시나리오 | launch 인자 / 주입 | 기대 결과 |
|---|---|---|
| `normal` | (기본, RPP·fixed) | `done virtual_handover` |
| `mppi` | `controller:=mppi` | `done virtual_handover` |
| `dwb` | `controller:=dwb` | `done virtual_handover` |
| `coverage_cost` | `search_strategy:=coverage_cost` | `done virtual_handover` |
| `prep_timeout` | `prep_time_s:=600.0 prep_timeout_s:=30.0` | `failed preparation_timeout` (뒤이어 출발점 복귀) |
| `late_nav2` | 시작 직전 `inject_nav2.py reset`, 시작 8 s 뒤 `inject_nav2.py direct-up` | `done virtual_handover` (미션 로그에 `settling 3.0 s`) |
| `late_nav2_nosettle` | `late_nav2`와 같은 주입 + `nav2_settle_s:=0.0`(미션 대기 끔) | `done virtual_handover` (첫 목표가 중단되면 2 s 뒤 주행 재시도) |

- 결과: `results/demo/<타임스탬프>/`(Git 제외)에 `runs.csv`(회차마다 즉시 저장, 서버가 중간에 죽어도 남음), `summary.md`(시나리오별 기대 결과 횟수, 미션·복귀 시간, Nav2 change_state 응답 유실·감시 노드 개입·`nav2_settle_s` 대기 횟수, "Failed to make progress"·"Initial robot pose is not available" 횟수, 외형 점수, 관찰 지점, 기대와 다른 실행 목록), `harness.log`. 각 실행 폴더(`data/runtime/demo/<타임스탬프>/`)에는 `harness.out`이 추가된다.
- `--extra`는 모든 시나리오 뒤에 붙는 launch 인자, `--warmup`은 launch 뒤 `/delivery/start`까지 대기(기본 45 s)다.
- 시간은 ROS 로그 시각(실제 시간)이다. 미션 시간은 `scan_prescription`부터 종료 상태까지이며, Nav2 준비 대기가 길었던 실행은 그만큼 길다(`nav2_wait_s` 열).
- 실패 주입: `run_delivery_demo.sh`는 `PRE_START_HOOK`·`POST_START_HOOK` 환경 변수의 명령을 `/delivery/start` 직전·직후 같은 도메인에서 실행하고 `hook.log`에 남긴다. `inject_nav2.py direct-up`은 감시 노드처럼 주행 노드를 configure→activate로 바로 켜서, 막 켜진 `bt_navigator`가 약 1 s 동안 로봇 위치를 못 찾는 상황(docs/08 2026-11-23)을 만든다.
- 로그 파서(`demo_log_parse.py`)는 ROS 없이 동작하며 `pytest scripts/sim`의 `test_demo_log_parse.py`로 검사한다. 로그 문구를 바꾸면 이 파서와 테스트도 같이 고친다.
