## Nav2 제어기 비교 (서버 미검증)

저장소 루트에서 시작한다. Jazzy 환경을 로드하고 워크스페이스를 빌드한 뒤 각 터미널에서 ROS와 빌드한 워크스페이스의 setup.bash를 source한다. Python 실험 도구에는 PyYAML, 그래프에는 matplotlib가 필요하다.

1. 별도 터미널에서 각각 `ros2 launch hospital_sim hospital.launch.py`와 `ros2 launch hospital_bringup nav2.launch.py controller:=rpp`를 실행한다.
2. 위치 추정과 Nav2 활성화를 확인하고 `python3 scripts/sim/experiment_runner.py --controller rpp`를 실행한다. 먼저 `--laps 1`로 점검한다. controller 옵션은 CSV 이름표이므로 launch 값에 맞춘다. 기본 실험은 waiting_room,pharmacy,home 순서로 5바퀴이며 목표당 제한은 시뮬레이션 시간 240초다. --goals, --laps, --timeout, --layout, --out으로 변경할 수 있다.
3. 실행한 launch 터미널에서 Ctrl-C로 종료하고 같은 초기 상태에서 dwb, mppi 각각에 대해 반복한다. MPPI에서는 활성 플러그인과 10 Hz 제어 주기 유지 여부를 확인한다.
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
