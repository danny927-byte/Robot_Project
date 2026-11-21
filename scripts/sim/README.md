## Nav2 제어기 비교 (서버 미검증)

저장소 루트에서 시작한다. Jazzy 환경을 로드하고 워크스페이스를 빌드한 뒤 각 터미널에서 ROS와 빌드한 워크스페이스의 setup.bash를 source한다. Python 실험 도구에는 PyYAML, 그래프에는 matplotlib가 필요하다.

1. 별도 터미널에서 각각 `ros2 launch hospital_sim hospital.launch.py`와 `ros2 launch hospital_bringup nav2.launch.py controller:=rpp`를 실행한다.
2. 위치 추정과 Nav2 활성화를 확인하고 `python3 scripts/sim/experiment_runner.py --controller rpp`를 실행한다. 먼저 `--laps 1`로 점검한다. controller 옵션은 CSV 이름표이므로 launch 값에 맞춘다. 기본 실험은 waiting_room,pharmacy,home 순서로 5바퀴이며 목표당 제한은 시뮬레이션 시간 240초다. --goals, --laps, --timeout, --layout, --out으로 변경할 수 있다.
3. 실행한 launch 터미널에서 Ctrl-C로 종료하고 같은 초기 상태에서 dwb, mppi 각각에 대해 반복한다. MPPI에서는 활성 플러그인과 10 Hz 제어 주기 유지 여부를 확인한다.
4. `python3 scripts/sim/plot_experiment.py results/nav/*.csv`로 results/nav/comparison.png를 만든다. CSV에는 완료된 목표가 즉시 저장된다. 성공률은 전체 시행 기준이며 시간·오차·거리 통계는 성공 시행 기준이다.
