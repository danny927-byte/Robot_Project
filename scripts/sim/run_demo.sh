#!/usr/bin/env bash
# 시연 1회(서버 데스크톱, 저장소 루트): scripts/sim/demo_args.txt의 통일 구성으로 run_delivery_demo.sh를
# 절전 방지(systemd-inhibit) 안에서 실행한다. Gazebo 화면(로봇 따라가기)과 시연용 RViz가 뜬다.
# 로봇 화면은 50초 뒤 scripts/sim/open_robot_screen.sh(Firefox, 가속 끔)로 연다(OPEN_SCREEN=0이면 안 연다).
# 추가 인자는 뒤에 붙이면 같은 키를 덮어쓴다. 이 서버에서 Chrome은 GPU 오류로 시스템을 멈추게 하니 띄우지 않는다.
#   bash scripts/sim/run_demo.sh
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
mapfile -t ARGS < <(grep -v '^\s*#' "$ROOT/scripts/sim/demo_args.txt" | sed '/^\s*$/d')
if [ "${OPEN_SCREEN:-1}" = 1 ] && ! pgrep -f -- "--profile $HOME/firefox-robot-screen" > /dev/null; then
  ( sleep 50; exec bash "$ROOT/scripts/sim/open_robot_screen.sh" ) > /dev/null 2>&1 &
fi
export NEXT_PATIENT="${NEXT_PATIENT:-1}"
exec systemd-inhibit --what=sleep:idle:handle-lid-switch --why="delivery demo" \
  bash "$ROOT/scripts/sim/run_delivery_demo.sh" "${ARGS[@]}" "$@"
