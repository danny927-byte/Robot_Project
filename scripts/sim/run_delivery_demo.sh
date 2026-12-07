#!/usr/bin/env bash
# 전체 배송 데모 1회: delivery_demo.launch.py → /delivery/start → /delivery/status가 done/failed/cancelled가
# 되거나 TIMEOUT까지 기록하고, 이어서 출발점 복귀 주행이 끝나거나 RETURN_TIMEOUT(기본 180 s)까지 기다린 뒤
# 띄운 프로세스 그룹만 정리한다. 복귀 결과와 AMCL 위치(출발점까지 거리)는 summary.txt에 남긴다.
#
# 사용 (서버, 저장소 루트에서, colcon build 후):
#   bash scripts/sim/run_delivery_demo.sh
#   TIMEOUT=900 WARMUP=45 bash scripts/sim/run_delivery_demo.sh
#   bash scripts/sim/run_delivery_demo.sh layout:=hospital_lobby_layout.yaml controller:=rpp   # 나머지 인자는 launch로
#   bash scripts/sim/run_delivery_demo.sh robot:=delivery_bot                                   # 이전 기본 로봇(기본은 turtlebot4)
#
# - 실행마다 data/runtime/demo/<타임스탬프>/ 에 launch.log, status.log, data/(배송 DB·참조 외형)를 남긴다.
#   data_dir을 실행마다 새로 쓰므로 이전 실행의 처방이 duplicate로 거부되지 않는다.
# - 같은 서버에서 다른 시뮬레이션이 돌면 /scan·/tf·/clock이 섞여 Nav2가 깨진다(2026-11-22 확인).
#   그래서 기본으로 ROS_DOMAIN_ID와 GZ_PARTITION을 이 실행 전용 값으로 바꾼다. ISOLATE=0이면 끈다.
#   격리 중에는 다른 터미널의 ros2 명령으로 토픽이 보이지 않는다. 볼 때는 같은 값을 export한다(launch 직후 출력).
# - 실패 주입: PRE_START_HOOK / POST_START_HOOK에 셸 명령을 주면 /delivery/start 직전·직후에 같은
#   ROS_DOMAIN_ID에서 실행하고 출력은 hook.log에 남긴다(scripts/sim/demo_harness.py의 late_nav2 시나리오).
# - 반복 실행은 scripts/sim/demo_harness.py를 쓴다(회차별 CSV와 요약).
set -u

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
WARMUP="${WARMUP:-45}"
TIMEOUT="${TIMEOUT:-900}"
RETURN_TIMEOUT="${RETURN_TIMEOUT:-180}"
OUT="$ROOT/data/runtime/demo/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$OUT"

set +u   # ROS/colcon setup 스크립트는 미정의 변수를 참조한다
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [ -f "$ROOT/ros2_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$ROOT/ros2_ws/install/setup.bash"
else
  echo "ros2_ws/install/setup.bash 없음: 먼저 colcon build 하세요" >&2
  exit 1
fi
set -u
export DISPLAY="${DISPLAY:-:0}" LIBGL_ALWAYS_SOFTWARE=1

if [ "${ISOLATE:-1}" = 1 ]; then
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_DEMO:-$(( $$ % 100 + 101 ))}"   # 101-200
  export GZ_PARTITION="delivery_demo_$$"
fi
echo "out=$OUT args=$* ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} GZ_PARTITION=${GZ_PARTITION:-}" | tee "$OUT/env.txt"

cd "$ROOT"
# setsid가 fork할 수 있어 $!는 그룹 id가 아닐 수 있다: 새 셸이 자기 pid(= 새 그룹 id)를 기록한다.
setsid bash -c 'out="$1"; shift; echo $$ > "$out/pgid"; exec ros2 launch hospital_bringup delivery_demo.launch.py data_dir:="$out/data" "$@"' \
  _ "$OUT" "$@" > "$OUT/launch.log" 2>&1 &
for _ in $(seq 1 20); do [ -s "$OUT/pgid" ] && break; sleep 0.5; done
LP="$(cat "$OUT/pgid")"
EP=""

cleanup() {
  [ -n "$EP" ] && kill "$EP" 2>/dev/null
  kill -INT -- "-$LP" 2>/dev/null; sleep 15
  kill -TERM -- "-$LP" 2>/dev/null; sleep 5
  kill -KILL -- "-$LP" 2>/dev/null
  # 격리 도메인마다 ros2 CLI가 띄운 daemon이 남는다(10회 반복에 10개, 2026-11-23).
  [ "${ISOLATE:-1}" = 1 ] && timeout 10 ros2 daemon stop > /dev/null 2>&1
  echo "남은 프로세스(그룹 $LP): $(pgrep -g "$LP" | wc -l)"
}
trap cleanup EXIT
trap 'exit 130' INT   # 신호로 끝나도 EXIT 트랩(정리)이 돌게 한다
trap 'exit 143' TERM

sleep "$WARMUP"
if ! kill -0 "$LP" 2>/dev/null; then
  echo "launch가 기동 중 종료됨: $OUT/launch.log 확인" >&2
  tail -5 "$OUT/launch.log" >&2
  exit 1
fi

# 형식을 주면 발행자가 아직 없어도 구독하고 기다린다. 상태는 transient local로 발행되어 늦게 붙어도 받는다.
ros2 topic echo --qos-durability transient_local --qos-reliability reliable \
  /delivery/status delivery_interfaces/msg/DeliveryStatus > "$OUT/status.log" 2>&1 &
EP=$!
if [ -n "${PRE_START_HOOK:-}" ]; then
  echo "== pre-start: $PRE_START_HOOK" >> "$OUT/hook.log"
  bash -c "$PRE_START_HOOK" >> "$OUT/hook.log" 2>&1
  echo "== pre-start exit=$?" >> "$OUT/hook.log"   # demo_log_parse: a failed injection fails the run
fi
timeout 30 ros2 service call /delivery/start std_srvs/srv/Trigger > "$OUT/start.log" 2>&1
tail -1 "$OUT/start.log"
if [ -n "${POST_START_HOOK:-}" ]; then
  echo "== post-start: $POST_START_HOOK" >> "$OUT/hook.log"
  bash -c "$POST_START_HOOK" >> "$OUT/hook.log" 2>&1
  echo "== post-start exit=$?" >> "$OUT/hook.log"
fi

START=$SECONDS
while [ $((SECONDS - START)) -lt "$TIMEOUT" ]; do
  sleep 10
  if grep -qE "^state: (done|failed|cancelled)" "$OUT/status.log"; then sleep 5; break; fi
  if ! kill -0 "$LP" 2>/dev/null; then echo "launch 종료됨" >&2; break; fi
done

# 출발점 복귀: 미션은 끝난 뒤의 주행 결과를 로그에 남기지 않으므로, 마지막 return_home 주행을
# bt_navigator가 시작("Begin navigating ... to (복귀 목표)")한 뒤의 첫 결과 줄을 기다린다. return_home 줄 바로
# 뒤의 첫 결과는 미션이 취소한 이전 목표의 "Goal canceled"일 수 있다(demo_log_parse.find_return).
RETURN_RESULT="미측정"
HOME_LINE=""
RET=""
if grep -qE "^state: (done|failed|cancelled)" "$OUT/status.log"; then
  RSTART=$SECONDS
  RETURN_RESULT="시간 초과(${RETURN_TIMEOUT} s)"
  while [ $((SECONDS - RSTART)) -lt "$RETURN_TIMEOUT" ] && kill -0 "$LP" 2>/dev/null; do
    HOME_LINE="$(grep -nE 'nav#[0-9]+ return_home -> ' "$OUT/launch.log" | tail -1)"
    RET="$(python3 "$ROOT/scripts/sim/demo_log_parse.py" --return "$OUT/launch.log")"   # "<결과> <요청 t> <결과 t>"
    if [ -n "$RET" ]; then RETURN_RESULT="${RET%% *}"; break; fi
    sleep 2
  done
fi
HOME_POSE=""
if [ "$RETURN_RESULT" = succeeded ]; then
  # AMCL은 움직여야 갱신하므로 정지 뒤에는 transient local로 마지막 추정을 받는다.
  HOME_POSE="$(timeout 10 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
    /amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped --field pose.pose.position 2>/dev/null \
    | awk '/^x:/{x=$2} /^y:/{y=$2} END{if (x != "") printf "%.3f %.3f", x, y}')"
fi

{
  echo "== 상태 전이 (mission_node)"
  grep -E '\[delivery_mission\]: \[' "$OUT/launch.log" | sed -E 's/^.*\[([0-9]+)\.[0-9]+\] \[delivery_mission\]: /\1 /'
  echo "== 외형 비교 (appearance_node)"
  grep -E '\[appearance\]: (registered|find|locate)' "$OUT/launch.log" | sed -E 's/^.*\[([0-9]+)\.[0-9]+\] \[appearance\]: /\1 /' | cut -c1-240
  echo "== 결과: $(grep -E '^state: (done|failed|cancelled)' "$OUT/status.log" | head -1) $(grep -A1 -E '^state: (done|failed|cancelled)' "$OUT/status.log" | grep -m1 reason)"
  if [ -n "$HOME_LINE" ]; then
    T0="" T1=""
    [ -n "$RET" ] && read -r _ T0 T1 <<< "$RET"
    GOAL="$(echo "$HOME_LINE" | grep -oE '\(-?[0-9.]+, -?[0-9.]+\)' | tr -d '(),')"
    DUR="$( [ -n "$T0" ] && [ -n "$T1" ] && awk -v a="$T0" -v b="$T1" 'BEGIN{printf "%.1f s", b-a}')"
    ERR="$( [ -n "$HOME_POSE" ] && [ -n "$GOAL" ] && echo "$HOME_POSE $GOAL" \
      | awk '{printf "AMCL (%.2f, %.2f), 목표까지 %.3f m", $1, $2, sqrt(($1-$3)^2+($2-$4)^2)}')"
    echo "== 복귀: $RETURN_RESULT ${DUR:-} ${ERR:-}"
  else
    echo "== 복귀: $RETURN_RESULT (return_home 주행 없음)"
  fi
} | tee "$OUT/summary.txt"

# 시연 마무리(NEXT_PATIENT=1, run_demo.sh·하네스 시연 구성): 복귀 뒤 미션이 끝난 배송의 외형 자료를 지우고
# (purge_after_return → status idle/reset), 다음 환자가 처방 QR을 보여 주면 /delivery/start로 새 배송을 받아
# QR 판독과 새 외형 등록까지 확인한다. 위의 배송·복귀 측정과 summary 앞부분에는 영향이 없다.
if [ "${NEXT_PATIENT:-0}" = 1 ] && [ "$RETURN_RESULT" = succeeded ] && kill -0 "$LP" 2>/dev/null; then
  NP="미측정"
  for _ in $(seq 1 30); do grep -qE "^reason: reset" "$OUT/status.log" && break; sleep 1; done
  if grep -qE "^reason: reset" "$OUT/status.log"; then
    REF_LEFT="$(find "$OUT/data/reference" -mindepth 1 -maxdepth 1 -type d 2>/dev/null | wc -l)"
    sleep "${NEXT_WAIT:-10}"   # 다음 환자가 걸어와 QR을 든다(scenario_node)
    TP0="$(grep -cE '^state: to_pharmacy' "$OUT/status.log")"
    TE0="$(grep -cE '^state: (done|failed|cancelled)' "$OUT/status.log")"
    timeout 20 ros2 service call /delivery/start std_srvs/srv/Trigger > "$OUT/start2.log" 2>&1
    NP="시간 초과"
    for _ in $(seq 1 60); do
      if [ "$(grep -cE '^state: to_pharmacy' "$OUT/status.log")" -gt "$TP0" ]; then NP="등록 완료"; break; fi
      if [ "$(grep -cE '^state: (done|failed|cancelled)' "$OUT/status.log")" -gt "$TE0" ]; then
        NP="실패($(grep -A1 -E '^state: (done|failed|cancelled)' "$OUT/status.log" | grep reason | tail -1))"; break
      fi
      sleep 1
    done
    echo "== 다음 환자: $NP (이전 배송 외형 폴더 삭제 뒤 남은 수 $REF_LEFT)" | tee -a "$OUT/summary.txt"
    grep -E '\[delivery_mission\]: (reset|\[)' "$OUT/launch.log" | tail -4 | sed -E 's/^.*\[delivery_mission\]: /   /' \
      | tee -a "$OUT/summary.txt"
  else
    echo "== 다음 환자: 초기화(reset) 없음" | tee -a "$OUT/summary.txt"
  fi
fi
