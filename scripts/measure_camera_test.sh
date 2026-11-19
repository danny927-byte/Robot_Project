#!/usr/bin/env bash
# 단계 C-1 측정: hospital_sim camera_test 월드의 카메라 토픽 Hz, depth 값, gz sim CPU·RTF.
#
# 사용 (서버, 저장소 루트에서):
#   source /opt/ros/jazzy/setup.bash
#   cd ros2_ws && colcon build --packages-select hospital_sim && cd ..
#   bash scripts/measure_camera_test.sh                 # 640x480 / 10Hz
#   bash scripts/measure_camera_test.sh camera_test_low.sdf   # 320x240 / 5Hz
#
# 결과는 data/runtime/camera_test/<타임스탬프>/ 에 저장된다(Git 제외 경로).
set -u

WORLD="${1:-camera_test.sdf}"
DURATION="${DURATION:-35}"   # ros2 topic hz 측정 시간(초), 30초 이상
WARMUP="${WARMUP:-15}"       # gz sim 기동·렌더 준비 대기(초)
# 서버(G210/nouveau)에서 --headless-rendering(EGL)은 Mesa driCreateNewScreen3에서 segfault한다(2026-11-18 확인).
# 그래서 기본은 false: 디스플레이 세션(DISPLAY=:0, GLX llvmpipe)으로 렌더링한다. SSH에서는 DISPLAY=:0을 지정한다.
HEADLESS_RENDERING="${HEADLESS_RENDERING:-false}"

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/data/runtime/camera_test/$(date +%Y%m%d-%H%M%S)-${WORLD%.sdf}"
mkdir -p "$OUT"

if [ -f "$ROOT/ros2_ws/install/setup.bash" ]; then
  # colcon/ROS setup 스크립트는 미정의 변수(COLCON_TRACE 등)를 참조하므로 source 동안 set -u를 끈다
  set +u
  # shellcheck disable=SC1091
  source "$ROOT/ros2_ws/install/setup.bash"
  set -u
else
  echo "ros2_ws/install/setup.bash 없음: 먼저 colcon build 하세요" >&2
  exit 1
fi
export LIBGL_ALWAYS_SOFTWARE=1

echo "world=$WORLD duration=${DURATION}s out=$OUT"
{
  echo "date: $(date -Is)"
  echo "host: $(hostname)  cpus: $(nproc)"
  echo "os: $(. /etc/os-release && echo "$PRETTY_NAME")"
  echo "ros: ${ROS_DISTRO:-?}  gz: $(gz sim --versions 2>/dev/null | tr '\n' ' ')"
  echo "renderer: $(LIBGL_ALWAYS_SOFTWARE=1 glxinfo -B 2>/dev/null | grep -m1 'renderer string' || echo 'glxinfo 없음/디스플레이 없음')"
  echo "world: $WORLD  headless_rendering: $HEADLESS_RENDERING  DISPLAY=${DISPLAY:-}"
} > "$OUT/env.txt"

ros2 launch hospital_sim camera_test.launch.py world:="$WORLD" headless_rendering:="$HEADLESS_RENDERING" > "$OUT/launch.log" 2>&1 &
LAUNCH_PID=$!
cleanup() {
  # ros2 launch forwards SIGINT to the Gazebo and bridge processes it started.
  # Never kill by name: another camera experiment may be running on this server.
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
}
trap cleanup EXIT

sleep "$WARMUP"
GZ_PID="$(pgrep -f "gz sim -s -r" | head -1)"
if [ -z "$GZ_PID" ]; then
  echo "gz sim 이 기동 후 종료됨: $OUT/launch.log 확인" | tee "$OUT/summary.txt" >&2
  exit 1
fi
# gz sim 서버는 ruby 래퍼가 띄운 자식 프로세스일 수 있다: 가장 CPU를 많이 쓰는 gz 프로세스를 함께 기록
echo "gz pids: $(pgrep -af 'gz sim' | tr '\n' ';')" >> "$OUT/env.txt"

# 1) 토픽 Hz: 세 토픽을 동시에 측정
MEASURE_PIDS=()
for t in /camera/image /camera/depth_image /camera/camera_info; do
  name="$(echo "$t" | tr '/' '_' )"
  timeout -s INT "$DURATION" ros2 topic hz "$t" > "$OUT/hz${name}.txt" 2>&1 &
  MEASURE_PIDS+=("$!")
done

# 2) RTF: gz 월드 통계 (DURATION 동안 1초 간격 샘플)
( for _ in $(seq 1 "$DURATION"); do
    timeout 5 gz topic -e -n 1 -t /world/camera_test/stats 2>/dev/null \
      | grep -m1 -A0 'real_time_factor' ; sleep 1
  done ) > "$OUT/rtf.txt" 2>&1 &
RTF_PID=$!

# 3) CPU: gz 관련 전체 프로세스 (top, 1초 간격)
top -b -d 1 -n "$DURATION" -w 200 > "$OUT/top.txt" 2>&1 &
TOP_PID=$!

for pid in "${MEASURE_PIDS[@]}"; do wait "$pid" || true; done
wait "$RTF_PID" || true
wait "$TOP_PID" || true

# 4) depth encoding·단위·상자 깊이
EXPECTED=1.75
measurement_failed=0
if timeout 20 ros2 run hospital_sim check_depth.py --ros-args -p expected:="$EXPECTED" \
  > "$OUT/depth.txt" 2>&1; then
  echo "check_depth exit=0" >> "$OUT/depth.txt"
else
  depth_exit=$?
  echo "check_depth exit=$depth_exit" >> "$OUT/depth.txt"
  measurement_failed=1
fi
for t in /camera/image /camera/depth_image /camera/camera_info; do
  name="$(echo "$t" | tr '/' '_')"
  if ! grep -q 'average rate' "$OUT/hz${name}.txt"; then
    echo "no rate samples for $t" >&2
    measurement_failed=1
  fi
done
if ! grep -q 'real_time_factor' "$OUT/rtf.txt"; then
  echo "no real-time factor samples" >&2
  measurement_failed=1
fi

# 요약
{
  echo "== env"; cat "$OUT/env.txt"
  for f in "$OUT"/hz_*.txt; do
    echo "== $(basename "$f")"; grep 'average rate' "$f" | tail -1; grep -m1 -B0 'min:' <(tac "$f") || true
  done
  echo "== rtf (samples / mean / min / max)"
  awk '{v=$2; n++; s+=v; if(n==1||v<mn)mn=v; if(n==1||v>mx)mx=v} END{if(n) printf "%d %.3f %.3f %.3f\n", n, s/n, mn, mx; else print "no samples"}' "$OUT/rtf.txt"
  echo "== gz CPU% (top, per-process mean over samples; 100% = 1 core)"
  awk '$0 ~ /^ *[0-9]+ / && ($12 ~ /^(gz|ruby)/) {c[$1" "$12]+=$9; n[$1" "$12]++} END{for(k in c) printf "%s mean=%.1f%% samples=%d\n", k, c[k]/n[k], n[k]}' "$OUT/top.txt"
  echo "== depth"; cat "$OUT/depth.txt"
} | tee "$OUT/summary.txt"
exit "$measurement_failed"
