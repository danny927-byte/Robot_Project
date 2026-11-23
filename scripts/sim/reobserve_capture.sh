#!/usr/bin/env bash
# 정면·측면 재관찰 장면 촬영 (docs/superpowers/specs/2026-11-24-reobserve-scene-check-design.md).
#
#   bash scripts/sim/reobserve_capture.sh [출력 폴더]     # 기본 results/reobserve/<시각>
#
# hospital.launch.py layout:=hospital_reobserve_layout.yaml scenario:=false 를 띄우고
# gz service set_pose 로 로봇(과 대상 patient_a)을 배치한 뒤 grab_frame.py 로 RGB를 저장한다.
#   register/ : 대상 접수 위치, 로봇 home        (기준 특징 등록용)
#   front/    : 대상 좌석, 로봇 reobserve_front
#   side/     : 대상 좌석, 로봇 reobserve_side
# 배치는 센서 점검용이다. 비교 입력은 카메라 영상뿐이다(reobserve_compare.py).
# 실행마다 ROS_DOMAIN_ID·GZ_PARTITION을 따로 정하고, 자기가 띄운 프로세스 그룹만 끈다.
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
LAYOUT_FILE=hospital_reobserve_layout.yaml
OUT="${1:-$ROOT/results/reobserve/$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"

set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
set -u
export LIBGL_ALWAYS_SOFTWARE=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_REOBSERVE:-$(( $$ % 100 + 101 ))}"   # 101-200
export GZ_PARTITION="reobserve_$$"
echo "out=$OUT ROS_DOMAIN_ID=$ROS_DOMAIN_ID GZ_PARTITION=$GZ_PARTITION" | tee "$OUT/env.txt"

setsid bash -c 'out="$1"; shift; echo $$ > "$out/pgid"; exec ros2 launch hospital_sim hospital.launch.py "$@"' \
  _ "$OUT" layout:=$LAYOUT_FILE scenario:=false > "$OUT/launch.log" 2>&1 &
for _ in $(seq 50); do [ -s "$OUT/pgid" ] && break; sleep 0.1; done
LP="$(cat "$OUT/pgid")"

cleanup() {
  kill -INT -- "-$LP" 2>/dev/null; sleep 5
  kill -TERM -- "-$LP" 2>/dev/null; sleep 3
  kill -KILL -- "-$LP" 2>/dev/null
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# 레이아웃 값 읽기: world_name, 위치, 대상 접수·좌석 자세
eval "$(python3 - "$ROOT/ros2_ws/src/hospital_sim/config/$LAYOUT_FILE" <<'EOF'
import sys, yaml
L = yaml.safe_load(open(sys.argv[1]))
loc, a = L["locations"], L["people"]["patient_a"]
print(f"WORLD={L['world_name']}")
for k in ("home", "reobserve_front", "reobserve_side"):
    print(f"POSE_{k}='{' '.join(map(str, loc[k]))}'")
print(f"POSE_reception='{' '.join(map(str, a['pose']))}'")
print(f"POSE_seat='{' '.join(map(str, a['seat']))}'")
EOF
)"

set_pose() {  # name x y yaw z
  local q
  q=$(python3 -c "import math,sys; y=float(sys.argv[1]); print(f'{math.sin(y/2)} {math.cos(y/2)}')" "$4")
  gz service -s "/world/$WORLD/set_pose" --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
    --req "name: \"$1\" position {x: $2 y: $3 z: $5} orientation {z: ${q% *} w: ${q#* }}"
}

# 카메라 첫 영상까지 대기 (소프트웨어 렌더링, 최대 180 s)
ready=0
for _ in $(seq 90); do
  if ! kill -0 "$LP" 2>/dev/null; then echo "launch 종료됨 (launch.log 확인)" >&2; exit 1; fi
  if timeout 5 ros2 topic echo --once /camera/image --field header.stamp >/dev/null 2>&1; then ready=1; break; fi
  sleep 2
done
[ "$ready" = 1 ] || { echo "카메라 영상 없음" >&2; exit 1; }

capture() {  # view robot_pose target_pose
  local robot=($2) target=($3)
  set_pose patient_a "${target[0]}" "${target[1]}" "${target[2]}" 0 | tee -a "$OUT/set_pose.log"
  set_pose delivery_bot "${robot[0]}" "${robot[1]}" "${robot[2]}" 0.01 | tee -a "$OUT/set_pose.log"
  sleep 4   # 새 자세로 렌더된 영상만 받도록
  python3 "$ROOT/scripts/sim/grab_frame.py" "$OUT/$1" | tee "$OUT/$1/grab.txt" || exit 1
  echo "$1 robot=($2) target=($3)" >> "$OUT/poses.txt"
}
mkdir -p "$OUT/register" "$OUT/front" "$OUT/side"
capture register "$POSE_home" "$POSE_reception"
capture front "$POSE_reobserve_front" "$POSE_seat"
capture side "$POSE_reobserve_side" "$POSE_seat"
echo "frames: $OUT/{register,front,side}/rgb.png"
