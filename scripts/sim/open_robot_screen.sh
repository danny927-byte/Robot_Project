#!/usr/bin/env bash
# 로봇 화면(http://localhost:8090/?tts=1, 음성 안내 켬; ROBOT_SCREEN_QUERY= 로 끈다)을 서버 Firefox로 연다. 이 서버의 G210(nouveau)에서 Chrome은 GPU 오류로
# 시스템 전체를 두 번 멈추게 했다(2026-12-07). Firefox는 전용 프로필에서 하드웨어 가속을 모두 끄고(소프트웨어
# WebRender, WebGL 끔) 띄우고, 커널 로그에 nouveau 오류가 한 줄이라도 나오면 바로 그 Firefox를 끈다.
#   bash scripts/sim/open_robot_screen.sh            # 데모(run_demo.sh)가 실행 중일 때
set -u
PROFILE="${ROBOT_SCREEN_PROFILE:-$HOME/firefox-robot-screen}"   # snap Firefox는 숨김 폴더를 못 쓴다
mkdir -p "$PROFILE"
cat > "$PROFILE/user.js" <<'JS'
user_pref("gfx.webrender.software", true);
user_pref("layers.acceleration.disabled", true);
user_pref("webgl.disabled", true);
user_pref("media.hardware-video-decoding.enabled", false);
user_pref("browser.shell.checkDefaultBrowser", false);
user_pref("browser.startup.homepage_override.mstone", "ignore");
user_pref("browser.aboutwelcome.enabled", false);
user_pref("datareporting.policy.dataSubmissionEnabled", false);
user_pref("toolkit.telemetry.reporting.enabled", false);
JS
# 안전장치: nouveau 오류 → 이 프로필의 Firefox 종료
( journalctl -k -f -n 0 | while read -r line; do
    case "$line" in *nouveau*TRAP*|*nouveau*fault*|*nouveau*"failed to idle"*|*nouveau*timeout*)
      echo "$(date +%T) robot screen guard: $line" >&2; pkill -KILL -f -- "--profile $PROFILE";;
    esac
  done ) &
export DISPLAY="${DISPLAY:-:0}" LIBGL_ALWAYS_SOFTWARE=1
exec firefox --profile "$PROFILE" --new-instance --width 1280 --height 760 "http://localhost:${ROBOT_SCREEN_PORT:-8090}/${ROBOT_SCREEN_QUERY-?tts=1}"
