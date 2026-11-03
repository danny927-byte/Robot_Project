#!/usr/bin/env bash
set -eu
if [ "$(uname -s)" != Linux ]; then
  printf 'Linux-only check: run this script on the Linux server.\n' >&2
  exit 2
fi
printf '=== OS ===\n'
if [ -r /etc/os-release ]; then
  cat /etc/os-release
fi
printf '\n=== CPU / memory ===\n'
uname -m
getconf _NPROCESSORS_ONLN
if command -v lscpu >/dev/null 2>&1; then lscpu; fi
if command -v free >/dev/null 2>&1; then free -h; fi
printf '\n=== Graphics ===\n'
if command -v lspci >/dev/null 2>&1; then
  lspci | grep -Ei 'vga|3d|display' || true
else
  printf 'lspci unavailable; graphics hardware is unverified.\n'
fi
if [ -d /dev/dri ]; then ls -l /dev/dri; fi
printf 'DISPLAY=%s\nWAYLAND_DISPLAY=%s\n' "${DISPLAY:-unset}" "${WAYLAND_DISPLAY:-unset}"
printf '\n=== Tools ===\n'
for tool in git ssh python3 ros2 colcon rosdep gz ign; do
  if command -v "$tool" >/dev/null 2>&1; then
    printf '[FOUND] %s: %s\n' "$tool" "$(command -v "$tool")"
  else
    printf '[NOT IN PATH] %s\n' "$tool"
  fi
done
printf 'ROS_DISTRO=%s\n' "${ROS_DISTRO:-unset}"
if [ -d /opt/ros ]; then ls /opt/ros; fi
printf '\nInventory only: source the selected ROS environment separately.\n'
printf 'Camera rendering, remote desktop, and navigation are NOT validated.\n'
