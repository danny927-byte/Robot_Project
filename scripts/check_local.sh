#!/usr/bin/env bash
set -eu
printf 'Robot_Project local tools (%s)\n' "$(uname -s)"
missing=0
for tool in git ssh python3; do
  if command -v "$tool" >/dev/null 2>&1; then
    printf '[OK] %s: %s\n' "$tool" "$(command -v "$tool")"
  else
    printf '[MISSING] %s\n' "$tool"
    missing=1
  fi
done
if command -v code >/dev/null 2>&1; then
  printf '[OK] VS Code CLI found. Remote SSH extension is not checked.\n'
else
  printf '[INFO] VS Code CLI not found; VS Code GUI may still be installed.\n'
fi
printf '[INFO] No packages or SSH settings were changed.\n'
exit "$missing"
