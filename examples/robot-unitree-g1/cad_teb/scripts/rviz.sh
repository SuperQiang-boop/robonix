#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
/usr/bin/python3 -u rviz_preview.py &
p=$!
/usr/bin/python3 -u rviz_inflation.py &
inflation=$!
trap 'kill "$p" "$inflation" 2>/dev/null || true' EXIT
rviz2 -d "$PWD/preview.rviz"
