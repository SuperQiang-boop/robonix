#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
api=$(rbnx path robonix-api)
export PYTHONPATH="$api:$PWD/rbnx-build/codegen/proto_gen:$PWD/../../scripts:${PYTHONPATH:-}"
if [[ "${G1_LIDAR_CPUSET:-}" == auto ]]; then
    G1_LIDAR_CPUSET=$(/usr/bin/python3 "$ROBONIX_SOURCE_PATH/scripts/scene_cpuset.py" lidar)
fi
if [[ -n "${G1_LIDAR_CPUSET:-}" ]]; then
    taskset -pc "$G1_LIDAR_CPUSET" "$$"
fi
export G1_POINT_LIO_SSH="${G1_POINT_LIO_SSH-unitree@192.168.123.164}"
exec /usr/bin/python3 -B main.py
