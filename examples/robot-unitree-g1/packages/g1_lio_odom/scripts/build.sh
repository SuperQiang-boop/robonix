#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
rbnx codegen -p "$PWD"
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/rbnx-build/codegen/proto_gen:${PYTHONPATH:-}" /usr/bin/python3 -c \
    'import message_filters, scipy, sensor_msgs_py, tf2_ros, robonix_contracts_pb2_grpc'
bash ../../scripts/build_point_lio.sh
