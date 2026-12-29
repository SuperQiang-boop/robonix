#!/bin/bash
set -e
cd "$(dirname "$0")/.."
rbnx codegen -p . --ros2 --mcp
cd rbnx-build/codegen/ros2_idl
source /opt/ros/humble/setup.bash; export PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 MAKEFLAGS=-j2; colcon build --base-paths src/map src/navigation --packages-select map navigation --parallel-workers 2 --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
