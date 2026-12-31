#!/bin/bash
set -eo pipefail
cd /work/src/examples/robot-unitree-g1
source /opt/ros/humble/setup.bash
export MAKEFLAGS=-j2 OPENBLAS_NUM_THREADS=1
(
    cd cad_teb/rbnx-build/codegen/ros2_idl
    colcon build --base-paths src/map src/navigation --parallel-workers 2
)
(
    cd packages/g1_chassis
    mkdir -p rbnx-build/ros rbnx-build/codegen
    ln -sfn /work/src/examples/robot-unitree-g1/cad_teb/rbnx-build/codegen/ros2_idl rbnx-build/codegen/ros2_idl
    cd rbnx-build/ros
    colcon build --base-paths ../../ros2_ws/src --merge-install
)
for pkg in g1_chassis g1_arm; do
    path=packages/$pkg/rbnx-build/sdk/install
    mkdir -p "$path/bin"
    ln -sfn /sdk/$pkg/$([[ $pkg = g1_arm ]] && echo g1_arm_action_cli || echo g1_loco_daemon) "$path/bin/"
    ln -sfn /dds "$path/lib"
done
touch {cad_teb,packages/g1_arm,packages/g1_chassis,packages/semantic_navigation}/rbnx-build/.rbnx-built
