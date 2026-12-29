#!/bin/bash
set -e
source /ros2_integrated/scripts/env.sh
source /tmp/g1_idl/install/local_setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
"$(ros2 pkg prefix teb_polar)/lib/teb_polar/teb_node_monitor" --ros-args -r __node:=teb_check --params-file /ros2_integrated/install/share/teb_polar/config/yaml/zzm_lc.yaml -p global_frame:=map -p mode:=manual -p goal_tolerance_trans:=0.2 -p goal_tolerance_angle:=0.25 -r /perception_node2/scan:=/cad_scan_fusion -r /global_planner/path:=/teb_check/path -r /local_nav_status:=/teb_check/local_nav_status -r /nav_trigger:=/teb_check/nav_trigger -r /turn_trigger:=/teb_check/turn_trigger -r /end_trigger:=/teb_check/end_trigger &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
python3 -Bu cad_teb/preview.py
