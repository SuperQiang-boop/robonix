#!/bin/bash
set -e
source /ros2_integrated/scripts/env.sh
source /tmp/g1_idl/install/local_setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
max_x=0.25
if [[ ${G1_CAD_AUTO:-0} == 1 && ( ${G1_ONBOARD_CHECK:-0} != 1 || ${G1_LAPTOP:-0} == 1 ) ]]; then max_x=0.50; fi
# The vendor file targets teb_polar_node, not the remapped teb_check instance.
"$(ros2 pkg prefix teb_polar)/lib/teb_polar/teb_node_monitor" --ros-args \
    -r __node:=teb_check -p global_frame:=map -p base_frame:=base_link -p mode:=manual \
    -p goal_tolerance_trans:=0.08 -p goal_tolerance_angle:=0.25 -p goal_tolerance_check_angle:=true \
    -p obstacle_dist:=0.5 -p obstacle_inflation_dist:=0.8 -p global_path_ahead:=8 -p "max_vel_x:=$max_x" \
    -r /perception_node2/scan:=/cad_scan_fusion -r /global_planner/path:=/teb_check/path \
    -r /local_nav_status:=/teb_check/local_nav_status -r /nav_trigger:=/teb_check/nav_trigger \
    -r /turn_trigger:=/teb_check/turn_trigger -r /end_trigger:=/teb_check/end_trigger &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
echo "${G1_CAD_AUTO:-0}" > /tmp/g1-planner-mode
python3 -Bu cad_teb/preview.py
