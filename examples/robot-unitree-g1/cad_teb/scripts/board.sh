#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
cad_dir=$PWD/cad_teb
source cad_teb/scripts/board-job.sh
rk=${RK_HOST:-orangepi@192.168.123.200}
remote=(ssh ${G1_WIFI_SSH:+-F "$G1_WIFI_SSH"} -o BatchMode=yes -o ConnectTimeout=5 "$rk")
case "${1:-live}" in
    live) domain=87; limit= ;;
    nx-auto)
        domain=87
        limit="env G1_CAD_AUTO=1 G1_ONBOARD_CHECK=1"
        if [[ ${G1_LAPTOP:-} == 1 ]]; then limit+=" G1_LAPTOP=1"; fi
        ;;
    auto) domain=87; limit="env G1_CAD_AUTO=1" ;;
    fixture) domain=89; limit='timeout -k 3 80' ;;
    *) exit 2 ;;
esac
container=g1_p0_retry
ws=cad_teb/rbnx-build/codegen/ros2_idl
if ! "${remote[@]}" docker exec "$container" test -r /tmp/g1_idl/install/local_setup.bash; then
    if [[ -s cad_teb/rbnx-build/rk/idl.tar ]]; then
        "${remote[@]}" 'docker exec -i g1_p0_retry bash -c "mkdir -p /tmp/g1_idl && tar xf - -C /tmp/g1_idl"' < cad_teb/rbnx-build/rk/idl.tar
    else
        tar cf - -C "$ws" src/map src/navigation | "${remote[@]}" 'docker exec -i g1_p0_retry bash -c "set -e; mkdir -p /tmp/g1_idl; cd /tmp/g1_idl; tar xf -; source /opt/ros/humble/setup.bash; export PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 MAKEFLAGS=-j2; colcon build --base-paths src --packages-select map navigation --parallel-workers 1 --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3"'
    fi
fi
tar cf - cad_teb/{grid_plan.py,preview.py,control/planning.py,control/steering.py,control/stop_marker.py,scripts/rk-preview.sh} -C pcb_map/grids_2d 5l_lab/map.{pgm,yaml} -C "$PWD/../../system/scene" scene_service/geometry.py |
    board_job "$rk" planner "docker exec -i -e ROS_DOMAIN_ID=$domain $container bash -c 'set -e; mkdir -p /tmp/preview$domain; cd /tmp/preview$domain; tar xf -; $limit bash cad_teb/scripts/rk-preview.sh'"
