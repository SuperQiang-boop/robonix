#!/bin/bash
# Site-specific domain 87 preview. No chassis, interpolating planner or velocity relay.
set -eo pipefail
cd "$(dirname "$0")/.."
log="${G1_PREVIEW_LOG:-$PWD/../logs/sensors-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$log"
echo "$log"
camera_script="$PWD/scripts/camera.sh"
cad_dir=$PWD
source scripts/board-job.sh
cd "$log"
rk=${RK_HOST:-orangepi@192.168.123.200}
nx=${NX_HOST:-unitree@192.168.123.164}
camera() {
    board_job "$nx" camera 'bash -s' <"$camera_script" >restart-camera.log 2>&1
}
localization() {
local mounts=''
if [[ -n ${G1_WIFI_SSH:-} ]]; then
    # Only the internal gigabit link should carry raw DDS traffic.
    local xml
    xml=$(ssh -F "$G1_WIFI_SSH" "$rk" 'file=$(mktemp /tmp/g1-wired-XXXXXXXX.xml) && cat >"$file" && echo "$file"' <"$cad_dir/wired.xml")
    [[ $xml =~ ^/tmp/g1-wired-[a-zA-Z0-9]+\.xml$ ]] || exit 1
    for config in localization_udp fusion_cad_udp navigation_udp; do
        mounts+=" -v $xml:/ros2_integrated/config/$config.xml:ro"
    done
fi
board_job "$rk" localization 'docker run --rm -i --name g1_p0_retry --network host --shm-size=512m --device=/dev/dri/renderD129 --device=/dev/dri/renderD128 --device=/dev/dma_heap/system --device=/dev/dma_heap/reserved -v /proc/device-tree:/host_proc/device-tree:ro -v /sys/firmware/devicetree:/sys/firmware/devicetree:ro -v /home/orangepi/ros2_integrated/docker/runtime/librknnrt.host.so:/usr/lib/librknnrt.so:ro -v /home/orangepi/ros2_integrated:/ros2_integrated:ro'"$mounts"' -v /home/orangepi/g1_lab_YgQsVU/5l_lab.pcd:/ros2_integrated/data/maps/map.pcd:ro -e ROS_DOMAIN_ID=87 -e PYTHONDONTWRITEBYTECODE=1 --entrypoint /bin/bash g1-nav-integrated:20261104 -s' >restart-nodes.log 2>&1 <<'RK'
cd /tmp
source /ros2_integrated/scripts/env.sh
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
startnode(){ echo "STAGE $(date -Is) $1"; bash /ros2_integrated/scripts/node.sh "$1" & }
for ((i=0;;i++));do
 if ! read -r status </sys/class/nvme/nvme0/state || [[ $status != live ]] || ! read -r size </sys/block/nvme0n1/size || [[ $size != 4000797360 ]];then echo "DISK FAULT";exit 2;fi
 if (( i % 5 == 0 )); then
    echo "HEALTH $(date -Is) uptime=$(cut -d' ' -f1 /proc/uptime) thermal_mC=$(cat /sys/class/thermal/thermal_zone0/temp) nvme=$status"
 fi
 case $i in
 3) startnode livox; startnode converter ;;
 10) startnode localization ;;
 52) startnode fusion ;;

 esac
 sleep 1
done
RK
}
perception() {
local files=(cad_fusion.py)
if [[ -n ${G1_WIFI_SSH:-} ]]; then files+=(wired.xml); fi
tar -C "$cad_dir" -cf - "${files[@]}" |
    ssh ${G1_WIFI_SSH:+-F "$G1_WIFI_SSH"} -o BatchMode=yes -o ConnectTimeout=4 "$rk" 'docker cp - g1_nav_integrated:/tmp/'
board_job "$rk" cad "bash -s -- ${G1_WIFI_SSH:+wifi}" >restart-cad.log 2>&1 <<'RK'
set -e
c=g1_nav_integrated
test "$(docker inspect -f "{{.State.Running}}" "$c")" = false
test "$(cat /sys/class/nvme/nvme0/state)" = live
date -Is
docker start "$c"
trap 'docker stop -t 3 "$c"' EXIT
docker exec -i -e G1_LINK="${1:-wired}" -e ROS_DOMAIN_ID=87 -e PYTHONDONTWRITEBYTECODE=1 "$c" bash -s <<'CAD'
set -e
source /ros2_integrated/scripts/env.sh
export CAD_BENCH_DIR=/ros2_integrated/src/cad_ros2 CAD_NODE_SCRIPT=/tmp/cad_fusion.py
export FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_integrated/config/fusion_cad_udp.xml
if [[ $G1_LINK == wifi ]]; then export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/wired.xml; fi
export CAD_CPUSET=4,5 OMP_NUM_THREADS=2 ROS2_SETUP=/opt/ros/humble/setup.bash
export PYTHONPATH="$CAD_BENCH_DIR:$PYTHONPATH"
cd "$CAD_BENCH_DIR"
bash deploy/run_ros2_rknn_candidate_hybrid.sh --ros-args -r __node:=cad_rknn_fusion \
    --params-file /ros2_integrated/config/cad/cad_fusion_params.yaml \
    -p "config:=$CAD_BENCH_DIR/config/simple_single_deploy_10m.yaml" &
p=$!
for ((i=0;;i++));do
 if ! read -r status </sys/class/nvme/nvme0/state || [[ $status != live ]] || ! read -r size </sys/block/nvme0n1/size || [[ $size != 4000797360 ]];then echo "DISK FAULT";break;fi
 kill -0 "$p" || break
 sleep 1
done
kill -INT "$p"
sleep 2
kill -TERM "$p" 2>/dev/null || true
CAD
RK
}
if [[ ${1:-} == --cad-only ]]; then
    perception
    exit
fi
ssh ${G1_WIFI_SSH:+-F "$G1_WIFI_SSH"} -o BatchMode=yes "$rk" 'set -e; test "$(docker inspect -f "{{.State.Running}}" g1_nav_integrated)" = false; test -z "$(docker ps -q --filter name=g1_p0_retry)"; echo "359867eb23a9fed528b1c098005673d6e0462f1e0dae6ff8fcd7b7d99f406f43  /home/orangepi/g1_lab_YgQsVU/5l_lab.pcd" | sha256sum -c -'
if [[ ${G1_ONBOARD_CHECK:-} == 1 ]] &&
    ssh -F "$G1_WIFI_SSH" "$nx" 'docker exec g1_p0_depth test -r /camera/rs_direct67.launch.py && ! flock -n ~/.local/state/g1/camera.lock true'; then
    echo 'Reusing NX camera'
    cam=
else
    camera < /dev/null &
    cam=$!
    for i in {1..60}; do
        if ! kill -0 "$cam" 2>/dev/null; then
            echo "D435i failed to start: $log/restart-camera.log" >&2
            tail -n 8 restart-camera.log >&2
            exit 1
        fi
        if grep -qs 'Open profile: stream_type: Color' restart-camera.log &&
           grep -qs 'Open profile: stream_type: Depth' restart-camera.log &&
           grep -qs 'RealSense Node Is Up' restart-camera.log; then break; fi
        if (( i == 60 )); then
            echo "RGB-D startup timeout: $log/restart-camera.log" >&2
            tail -n 8 restart-camera.log >&2
            exit 1
        fi
        sleep 1
    done
fi
localization &
loc=$!
sleep 15
if ! kill -0 "$loc" 2>/dev/null; then
    echo "定位启动进程已退出，请检查是否重复启动。日志见 $log/restart-nodes.log" >&2
    tail -n 8 restart-nodes.log >&2
    exit 1
fi
perception &
cad=$!
wait -n "$cad" "$loc" ${cam:+"$cam"}
