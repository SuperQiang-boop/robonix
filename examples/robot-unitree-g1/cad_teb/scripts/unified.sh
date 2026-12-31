#!/bin/bash
# Never fall through to the legacy deployment on an error.
set -eo pipefail
cd "$(dirname "$0")/../.."
wifi=false
reuse=false
auto=false
unset G1_LAPTOP G1_NX_MODE G1_NX_CONFIRM G1_ONBOARD_CHECK
disabled=false
manifest=$PWD/.g1-boot-cad-teb.yaml
for arg in "$@"; do
    case "$arg" in
        --cad-teb) ;;
        --no-motion) disabled=true ;;
        --nx-auto) auto=true ;;
        --nx-core|--laptop)
            [[ -z ${G1_ONBOARD_CHECK:-} ]] || exit 2
            export G1_ONBOARD_CHECK=1
            if [[ $arg == --laptop ]]; then export G1_LAPTOP=1; fi
            ;;
        --nx-check|--nx-manual)
            [[ -z ${G1_NX_MODE:-} ]] || exit 2
            export G1_NX_MODE=${arg#--nx-}
            ;;
        --wifi) wifi=true ;;
        --reuse-sensors) reuse=true ;;
        *) echo "Unsupported CAD preview option: $arg" >&2; exit 2 ;;
    esac
done
if $auto && { $disabled || [[ -z ${G1_ONBOARD_CHECK:-} ]]; }; then
    echo 'Use --nx-auto only with (--laptop or --nx-core) --wifi and without --no-motion' >&2
    exit 2
fi
if [[ -n ${G1_ONBOARD_CHECK:-} ]]; then
    $wifi && [[ -z ${G1_NX_MODE:-} ]] || {
        echo 'Use --laptop or --nx-core with --wifi only. Motion is disabled.' >&2
        exit 2
    }
fi
umask 077
export ROBONIX_DEPLOY_DIR=$PWD ROBONIX_SOURCE_PATH=$(realpath ../..)
export PATH=/usr/bin:$HOME/.cargo/bin:$HOME/.local/bin:$PATH
if [[ -f env.sh ]]; then source env.sh; fi
unset G1_NX_CONFIRM
planner=live
if $auto; then planner=nx-auto; fi
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=0 ROBONIX_ATLAS=127.0.0.1:50051
export G1_ALLOW_MOTION=false G1_ARM_ACTIONS_ENABLED=false G1_ARM_ACTION_ACK=''
export G1_MAP_ID=5l_lab RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export NO_PROXY="127.0.0.1,localhost,${NO_PROXY:-}" no_proxy="127.0.0.1,localhost,${no_proxy:-}"
source /opt/ros/humble/setup.bash
mkdir -p cad_teb/rbnx-build
exec 9>cad_teb/rbnx-build/boot.lock
flock -n 9 || { echo 'CAD boot already running'; exit 1; }
if $wifi; then source cad_teb/scripts/wifi.sh; fi
if [[ -n ${G1_NX_MODE:-} ]]; then
    $wifi || { echo 'NX requires --wifi'; exit 2; }
    if [[ $G1_NX_MODE == manual ]] && $disabled; then exit 2; fi
    manifest=$PWD/.g1-boot-cad-nx.yaml
    export G1_IPC_SOCKET="$(mktemp -d /tmp/g1-nx.XXXXXXXX)/sdk.sock"
    ssh -F "$G1_WIFI_SSH" "$NX_HOST" 'cd ~/.local/share/robonix-g1/current && test -x g1_arm/g1_arm_action_cli && test -x g1_chassis/g1_loco_daemon && sha256sum nx_link.py' |
        grep -q "^$(sha256sum cad_teb/nx_link.py | cut -d' ' -f1) " || bash cad_teb/scripts/nx-build.sh
fi
log=$PWD/logs/unified-$(date +%Y%m%d-%H%M%S)
mkdir -p "$log"
echo "Logs: $log"
if [[ ! -f cad_teb/rbnx-build/.rbnx-built ]]; then rbnx build --no-update-check -p cad_teb; fi
if ss -H -ltn 'sport = :50051' | grep -q .; then
    echo "Atlas port 50051 is already in use. Check rbnx inspect before restarting." >&2
    exit 1
fi
if ! $reuse; then
    G1_PREVIEW_LOG="$log" bash cad_teb/scripts/sensors.sh 9>&- &
    sensors=$!
    for i in {1..100}; do
        if ! kill -0 "$sensors" 2>/dev/null; then
            echo "Sensor startup failed. Logs: $log" >&2
            exit 1
        fi
        grep -qs '^STAGE .* localization' "$log/restart-nodes.log" && break
        sleep 1
    done
    grep -q '^STAGE .* localization' "$log/restart-nodes.log"
    bash cad_teb/scripts/board.sh "$planner" >"$log/board.log" 2>&1 9>&- &
    board=$!
fi
export G1_CAD_PREVIEW=1
if [[ -n ${G1_ONBOARD_CHECK:-} ]]; then
    source cad_teb/scripts/nx-session.sh
    exit
fi
if $wifi; then
    bash cad_teb/scripts/wifi-relay.sh >"$log/wifi.log" 2>&1 9>&- &
    relay=$!
    trap 'kill "$relay" 2>/dev/null || true' EXIT
fi
if [[ -n "$DISPLAY" ]] && ! pgrep -fx "rviz2 -d $PWD/cad_teb/preview.rviz" >/dev/null; then
    bash cad_teb/scripts/rviz.sh >"$log/rviz.log" 2>&1 9>&- &
fi
echo 'Waiting for 5l_lab. Confirm localization with RViz 2D Pose Estimate.'
/usr/bin/python3 cad_teb/deployment.py
if [[ ${G1_NX_MODE:-} == manual ]]; then
    read -r -p '确认已定位、站稳、清场、有人持独立急停，输入 MANUAL 接通手动待命 ' G1_NX_CONFIRM
    [[ $G1_NX_CONFIRM == MANUAL ]] || exit 2
    export G1_NX_CONFIRM
fi
if ! $reuse; then kill -0 "$board" "$sensors"; fi
if $reuse && ! $wifi; then
    exec rbnx boot --no-update-check -f "$manifest"
fi
env --default-signal=INT rbnx boot --no-update-check -f "$manifest" 9>&- > >(tee "$log/boot.log") 2>&1 &
boot=$!
stop_boot() {
    if [[ -n ${monitor:-} ]]; then kill "$monitor" 2>/dev/null || true; fi
    if $wifi; then kill "$relay" 2>/dev/null || true; fi
    if kill -0 "$boot" 2>/dev/null; then
        kill -INT "$boot"
        wait "$boot" || true
    fi
}
trap stop_boot EXIT
trap 'exit 130' INT TERM
if [[ -n ${G1_NX_MODE:-} ]]; then
    for i in {1..240}; do
        kill -0 "$boot" || exit 1
        grep -qs 'component(s) up' "$log/boot.log" && break
        sleep 1
    done
    grep -q 'component(s) up' "$log/boot.log"
    skills=(semantic_navigation)
    if [[ $G1_NX_MODE == manual ]]; then skills+=(g1_arm_actions g1_basic_movement); fi
    bash cad_teb/scripts/activate.sh "${skills[@]}"
    echo "NX $G1_NX_MODE — checking odometry"
    (
        source cad_teb/scripts/env.sh
        exec /usr/bin/python3 -u nx_check.py
    ) 9>&- &
    monitor=$!
fi
wait -n "$boot" ${monitor:+"$monitor"} ${board:+"$board"} ${sensors:+"$sensors"} ${relay:+"$relay"}
