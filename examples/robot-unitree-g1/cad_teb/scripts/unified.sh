#!/bin/bash
# Never fall through to the legacy deployment on an error.
set -eo pipefail
cd "$(dirname "$0")/../.."
reuse=false
for arg in "$@"; do
    case "$arg" in
        --cad-teb|--no-motion) ;;
        --reuse-sensors) reuse=true ;;
        *) echo "Unsupported CAD preview option: $arg" >&2; exit 2 ;;
    esac
done
umask 077
export ROBONIX_DEPLOY_DIR=$PWD ROBONIX_SOURCE_PATH=$(realpath ../..)
export PATH=/usr/bin:$HOME/.cargo/bin:$HOME/.local/bin:$PATH
if [[ -f env.sh ]]; then source env.sh; fi
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=0 ROBONIX_ATLAS=127.0.0.1:50051
export G1_ALLOW_MOTION=false G1_ARM_ACTIONS_ENABLED=false G1_ARM_ACTION_ACK=''
export G1_MAP_ID=5l_lab RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export NO_PROXY="127.0.0.1,localhost,${NO_PROXY:-}" no_proxy="127.0.0.1,localhost,${no_proxy:-}"
source /opt/ros/humble/setup.bash
mkdir -p cad_teb/rbnx-build
exec 9>cad_teb/rbnx-build/boot.lock
flock -n 9 || { echo 'CAD boot already running'; exit 1; }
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
    bash cad_teb/scripts/board.sh live >"$log/board.log" 2>&1 9>&- &
    board=$!
fi
export G1_CAD_PREVIEW=1
if [[ -n "$DISPLAY" ]] && ! pgrep -fx "rviz2 -d $PWD/cad_teb/preview.rviz" >/dev/null; then
    bash cad_teb/scripts/rviz.sh >"$log/rviz.log" 2>&1 9>&- &
fi
echo 'Waiting for 5l_lab. Confirm localization with RViz 2D Pose Estimate.'
/usr/bin/python3 cad_teb/deployment.py
if ! $reuse; then kill -0 "$board" "$sensors"; fi
# End the local stack when the time-limited board preview exits.
if $reuse; then
    exec rbnx boot --no-update-check -f "$PWD/.g1-boot-cad-teb.yaml"
fi
env --default-signal=INT rbnx boot --no-update-check -f "$PWD/.g1-boot-cad-teb.yaml" 9>&- &
boot=$!
stop_boot() {
    if kill -0 "$boot" 2>/dev/null; then
        kill -INT "$boot"
        wait "$boot" || true
    fi
}
trap stop_boot EXIT
trap 'exit 130' INT TERM
wait -n "$boot" "$board" "$sensors"
