#!/bin/bash
set -e
case "${1:-live}" in
    live) export ROS_DOMAIN_ID=87 ROBONIX_ATLAS=127.0.0.1:50187 ;;
    fixture) export ROS_DOMAIN_ID=89 ROBONIX_ATLAS=127.0.0.1:50189 ;;
    *) exit 2 ;;
esac
source "$(dirname "$0")/env.sh"
log="$ROBONIX_DEPLOY_DIR/logs/cad-teb-$ROS_DOMAIN_ID-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$log"
echo "$log"
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    wait || true
}
trap cleanup EXIT
trap 'exit 0' TERM INT
if [[ $ROS_DOMAIN_ID == 89 ]]; then
    /usr/bin/python3 tools/fixture.py >"$log/fixture.log" 2>&1 &
    pids+=($!)
fi
robonix-atlas --listen "$ROBONIX_ATLAS" --capabilities "$ROBONIX_SOURCE_PATH/capabilities,$ROBONIX_DEPLOY_DIR/packages/semantic_navigation/capabilities" >"$log/atlas.log" 2>&1 &
pids+=($!)
sleep 1
kill -0 "$!"
ROBONIX_CAPABILITY_ID=mapping ROBONIX_DRIVER_CONTRACT_ID=robonix/lifecycle/driver /usr/bin/python3 -u bridge.py >"$log/mapping.log" 2>&1 &
pids+=($!)
ROBONIX_CAPABILITY_ID=cad_teb ROBONIX_DRIVER_CONTRACT_ID=robonix/lifecycle/driver /usr/bin/python3 -u bridge.py >"$log/cad_teb.log" 2>&1 &
pids+=($!)
bash scripts/semantic.sh >"$log/semantic_navigation.log" 2>&1 &
pids+=($!)
for provider in mapping cad_teb semantic_navigation; do
    for i in {1..80}; do
        grep -q 'awaiting Driver' "$log/$provider.log" && break
        sleep .2
    done
    if [[ $provider == semantic_navigation ]]; then
        export PYTHONPATH="$ROBONIX_DEPLOY_DIR/packages/semantic_navigation/rbnx-build/codegen/proto_gen:$PYTHONPATH"
    fi
    /usr/bin/python3 verify.py "$provider" 0 1
done
echo "ACTIVE $ROBONIX_ATLAS"
wait -n
