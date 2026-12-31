#!/bin/bash
set -e
if [[ ${1:-} == wifi ]]; then
    export G1_WIFI_PROFILE="$(realpath "$(dirname "$0")/../wifi.xml")"
    set -- unified
fi
case "${1:-live}" in
    unified|object) export ROS_DOMAIN_ID=87 ROBONIX_ATLAS=127.0.0.1:50051 G1_CAD_PREVIEW=1 ;;
    live) export ROS_DOMAIN_ID=87 ROBONIX_ATLAS=127.0.0.1:50187 ;;
    fixture) export ROS_DOMAIN_ID=89 ROBONIX_ATLAS=127.0.0.1:50189 ;;
    *) exit 2 ;;
esac
source "$(dirname "$0")/env.sh"
export NO_PROXY='*' no_proxy='*'
if [[ ${1:-} == object ]]; then
    export PYTHONPATH="$ROBONIX_DEPLOY_DIR/packages/semantic_navigation/rbnx-build/codegen/proto_gen:$PYTHONPATH"
    exec /usr/bin/python3 -u check_object.py "${2:?provide a Scene object or landmark name}"
fi
exec /usr/bin/python3 -u smoke.py
