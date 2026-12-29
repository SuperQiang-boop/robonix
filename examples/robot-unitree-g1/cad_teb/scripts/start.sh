#!/bin/bash
set -e
export ROBONIX_CAPABILITY_ID="${RBNX_INSTANCE_NAME:-$ROBONIX_CAPABILITY_ID}"
export ROBONIX_ATLAS="${ROBONIX_ATLAS:-127.0.0.1:50051}"
source "$(dirname "$0")/env.sh"
exec /usr/bin/python3 -u bridge.py
