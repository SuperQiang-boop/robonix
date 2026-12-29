#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
export ROBONIX_CAPABILITY_ID=semantic_navigation ROBONIX_DRIVER_CONTRACT_ID=robonix/skill/semantic_navigation/driver
cd ../packages/semantic_navigation
exec /usr/bin/python3 -u -m semantic_navigation.service
