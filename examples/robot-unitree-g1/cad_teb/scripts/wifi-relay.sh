#!/bin/bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
remote=(ssh -F "$G1_WIFI_SSH" "$RK_HOST")
for i in {1..120}; do
    if "${remote[@]}" docker exec g1_p0_retry test -f /tmp/g1_idl/install/local_setup.bash; then break; fi
    sleep 1
done
"${remote[@]}" 'docker exec -i g1_p0_retry bash -c "cat >/tmp/wifi_relay.py"' <wifi_relay.py
ssh -F "$G1_WIFI_SSH" "$NX_HOST" 'docker exec -i g1_p0_depth bash -c "cat >/tmp/wifi_relay.py"' <wifi_relay.py
exec /usr/bin/python3 -u wifi_relay.py
