#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
mkdir -p cad_teb/rbnx-build
source cad_teb/scripts/wifi.sh
tar cf - packages/g1_chassis/sdk_daemon/{CMakeLists.txt,include,src} packages/g1_arm/{CMakeLists.txt,src/g1_arm_action_cli.cpp} cad_teb/nx_link.py |
ssh -F "$G1_WIFI_SSH" "$NX_HOST" 'set -e
umask 077
root=$HOME/.local/share/robonix-g1
mkdir -p "$root"
exec 8>"$root/control.lock"
flock -n 8
dir=$(mktemp -d "$root/build.XXXXXXXX")
cd "$dir"
tar xf -
cp cad_teb/nx_link.py .
for pkg in g1_chassis/sdk_daemon g1_arm; do
    b=${pkg%%/*}
    cmake -S packages/$pkg -B "$b" -DUNITREE_SDK2_DIR="$HOME/unitree_sdk2" -DBUILD_EXAMPLES=OFF
    nice -n 15 cmake --build "$b" -j1
done
ln -s "$dir" "$dir/current"
mv -Tf "$dir/current" "$root/current"
echo "$dir"'
