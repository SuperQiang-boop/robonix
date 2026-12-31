#!/bin/bash
# Run on the laptop with the existing G1 Humble image and Unitree SDK2 installed on NX.
set -eo pipefail
cd "$(dirname "$0")/../.."
mkdir -p cad_teb/rbnx-build
source cad_teb/scripts/wifi.sh
bash cad_teb/scripts/nx-build.sh
bash cad_teb/scripts/nx-sync.sh
ssh -F "$G1_WIFI_SSH" "$NX_HOST" 'bash -s' <<'NX'
set -eo pipefail
cd ~/.local/share/robonix-g1/core
exec 8>../control.lock
flock -n 8
docker run --rm -i --network host --user "$(id -u):$(id -g)" \
    -v "$PWD:/work" -e HOME=/work -w /work --entrypoint bash d435i-webstream:humble -s <<'BUILD'
set -eo pipefail
if [[ ! -x .cargo/bin/cargo ]]; then
    curl --retry 2 -fsSL https://sh.rustup.rs -o rustup.sh
    sh rustup.sh -y --no-modify-path --profile minimal --default-toolchain 1.97.1
fi
if ! python3 -m pip -V >/dev/null 2>&1; then
    curl --retry 2 -fsSL https://bootstrap.pypa.io/get-pip.py -o get-pip.py
    python3 get-pip.py --user
fi
python3 -m pip install --user grpcio==1.80.0 protobuf==6.33.6 'mcp>=1.27,<2' 'numpy<2' scipy pyyaml requests psutil tomli pillow
source .cargo/env
cd src
CARGO_PROFILE_DEV_DEBUG=0 CARGO_INCREMENTAL=0 cargo build --locked -j5 \
    -p robonix-cli -p robonix-atlas -p robonix-soma -p robonix-chronos \
    -p robonix-executor -p robonix-pilot -p robonix-liaison -p robonix-codegen
bash examples/robot-unitree-g1/cad_teb/scripts/nx-ros-build.sh
BUILD
NX
