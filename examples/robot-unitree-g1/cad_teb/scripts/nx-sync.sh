#!/bin/bash
# Copy only sources and generated Python/IDL. Never copy laptop binaries or env.sh.
set -eo pipefail
cd "$(dirname "$0")/../.."
mkdir -p cad_teb/rbnx-build
source cad_teb/scripts/wifi.sh
remote=(ssh -F "$G1_WIFI_SSH" "$NX_HOST")
root=.local/share/robonix-g1/core
"${remote[@]}" "umask 077; mkdir -p $root/src/examples/robot-unitree-g1"
(
    cd ../..
    git ls-files -z Cargo.toml Cargo.lock system tools pylib/robonix-api ':!system/scene' |
        tar --null -T - -czf - capabilities system/scene/scene_service/geometry.py
) | "${remote[@]}" "tar xzf - -C $root/src"
camera=primitives/primitive-intel-realsense_d435i-camera-rbnx
model=rbnx-boot/cache/primitive-robot-description-rbnx
files=("$camera"/{realsense_camera,scripts,package_manifest.yaml,config.spec,rbnx-build/.rbnx-built,rbnx-build/codegen/{proto_gen,robonix_mcp_types}}
    "$model"/{robot_description,scripts,package_manifest.yaml,package_manifest.native.yaml,rbnx-build/.rbnx-built,rbnx-build/codegen/proto_gen}
    config/pilot_soul.md cad_teb/{bridge.py,control,config.spec,landmarks.yaml,scripts,verify.py}
    cad_teb/rbnx-build/codegen/ros2_idl/src/{map,navigation}
    packages/g1_chassis/{ros2_ws/src,sdk_daemon/include,config.spec}
    packages/{g1_arm,semantic_navigation}/capabilities
    packages/semantic_navigation/rbnx-build/codegen/robonix_mcp_types)
for name in g1_arm g1_chassis semantic_navigation; do
    files+=("packages/$name/$name" "packages/$name/scripts")
done
for dir in cad_teb packages/{g1_chassis,g1_arm,semantic_navigation}; do
    files+=("$dir/package_manifest.yaml" "$dir/CAPABILITY.md" "$dir/rbnx-build/codegen/proto_gen")
done
tar --exclude=__pycache__ -czf - "${files[@]}" |
    "${remote[@]}" "tar xzf - -C $root/src/examples/robot-unitree-g1"
