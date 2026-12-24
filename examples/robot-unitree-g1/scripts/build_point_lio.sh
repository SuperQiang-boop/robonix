#!/usr/bin/env bash
set -eo pipefail
export PATH="/usr/bin:$PATH"
source /opt/ros/humble/setup.bash
cd "$(dirname "$0")/.."
mkdir -p rbnx-build/point_lio
cd rbnx-build/point_lio

revision=a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7
if [[ ! -d src/point_lio/.git ]]; then
    git clone --filter=blob:none --no-checkout \
        https://github.com/dfloreaa/point_lio_ros2.git src/point_lio
    git -C src/point_lio sparse-checkout init --cone
    git -C src/point_lio sparse-checkout set config include launch Log rviz_cfg src
    git -C src/point_lio checkout --detach "$revision"
fi
if [[ $(git -C src/point_lio rev-parse HEAD) != "$revision" ]]; then
    echo "Expected Point-LIO $revision in $PWD/src/point_lio" >&2
    exit 1
fi

test -f src/point_lio/package.xml
if [[ ${1:-} == --nx ]]; then
    host=unitree@192.168.123.164
    ssh_args=(-o BatchMode=yes -o ConnectTimeout=5)
    git -C src/point_lio archive "$revision" CMakeLists.txt package.xml LICENSE Log config include launch rviz_cfg src |
        ssh "${ssh_args[@]}" "$host" 'mkdir -p robonix-point-lio/src/point_lio && tar -xf - -C robonix-point-lio/src/point_lio'
    sed 's/192\.168\.123\.100/192.168.123.164/g' "$HOME/fastdds_whitelist.xml" |
        ssh "${ssh_args[@]}" "$host" 'cat > robonix-point-lio/fastdds.xml'
    scp "${ssh_args[@]}" ../../scripts/point_lio_nx.sh "$host:robonix-point-lio/"
    exec ssh "${ssh_args[@]}" "$host" bash robonix-point-lio/point_lio_nx.sh build
fi
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --paths src/point_lio \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
test -x install/point_lio/lib/point_lio/pointlio_mapping
