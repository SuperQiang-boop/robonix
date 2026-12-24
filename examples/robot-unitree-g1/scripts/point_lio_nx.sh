#!/usr/bin/env bash
set -eo pipefail
cd "$HOME/robonix-point-lio"
image=fast_lio_buildenv:humble-arm64-20260723
docker_args=(--rm --pull never --user "$(id -u):$(id -g)" -e HOME=/tmp --entrypoint bash)
if [[ $1 == build ]]; then
    exec docker run "${docker_args[@]}" --network none -v "$PWD:/ws" -w /ws "$image" -ec '
        source /opt/ros/humble/setup.bash
        MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --paths src/point_lio \
            --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
        test -x install/point_lio/lib/point_lio/pointlio_mapping'
fi

domain=$1
shift
exec docker run "${docker_args[@]}" --init -i --network host --name "robonix-point-lio-$domain" \
    --tmpfs /ws/src/point_lio/Log:size=8m,mode=1777 -v "$PWD:/ws:ro" -w /tmp \
    -e ROS_DOMAIN_ID="$domain" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/ws/fastdds.xml "$image" -ec '
        source /opt/ros/humble/setup.bash
        /ws/install/point_lio/lib/point_lio/pointlio_mapping "$@" &
        pid=$!
        # A lost SSH connection must not leave an estimator publishing after a restart.
        while kill -0 "$pid" 2>/dev/null; do
            if ! read -rt 35; then
                # Point-LIO handles SIGINT in its processing loop before ROS teardown.
                kill -INT "$pid"
                (sleep 2; kill -KILL "$pid" 2>/dev/null) &
                break
            fi
        done
        wait "$pid"' bash "$@"
