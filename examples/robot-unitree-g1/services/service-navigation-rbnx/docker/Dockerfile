# SPDX-License-Identifier: Apache-2.0
# nav2_wrapper_rbnx — Nav2 navigation service image.
#
# Why a container: nav2_wrapper drives a system-installed Nav2 stack, but
# many hosts (x86 dev boxes, the webots CI machine) have no host ROS2 at
# all. This image bundles ROS2 Humble + nav2_bringup so the wrapper runs
# anywhere docker does — the same portability story as mapping_rbnx. The
# native (host-ROS2) path stays available via scripts/start_native.sh for
# robots whose host already runs ROS2.
#
# --network host + --ipc=host at runtime so DDS/SHM line up with whatever
# sim/robot container publishes /map, /odom, /scan and consumes /cmd_vel.
ARG ROS_BASE_IMAGE=robonix-ros:humble-ros-base
FROM ${ROS_BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

# ── apt + pypi mirrors (aliyun started returning 403 here) ──────────────────────────────────────────────────
# Ubuntu/ports + pypi stay on Huawei (they work); the ROS 2 index goes to
# TUNA because Huawei's /ros2/ubuntu Packages.gz has been stale for days
# (size mismatch vs its Release file → apt aborts).
RUN set -eux; \
    find /etc/apt/sources.list.d/ -maxdepth 1 \( -name '*.list' -o -name '*.sources' \) -print0 \
      | xargs -0 -r sed -i --follow-symlinks \
          -e 's|http://packages\.ros\.org/ros2/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g' \
          -e 's|^Types: deb deb-src$|Types: deb|'; \
    if [ -f /etc/apt/sources.list ]; then \
        sed -i --follow-symlinks \
            -e 's|http://archive\.ubuntu\.com/ubuntu/\?|https://repo.huaweicloud.com/ubuntu/|g' \
            -e 's|http://security\.ubuntu\.com/ubuntu/\?|https://repo.huaweicloud.com/ubuntu/|g' \
            -e 's|http://ports\.ubuntu\.com/ubuntu-ports/\?|https://repo.huaweicloud.com/ubuntu-ports/|g' \
            /etc/apt/sources.list; \
    fi
ENV PIP_INDEX_URL=https://repo.huaweicloud.com/repository/pypi/simple

# Nav2 stack + tf + the pointcloud→laserscan adapter (for 3D-lidar-only
# robots whose costmap wants a LaserScan).
# Debs survive across builds; the lists stay in the layer so the
# image does not grow.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    apt-get update \
 && apt-get install -y --no-install-recommends \
        python3-pip \
        python3-yaml \
        build-essential \
        python3-colcon-common-extensions \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        ros-humble-nav2-mppi-controller \
        ros-humble-nav2-rotation-shim-controller \
        ros-humble-nav2-smac-planner \
        ros-humble-tf2-ros \
        ros-humble-pointcloud-to-laserscan \
        ros-humble-rtabmap-util \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-rmw-zenoh-cpp \
 && rm -rf /var/lib/apt/lists/*

# The pip shipped with the ROS Humble base image (22.x) crashes while resolving
# the set below: pip/_internal/resolution/resolvelib/resolver.py raises
# AssertionError in get_topological_weights. That is a resolver bug rather than
# a conflict between these requirements, and it is fixed in newer pip, so
# upgrade before resolving anything.
RUN --mount=type=cache,target=/root/.cache/pip,sharing=locked pip install --upgrade 'pip>=24'

# grpcio-tools 1.83+ needs setuptools>=77, while ROS colcon-core requires <80.
RUN --mount=type=cache,target=/root/.cache/pip,sharing=locked pip install \
        'setuptools>=77,<80' \
        grpcio>=1.60.0 \
        grpcio-tools>=1.60.0 \
        'mcp>=1.0,<2' \
        fastmcp>=3 \
        protobuf>=4.25.0 \
        pyyaml>=6.0

COPY terminal_controller /tmp/terminal_controller
RUN . /opt/ros/humble/setup.sh \
 && colcon --log-base /tmp/terminal_log build \
      --base-paths /tmp/terminal_controller --build-base /tmp/terminal_build \
      --install-base /opt/robonix_nav2_terminal --cmake-args -DBUILD_TESTING=OFF \
 && rm -rf /tmp/terminal_controller /tmp/terminal_log /tmp/terminal_build

WORKDIR /nav2
COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/no_shm_profile.xml /etc/fastrtps_no_shm.xml
RUN chmod +x /entrypoint.sh

# Left for operators who explicitly override RMW back to FastRTPS.
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fastrtps_no_shm.xml \
    RMW_IMPLEMENTATION=rmw_zenoh_cpp

ENTRYPOINT ["/entrypoint.sh"]
