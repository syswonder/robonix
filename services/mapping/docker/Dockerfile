# SPDX-License-Identifier: MulanPSL-2.0
# mapping_rbnx — RTAB-Map SLAM service image.
#
# Same packaging pattern as system/scene: own image so the package can
# pick its RMW + SLAM toolchain without polluting the sim image.
# --network host + --ipc=host at runtime so DDS/SHM line up with
# whatever sim/robot container is publishing the sensor topics.
#
# Algorithms shipped (selected via manifest config.algo):
#   rtabmap   — default. 2D lidar + RGBD fusion. Installed from apt
#               (ros-humble-rtabmap-ros); one library, rtabmap_util, is
#               rebuilt with a patch below. nav2's
#               amcl + map_server provide localization on a saved grid,
#               including global relocalization with no prior pose.
#   dlio      — Direct LiDAR-Inertial Odometry. Real-robot 3D Livox
#               path; expects the dlio package mounted at /ws/install
#               (separate slam_alt_ws colcon build), so this image
#               stays light.
#   fastlio2  — [BROKEN: drift] same /ws/install path as dlio.
#
#   slam_toolbox — 2D lidar mapping and localization with package-built nodes.
ARG ROS_BASE_IMAGE=robonix-ros:humble-ros-base
FROM ${ROS_BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

# ── TUNA mirrors ───────────────────────────────────────────────────
# Swap apt sources (Ubuntu/ports + ROS 2) to TUNA. Use `find` + sed
# --follow-symlinks because /etc/apt/sources.list.d/ros2.sources is
# a symlink into /usr/share/ros-apt-source/ in the upstream ros image.
RUN set -eux; \
    find /etc/apt/sources.list.d/ -maxdepth 1 \( -name '*.list' -o -name '*.sources' \) -print0 \
      | xargs -0 -r sed -i --follow-symlinks \
          -e 's|http://packages\.ros\.org/ros2/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g' \
          -e 's|^Types: deb deb-src$|Types: deb|'; \
    if [ -f /etc/apt/sources.list ]; then \
        sed -i --follow-symlinks \
            -e 's|http://archive\.ubuntu\.com/ubuntu/\?|https://mirrors.tuna.tsinghua.edu.cn/ubuntu/|g' \
            -e 's|http://security\.ubuntu\.com/ubuntu/\?|https://mirrors.tuna.tsinghua.edu.cn/ubuntu/|g' \
            -e 's|http://ports\.ubuntu\.com/ubuntu-ports/\?|https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports/|g' \
            /etc/apt/sources.list; \
    fi
ENV PIP_INDEX_URL=https://pypi.tuna.tsinghua.edu.cn/simple \
    UV_INDEX_URL=https://pypi.tuna.tsinghua.edu.cn/simple \
    HF_ENDPOINT=https://hf-mirror.com

# Runtime deps:
#   rtabmap-ros: SLAM core + rtabmap_viz GUI for dev inspection
#   tf2 / tf-transformations: pose lookups in atlas_bridge
#   pointcloud_to_laserscan: depth → 2D scan adapter (used by dlio
#     fallback paths and any future depth-only deploys)
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        python3-pip \
        python3-numpy \
        python3-yaml \
        build-essential cmake git python3-colcon-common-extensions libeigen3-dev libboost-serialization-dev \
        libboost-filesystem-dev libboost-system-dev libboost-thread-dev libtbb-dev \
        ros-humble-rtabmap-ros \
        ros-humble-imu-filter-madgwick \
        ros-humble-tf2-ros \
        ros-humble-tf-transformations \
        ros-humble-pointcloud-to-laserscan \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-rmw-zenoh-cpp \
        ros-humble-slam-toolbox \
        ros-humble-nav2-amcl \
        ros-humble-nav2-map-server \
        ros-humble-nav2-lifecycle-manager \
 && rm -rf /var/lib/apt/lists/*

# tf2 0.25.23, from the humble sync of 2026-09-07, can deadlock a node's TF
# buffer: waitForTransform and the listener's testTransformableRequests take
# the same two locks in opposite order (ros2/geometry2#982). The buffer then
# stops taking transforms, so costmaps and SLAM work from a frozen robot pose.
# 0.25.24 fixes it and so far only ros2-testing carries it. Remove this step
# once the main repository has 0.25.24.
RUN set -eux; \
    sed -e 's|^URIs: .*|URIs: http://packages.ros.org/ros2-testing/ubuntu|' \
        -e 's|^Types: .*|Types: deb|' \
        /etc/apt/sources.list.d/ros2.sources > /etc/apt/sources.list.d/ros2-testing.sources; \
    apt-get update; \
    apt-get install -y --no-install-recommends --only-upgrade \
        $(dpkg-query -W -f='${db:Status-Abbrev} ${Package}\n' 'ros-humble-tf2*' | awk '$1 == "ii" {print $2}'); \
    rm /etc/apt/sources.list.d/ros2-testing.sources; \
    rm -rf /var/lib/apt/lists/*; \
    dpkg --compare-versions "$(dpkg-query -W -f='${Version}' ros-humble-tf2-ros)" ge 0.25.24

# rtabmap_ros keeps the local grid of every node while a map topic has a
# subscriber, including nodes Rtabmap/MemoryThr moved to Long-Term Memory, so
# the cache has no bound. Remove this step once the apt package evicts them.
COPY rtabmap_ros-evict-local-grids.patch /tmp/
RUN set -eux; \
    version="$(dpkg-query -W -f='${Version}' ros-humble-rtabmap-util | cut -d- -f1)"; \
    git clone --depth 1 --branch "${version}-humble" https://github.com/introlab/rtabmap_ros /tmp/rtabmap_ros; \
    git -C /tmp/rtabmap_ros rev-parse HEAD; \
    git -C /tmp/rtabmap_ros apply /tmp/rtabmap_ros-evict-local-grids.patch; \
    bash -c 'source /opt/ros/humble/setup.bash && cd /tmp/rtabmap_ros \
        && colcon build --packages-select rtabmap_util --cmake-args -DCMAKE_BUILD_TYPE=Release'; \
    cp /tmp/rtabmap_ros/install/rtabmap_util/lib/librtabmap_util.so /opt/ros/humble/lib/librtabmap_util.so; \
    rm -rf /tmp/rtabmap_ros /tmp/rtabmap_ros-evict-local-grids.patch

RUN pip install --no-cache-dir \
        grpcio==1.80.0 \
        grpcio-tools==1.76.0 \
        protobuf==6.33.6 \
        'pyyaml>=6.0' \
        numpy \
        pillow \
        'mcp>=1.28.1,<2'

WORKDIR /mapping
COPY entrypoint.sh /entrypoint.sh
COPY no_shm_profile.xml /etc/fastrtps_no_shm.xml
RUN chmod +x /entrypoint.sh

# Left for operators who explicitly override RMW back to FastRTPS.
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fastrtps_no_shm.xml

ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp

ENTRYPOINT ["/entrypoint.sh"]
