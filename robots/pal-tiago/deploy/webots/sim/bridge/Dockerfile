# SPDX-License-Identifier: MulanPSL-2.0
# ROS 2 Humble + Webots (GUI) + Nav2 deps + Python deps for robonix
# drivers that get `docker exec`'d into this container by `rbnx boot`.
# This image is the SIM container; it does NOT contain robonix driver
# code. Driver code lives in each primitive/service package directory
# on the host and is bind-mounted in by compose.yaml under /robonix_pkgs.
# Build context = the directory containing this Dockerfile (sim/bridge/).
ARG ROS_BASE_IMAGE=osrf/ros:humble-desktop-full
FROM ${ROS_BASE_IMAGE}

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
ENV DEBIAN_FRONTEND=noninteractive

# xvfb / Xorg / mesa-utils / pciutils are needed by the headless display
# backends (`WEBOTS_HEADLESS_MODE` in entrypoint.sh). They are tiny and
# the legacy host-DISPLAY path doesn't use them, so keeping them always
# installed avoids a second image variant.
RUN apt-get update && apt-get install -y --no-install-recommends \
    libxcb-cursor0 \
    xvfb \
    xserver-xorg-core \
    mesa-utils \
    pciutils \
    python3-pip \
    python3-colcon-common-extensions \
    unzip \
    ros-humble-nav2-msgs \
    ros-humble-nav2-bringup \
    ros-humble-webots-ros2 \
    ros-humble-webots-ros2-driver \
    ros-humble-controller-manager \
    ros-humble-diagnostic-updater \
    ros-humble-diff-drive-controller \
    ros-humble-joint-state-broadcaster \
    ros-humble-robot-state-publisher \
    ros-humble-tf2-ros \
    ros-humble-rmw-zenoh-cpp \
    wget \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# tf2 0.25.23, the Humble release at the time of writing, deadlocks a
# Buffer: waitForTransform and the listener's testTransformableRequests take
# the same two locks in opposite order (ros2/geometry2#982). rviz2 runs in
# this container and stops responding a few minutes into mapping. 0.25.24
# fixes it and so far only ros2-testing carries it; the navigation package
# image does the same. Remove this step once the main repository has 0.25.24.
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

# Webots simulator (Cyberbotics .deb; apt "webots" is often unavailable on minimal images)
# Match ros-humble-webots-ros2 (~2025.x) — see https://github.com/cyberbotics/webots/releases
# Default URL uses ghfast.top mirror for reliable access; override with
# --build-arg WEBOTS_DEB_URL=https://github.com/... for direct GitHub.
ARG WEBOTS_DEB_URL=https://github.com/cyberbotics/webots/releases/download/R2025a/webots_2025a_amd64.deb
RUN set -eux; \
    ok=0; \
    for u in "${WEBOTS_DEB_URL}" \
        "https://gh-proxy.com/https://github.com/cyberbotics/webots/releases/download/R2025a/webots_2025a_amd64.deb" \
        "https://hk.gh-proxy.com/https://github.com/cyberbotics/webots/releases/download/R2025a/webots_2025a_amd64.deb" \
        "https://github.com/cyberbotics/webots/releases/download/R2025a/webots_2025a_amd64.deb"; do \
        if wget --tries=2 --timeout=30 --progress=dot:giga -O /tmp/webots.deb "$u"; then ok=1; break; fi; \
    done; \
    test "$ok" = 1; \
    ls -lh /tmp/webots.deb; \
    apt-get update; \
    apt-get install -y --no-install-recommends /tmp/webots.deb; \
    rm -f /tmp/webots.deb; \
    rm -rf /var/lib/apt/lists/*

# Keep the remote viewer in read-only W3D broadcast mode. The public stream
# port is injected by viewer_server.py at runtime so custom ports work with
# both host and bridge networking. Webots' raw stream remains on port 1234.
RUN sed -i \
      -e 's#https://cyberbotics.com/wwi/R2025a/WebotsView.js#/wwi-full/WebotsView.js#' \
      -e 's#</body>#<script>const wsPort=new URLSearchParams(location.search).get("wsPort")||"__WEBOTS_STREAM_PORT__";document.getElementById("IP-input").value="ws://"+location.hostname+":"+wsPort;document.getElementById("mode").value="w3d";document.getElementById("broadcast").checked=true;</script></body>#' \
    /usr/local/webots/resources/web/streaming_viewer/index.html

# Python deps used by the robonix driver processes that will be `docker
# exec`'d into this container. (Drivers themselves live on host; their
# Python imports resolve against this image's site-packages + the
# bind-mounted package dirs under /robonix_pkgs.)
ENV PIP_BREAK_SYSTEM_PACKAGES=1
# Ubuntu 22.04 ships pip 22.0.x, whose resolver hits a known AssertionError
# (get_topological_weights, fixed in pip 22.1) on dependency cycles. fastmcp
# 3.4.7 introduced such a cycle via fastmcp-slim -> py-key-value-aio ->
# keyring, so the stock pip must be upgraded before the real install.
# Exact pins: this image exists for CI, and an open range here means any
# upstream release can break every run overnight, as fastmcp 3.4.7 did.
# Bump the set deliberately, in its own commit.
RUN python3 -m pip install --no-cache-dir --upgrade pip && \
    python3 -m pip install --no-cache-dir \
    "grpcio==1.80.0" "protobuf==6.33.6" "mcp==1.29.0" "fastmcp==3.4.7" \
    numpy Pillow "uvicorn==0.52.3" "httpx==0.28.1" "websockets==16.1.1"

COPY _chronos_wheels/robonix_chronos_clock-*.whl /tmp/chronos-wheels/
RUN set -- /tmp/chronos-wheels/robonix_chronos_clock-*.whl \
    && test "$#" -eq 1 \
    && python3 -m pip install --no-deps "$1" \
    && rm -rf /tmp/chronos-wheels

ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp

# Build context is sim/bridge/ — ros_ws lives one level up at sim/ros_ws/.
# Compose passes context: ../ so we COPY from there.
WORKDIR /colcon_ws
COPY ros_ws/src/eaios_webots src/eaios_webots
RUN bash -lc "source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select eaios_webots"

COPY bridge/entrypoint.sh /entrypoint.sh
COPY bridge/viewer_server.py /viewer_server.py
COPY bridge/webots_stream_proxy.py /webots_stream_proxy.py
COPY bridge/streaming_healthcheck.py /streaming_healthcheck.py
COPY bridge/zenoh_scouting_iface.py /zenoh_scouting_iface.py
COPY bridge/zenoh_pin_config.py /zenoh_pin_config.py
COPY bridge/zenoh_router_ready.py /zenoh_router_ready.py
RUN chmod +x /entrypoint.sh /viewer_server.py /webots_stream_proxy.py /streaming_healthcheck.py /zenoh_scouting_iface.py /zenoh_pin_config.py /zenoh_router_ready.py

WORKDIR /
ENTRYPOINT ["/entrypoint.sh"]
