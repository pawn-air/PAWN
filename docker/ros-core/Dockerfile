FROM ros:jazzy-ros-base-noble

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG PAWN_BUILD_JOBS=2

# pawn_slam's tracker finds the ORB-SLAM3 driver and vocabulary here.
ENV PAWN_DEPS=/opt/pawn_deps

RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        git \
        libboost-serialization-dev \
        libeigen3-dev \
        libgl1-mesa-dev \
        libglew-dev \
        libopencv-dev \
        libssl-dev \
        ninja-build \
        python3-colcon-common-extensions \
        python3-matplotlib \
        python3-numpy \
        python3-opencv \
        python3-websockets \
        python3-yaml \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*

# ORB-SLAM3 (GPLv3) and the pawn_orbslam3 driver, built by pawn_slam's own script with its pinned versions
# (Pangolin v0.6, ORB-SLAM3 4452a3c + pawn patch). Only the script and the driver sources are copied first, so a change
# elsewhere in pawn_slam does not rebuild ORB-SLAM3. Each ORB-SLAM3 file needs ~2 GB of RAM: keep PAWN_BUILD_JOBS low.
COPY --from=pawn_slam_source /scripts/ /tmp/pawn_slam/scripts/
COPY --from=pawn_slam_source /backends/ /tmp/pawn_slam/backends/
RUN JOBS="$PAWN_BUILD_JOBS" /tmp/pawn_slam/scripts/build_orbslam3.sh "$PAWN_DEPS" \
    && rm -rf /tmp/pawn_slam "$PAWN_DEPS/build" "$PAWN_DEPS/Pangolin/build" "$PAWN_DEPS/ORB_SLAM3/build" \
        "$PAWN_DEPS/ORB_SLAM3/Thirdparty/DBoW2/build" "$PAWN_DEPS/ORB_SLAM3/Thirdparty/g2o/build" \
    && test -x "$PAWN_DEPS/bin/pawn_orbslam3" && test -f "$PAWN_DEPS/ORB_SLAM3/Vocabulary/ORBvoc.txt"

WORKDIR /opt/pawn_ws

COPY --from=pawn_interfaces_source / ./src/pawn_interfaces/
COPY --from=pawn_slam_source / ./src/pawn_slam/
COPY --from=pawn_bringup_source / ./src/pawn_bringup/

RUN source /opt/ros/jazzy/setup.bash \
    && MAKEFLAGS="-j${PAWN_BUILD_JOBS}" colcon build --merge-install --executor sequential \
        --packages-select pawn_interfaces pawn_slam pawn_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release

COPY --chmod=0755 entrypoint.sh /usr/local/bin/pawn-ros-entrypoint
ENTRYPOINT ["/usr/local/bin/pawn-ros-entrypoint"]
