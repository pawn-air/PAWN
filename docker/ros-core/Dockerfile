FROM ros:jazzy-ros-base-noble

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG PAWN_BUILD_JOBS=2
ARG PANGOLIN_REVISION=73967b39ad2cf84245cf877ce0879dc0909d3be4

ENV ORB_SLAM3_DIR=/opt/orbslam3 \
    CMAKE_PREFIX_PATH=/opt/pangolin

RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        git \
        libboost-serialization-dev \
        libegl1-mesa-dev \
        libeigen3-dev \
        libepoxy-dev \
        libgl1-mesa-dev \
        libglew-dev \
        libjpeg-dev \
        liboctomap-dev \
        libopencv-dev \
        libpng-dev \
        libssl-dev \
        libx11-dev \
        pkg-config \
        python3-colcon-common-extensions \
        python3-opencv \
        python3-yaml \
        ros-jazzy-ament-cmake \
        ros-jazzy-cv-bridge \
        ros-jazzy-octomap-msgs \
        ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*

# Pangolin v0.9.3
RUN git init --quiet /tmp/pangolin \
    && git -C /tmp/pangolin fetch --depth 1 https://github.com/stevenlovegrove/Pangolin.git "$PANGOLIN_REVISION" \
    && git -C /tmp/pangolin checkout --quiet --detach FETCH_HEAD \
    && cmake -S /tmp/pangolin -B /tmp/pangolin/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/opt/pangolin \
        -DCMAKE_INSTALL_LIBDIR=lib \
        -DCMAKE_INSTALL_RPATH='$ORIGIN' \
        -DBUILD_EXAMPLES=OFF \
        -DBUILD_TOOLS=OFF \
        -DBUILD_TESTS=OFF \
        -DBUILD_PANGOLIN_PYTHON=OFF \
    && cmake --build /tmp/pangolin/build --parallel "$PAWN_BUILD_JOBS" \
    && cmake --install /tmp/pangolin/build \
    && rm -rf /tmp/pangolin

COPY --from=orbslam3_patch_source / /tmp/orbslam3_patch/

# Keep CPU builds portable across machines by dropping upstream -march=native.
RUN orb_revision=$(cat /tmp/orbslam3_patch/local_orbslam3_revision.txt) \
    && git init --quiet "$ORB_SLAM3_DIR" \
    && git -C "$ORB_SLAM3_DIR" fetch --depth 1 https://github.com/UZ-SLAMLab/ORB_SLAM3.git "$orb_revision" \
    && git -C "$ORB_SLAM3_DIR" checkout --quiet --detach FETCH_HEAD \
    && git -C "$ORB_SLAM3_DIR" apply /tmp/orbslam3_patch/orbslam3_clean.patch \
    && sed -i 's/ -march=native//g' \
        "$ORB_SLAM3_DIR/CMakeLists.txt" \
        "$ORB_SLAM3_DIR/Thirdparty/DBoW2/CMakeLists.txt" \
        "$ORB_SLAM3_DIR/Thirdparty/g2o/CMakeLists.txt" \
    && cmake -S "$ORB_SLAM3_DIR/Thirdparty/DBoW2" -B /tmp/orb-build/DBoW2 -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/orb-build/DBoW2 --parallel "$PAWN_BUILD_JOBS" \
    && cmake -S "$ORB_SLAM3_DIR/Thirdparty/g2o" -B /tmp/orb-build/g2o -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/orb-build/g2o --parallel "$PAWN_BUILD_JOBS" \
    && cmake -S "$ORB_SLAM3_DIR" -B /tmp/orb-build/core -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/orb-build/core --target ORB_SLAM3 --parallel "$PAWN_BUILD_JOBS" \
    && tar -xf "$ORB_SLAM3_DIR/Vocabulary/ORBvoc.txt.tar.gz" -C "$ORB_SLAM3_DIR/Vocabulary" \
    && rm -rf /tmp/orb-build "$ORB_SLAM3_DIR/.git"

RUN printf '%s\n' \
        /opt/pangolin/lib \
        "$ORB_SLAM3_DIR/lib" \
        "$ORB_SLAM3_DIR/Thirdparty/DBoW2/lib" \
        "$ORB_SLAM3_DIR/Thirdparty/g2o/lib" \
        > /etc/ld.so.conf.d/pawn-slam.conf \
    && ldconfig

WORKDIR /opt/pawn_ws

COPY --from=pawn_interfaces_source / ./src/pawn_interfaces/
COPY --from=pawn_orbslam3_source / ./src/pawn_orbslam3/
COPY --from=pawn_slam_source / ./src/pawn_slam/
COPY --from=pawn_bringup_source / ./src/pawn_bringup/

RUN source /opt/ros/jazzy/setup.bash \
    && MAKEFLAGS="-j${PAWN_BUILD_JOBS}" colcon build --merge-install --executor sequential \
        --packages-select pawn_interfaces pawn_orbslam3 pawn_slam pawn_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release

COPY --chmod=0755 entrypoint.sh /usr/local/bin/pawn-ros-entrypoint
ENTRYPOINT ["/usr/local/bin/pawn-ros-entrypoint"]
