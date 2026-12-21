FROM ros:jazzy-ros-base-noble

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG PAWN_PACKAGE

RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        build-essential \
        cmake \
        python3-colcon-common-extensions \
        python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/pawn_ws

COPY --from=pawn_interfaces_source / ./src/pawn_interfaces/
COPY --from=pawn_package_source / ./src/components/
COPY --from=pawn_bringup_source / ./src/pawn_bringup/

RUN (test -f /etc/ros/rosdep/sources.list.d/20-default.list || rosdep init) \
    && rosdep update --rosdistro jazzy \
    && apt-get update \
    && rosdep install --from-paths src --ignore-src --rosdistro jazzy -y \
    && rm -rf /var/lib/apt/lists/* \
    && source /opt/ros/jazzy/setup.bash \
    && colcon list --names-only | grep -Fx -- "$PAWN_PACKAGE" \
    && colcon build --merge-install --executor sequential --packages-up-to pawn_bringup "$PAWN_PACKAGE"

COPY --chmod=0755 ros-core/entrypoint.sh /usr/local/bin/pawn-ros-entrypoint
ENTRYPOINT ["/usr/local/bin/pawn-ros-entrypoint"]
