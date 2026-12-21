# syntax=docker/dockerfile:1
FROM ros:jazzy-ros-base-noble

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG PAWN_TORCH_VARIANT=cpu

ENV PATH=/opt/pawn-vision-venv/bin:$PATH \
    PYTHONUNBUFFERED=1

RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        libgl1 \
        libglib2.0-0t64 \
        python3-colcon-common-extensions \
        python3-venv \
        ros-jazzy-ament-cmake \
        ros-jazzy-cv-bridge \
        ros-jazzy-rosidl-default-generators \
        ros-jazzy-rosidl-default-runtime \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m venv --system-site-packages /opt/pawn-vision-venv

COPY vision/constraints.txt /tmp/vision-constraints.txt
COPY --from=pawn_vision_source /requirements.txt /tmp/vision-requirements.txt

RUN python -m pip install --no-cache-dir --constraint /tmp/vision-constraints.txt \
        --index-url "https://download.pytorch.org/whl/$PAWN_TORCH_VARIANT" \
        "torch==2.9.1+$PAWN_TORCH_VARIANT" "torchvision==0.24.1+$PAWN_TORCH_VARIANT" \
    && python -m pip install --no-cache-dir --constraint /tmp/vision-constraints.txt \
        --requirement /tmp/vision-requirements.txt

WORKDIR /opt/pawn_ws
COPY --from=pawn_interfaces_source / ./src/pawn_interfaces/
COPY --from=pawn_vision_source / ./src/pawn_vision/
COPY --from=pawn_bringup_source / ./src/pawn_bringup/

RUN source /opt/ros/jazzy/setup.bash \
    && python /usr/bin/colcon build --merge-install --executor sequential --packages-select pawn_interfaces pawn_vision pawn_bringup \
    && source install/local_setup.bash \
    && ros2 pkg prefix pawn_interfaces \
    && ros2 pkg prefix pawn_vision \
    && ros2 pkg prefix pawn_bringup

WORKDIR /opt/pawn-vision

# Include verified weights so inference can start while connected to Tello Wi-Fi.
ADD --checksum=sha256:cce8b30758621622a03119677709d172f2ec1a2f0452279bda37732fcffb00af https://github.com/pawn-air/PAWN/releases/download/v1.0-weights/crack_seg_yolo.pt weights/crack_seg_yolo.pt
ADD --checksum=sha256:ac0a10257b2bc1f20c9d957f8adeeb61dd6140322fc19d0b4a116cb491776d16 https://github.com/pawn-air/PAWN/releases/download/v1.0-weights/fire_smoke_yolo.pt weights/fire_smoke_yolo.pt
ADD --checksum=sha256:6a5079094fd45165ea03de2561b91bd944b27d108a94df125f793486e9331419 https://github.com/pawn-air/PAWN/releases/download/v1.0-weights/hazard_signs_yolo11n.pt weights/hazard_signs_yolo11n.pt
ADD --checksum=sha256:18bf797fb24d38a9b26a4e6b3fb9ad3182fb2b4b56a6677fb41575a760a1d2a4 https://github.com/pawn-air/PAWN/releases/download/v1.0-weights/heavy_structural_yolo11n.pt weights/heavy_structural_yolo11n.pt
ADD --checksum=sha256:869e83fcdffdc7371fa4e34cd8e51c838cc729571d1635e5141e3075e9319dc0 https://github.com/pawn-air/PAWN/releases/download/v1.0-weights/yolo11n-pose.pt weights/yolo11n-pose.pt
ADD --checksum=sha256:0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1 https://github.com/pawn-air/PAWN/releases/download/v1.0-weights/yolo11n.pt weights/yolo11n.pt

COPY --chmod=0755 ros-core/entrypoint.sh /usr/local/bin/pawn-ros-entrypoint
ENTRYPOINT ["/usr/local/bin/pawn-ros-entrypoint"]
