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

# The PyTorch index tags x86_64 wheels with +<variant>; some aarch64 (Apple Silicon, Jetson) wheels of
# the same release carry no local tag. Try the tagged pin first, then the same release untagged.
RUN for tag in "+$PAWN_TORCH_VARIANT" ""; do \
        python -m pip install --no-cache-dir --constraint /tmp/vision-constraints.txt \
            --index-url "https://download.pytorch.org/whl/$PAWN_TORCH_VARIANT" \
            "torch==2.9.1$tag" "torchvision==0.24.1$tag" && break; \
    done \
    && python -c "import torch, torchvision; print('torch', torch.__version__, 'torchvision', torchvision.__version__)" \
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
ADD --checksum=sha256:ea59703f3a479318f01ab7c1f61f020ce68b0f38219a7a3ad2d56d641b19f7a1 https://github.com/pawn-air/PAWN/releases/download/v3.2-weights/crack_seg_yolo.pt weights/crack_seg_yolo.pt
ADD --checksum=sha256:087f3461f5dd4d415edbea3ee2cad30f4013ceadc8be9a90e21008d891607dc8 https://github.com/pawn-air/PAWN/releases/download/v3.2-weights/fire_smoke_yolo.pt weights/fire_smoke_yolo.pt
ADD --checksum=sha256:fe00ba974f073626b1415caa62773f8dbb649530be8453f7e7aa4a1b415f107e https://github.com/pawn-air/PAWN/releases/download/v3.2-weights/hazard_signs_yolo11n.pt weights/hazard_signs_yolo11n.pt
ADD --checksum=sha256:a7377adb8d4c2f718ca34889d1e0a842b35b608a85b2bde303729f77e97931f0 https://github.com/pawn-air/PAWN/releases/download/v3.2-weights/heavy_structural_yolo11n.pt weights/heavy_structural_yolo11n.pt
ADD --checksum=sha256:85a76fe86dd8afe384648546b56a7a78580c7cb7b404fc595f97969322d502d5 https://github.com/pawn-air/PAWN/releases/download/v3.2-weights/yolo11s.pt weights/yolo11s.pt
ADD --checksum=sha256:1060bda4a27012060eca246f9b2adeea22eabb045a1e58f8d229be29b7ebc2ba https://github.com/pawn-air/PAWN/releases/download/v3.2-weights/yolo11s-pose.pt weights/yolo11s-pose.pt
ADD --checksum=sha256:2b6cf45cddbde13b4e80ecafcdb68c5d70ca3527dfe180ec60d35ec0b05a2523 https://github.com/pawn-air/PAWN/releases/download/v3.2-weights/person_fallen_yolo11s.pt weights/person_fallen_yolo11s.pt

COPY --chmod=0755 ros-core/entrypoint.sh /usr/local/bin/pawn-ros-entrypoint
ENTRYPOINT ["/usr/local/bin/pawn-ros-entrypoint"]
