# mujoco_stage (with MuJoCo and the robots library) on Ubuntu 24.04, for amd64 and arm64: the library is
# installed in /usr/local, and the examples are in /opt/mujoco_stage/examples.
#
# Build it from the root of this repository (or with the compose files of this folder):
#   docker build -f docker/Dockerfile -t mujoco_stage .
# For the realistic images (Filament), add: --build-arg FILAMENT=ON
FROM ubuntu:24.04
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

########################################################################################################
# DQ Robotics comes from its PPA, and sas_cpp (libmarinholab-sas-core) from the SmartArmStack apt repository. The
# fingerprint of the key of SmartArmStack is checked, so a replaced key fails the build.
RUN apt-get update && \
    apt-get install -y --no-install-recommends ca-certificates curl gnupg software-properties-common && \
    add-apt-repository -y ppa:dqrobotics-dev/development && \
    curl -fsSL https://smartarmstack.github.io/smart_arm_stack_ROS2/KEY.gpg \
        | gpg --dearmor > /usr/share/keyrings/smartarmstack.gpg && \
    gpg --show-keys --with-colons /usr/share/keyrings/smartarmstack.gpg \
        | grep -q '^fpr:::::::::C44FEDE1355A5DBAF5758466E1608D5BE04DABBD:$' && \
    echo "deb [signed-by=/usr/share/keyrings/smartarmstack.gpg] https://smartarmstack.github.io/smart_arm_stack_ROS2 ./" \
        > /etc/apt/sources.list.d/smartarmstack.list && \
    rm -rf /var/lib/apt/lists/*

########################################################################################################
# The build tools, GLFW and OpenGL (the window), EGL and Mesa (to draw without a GPU, and the cameras without a
# display), DQ Robotics, sas_cpp, the solver of an example (qpOASES), and ffmpeg (to
# record videos)
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        build-essential \
        ccache \
        cmake \
        ffmpeg \
        git \
        libeigen3-dev \
        libglfw3-dev \
        libgl1-mesa-dev \
        libgl1-mesa-dri \
        libegl-dev \
        libegl-mesa0 \
        libdqrobotics \
        libmarinholab-sas-core \
        libmarinholab-solver-qpoases && \
    rm -rf /var/lib/apt/lists/*

########################################################################################################
# Optional: the realistic images (Filament) need Vulkan. These are its loader and Mesa's drivers, which include the one
# that renders without a GPU; the driver of NVIDIA comes from the NVIDIA Container Toolkit.
ARG FILAMENT=OFF
RUN if [ "$FILAMENT" = ON ]; then \
        apt-get update && \
        apt-get install -y --no-install-recommends libvulkan1 mesa-vulkan-drivers && \
        rm -rf /var/lib/apt/lists/*; \
    fi

########################################################################################################
# Build and install the library, which downloads and builds MuJoCo, and keep the examples. The compilation is cached
# (ccache), so the image is built faster after a change in the source.
COPY . /opt/mujoco_stage/source
RUN --mount=type=cache,target=/root/.cache/ccache \
    cmake -S /opt/mujoco_stage/source -B /tmp/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DCMAKE_C_COMPILER_LAUNCHER=ccache \
        -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
        -DMUJOCO_STAGE_BUILD_FILAMENT="$FILAMENT" \
        -DMUJOCO_STAGE_BUILD_TESTS=OFF && \
    cmake --build /tmp/build -j"$(nproc)" && \
    cmake --install /tmp/build && \
    ldconfig && \
    mkdir /opt/mujoco_stage/examples && \
    find /tmp/build/examples -maxdepth 1 -type f \( -executable -o -name '*.xml' \) \
        -exec cp -t /opt/mujoco_stage/examples {} + && \
    rm -rf /tmp/build

WORKDIR /opt/mujoco_stage/examples
CMD ["./demo"]

# docker stop (and Ctrl+C on docker compose up) sends SIGINT, which the examples handle to close cleanly
STOPSIGNAL SIGINT
