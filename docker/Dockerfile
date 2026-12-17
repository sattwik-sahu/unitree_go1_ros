ARG ROS_DISTRO=jazzy

FROM ros:${ROS_DISTRO}-ros-base AS base
# Declare the ROS_DISTRO variable in this scope
ARG ROS_DISTRO
# Unitree SDK installation directory var
ARG UNITREE_SDK_DIR=/opt/unitree_legged_sdk
ENV UNITREE_SDK_DIR=${UNITREE_SDK_DIR}
# rosdep keys only the Isaac ROS apt repo provides
ENV ISAAC_ROSDEP_KEYS="isaac_ros_deploy_ros2_control isaac_ros_deploy_bringup isaac_ros_deploy_converters isaac_ros_deploy_interfaces isaac_ros_triton"
# Copy the Unitree Legged SDK into the image
COPY utils/unitree_legged_sdk/include ${UNITREE_SDK_DIR}/include
COPY utils/unitree_legged_sdk/lib/cpp ${UNITREE_SDK_DIR}/lib/cpp
# Alternative ROS middlewares (default stays Fast DDS). Pick one at runtime
# with RMW_IMPLEMENTATION=rmw_cyclonedds_cpp | rmw_zenoh_cpp (see .env.example)
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
        ros-${ROS_DISTRO}-rmw-zenoh-cpp \
        ros-${ROS_DISTRO}-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*
# Set workspace dir
WORKDIR /ros2_ws
# Set entrypoint and default command
COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

# ----------------- Development stage --------------------
FROM base AS dev
ARG ROS_DISTRO
RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo git gdb clangd \
    && rm -rf /var/lib/apt/lists/*
RUN echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu \
    && chown ubuntu:ubuntu /ros2_ws
USER ubuntu
RUN rosdep update \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc \
    && echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> ~/.bashrc

# ----------------- Deployment stages --------------------
# Package manifests only, so dependency layers survive source edits
FROM alpine:3 AS pkg-manifests
COPY src /tmp/src
RUN find /tmp/src -type f ! -name package.xml -delete

# Build (and, for CI, test) the workspace with the full toolchain
FROM base AS build
ARG ROS_DISTRO
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
COPY --from=pkg-manifests /tmp/src ./src
# Isaac ROS Deploy exists for Lyrical only (see the "isaac" target below);
# go1_isaac_deploy still builds here, it just can't run.
RUN apt-get update && rosdep update \
    && rosdep install --from-paths src --ignore-src -y --skip-keys "${ISAAC_ROSDEP_KEYS}" \
    && rosdep keys --from-paths src --ignore-src --dependency-types exec \
        | grep -v -x -F -f <(tr ' ' '\n' <<< "${ISAAC_ROSDEP_KEYS}") \
        | xargs rosdep resolve 2>/dev/null | grep -v '^#' | tr ' ' '\n' | sort -u > /runtime-packages.txt \
    && rm -rf /var/lib/apt/lists/*
COPY src ./src
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# CI: docker build --target test .   (runs every package's tests)
FROM build AS test
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon test --event-handlers console_direct+ \
    && colcon test-result --verbose

# The robot image: ros-core, the run-time dependencies and the built workspace.
# No compiler, no build files (the Unitree SDK is linked statically).
FROM ros:${ROS_DISTRO}-ros-core AS deploy
ARG ROS_DISTRO
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
COPY --from=build /runtime-packages.txt /tmp/
RUN apt-get update && xargs -a /tmp/runtime-packages.txt apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
        ros-${ROS_DISTRO}-rmw-zenoh-cpp \
        ros-${ROS_DISTRO}-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/* /tmp/runtime-packages.txt
WORKDIR /ros2_ws
COPY --from=build /ros2_ws/install ./install
COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc \
    && echo "source /ros2_ws/install/setup.bash" >> /root/.bashrc
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

# ================= Isaac ROS Deploy (policies from Isaac Lab / Isaac Sim) =================
# Isaac ROS 5.1 is built for ROS 2 Lyrical on Ubuntu 24.04 with CUDA 13.2. This
# follows NVIDIA's own image (Dockerfile.isaac_ros in the isaac-ros-cli package):
# Lyrical for Noble, Isaac ROS, CUDA, TensorRT and Triton all come from apt.
# Not FROM ros:lyrical-ros-base: every ros:lyrical* image is Ubuntu 26.04
# (resolute), and Isaac ROS 5.1 exists only for 24.04 (noble).
#   docker compose --profile policy build      (~14 GB download, ~28 GB image)
# x86_64 needs an Ampere-or-newer GPU, driver >= 595 and the NVIDIA Container
# Toolkit on the host. Jetson Thor: build with ISAAC_ROS_SUITE=noble-jetpack.
FROM ubuntu:24.04 AS isaac-base
ARG ISAAC_ROS_RELEASE=release-5.1
ARG ISAAC_ROS_SUITE=noble
ARG ROS_APT_SOURCE_VERSION=1.2.0
ARG UNITREE_SDK_DIR=/opt/unitree_legged_sdk
ENV ROS_DISTRO=lyrical \
    UNITREE_SDK_DIR=${UNITREE_SDK_DIR} \
    DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    PATH=/usr/local/nvidia/bin:/usr/local/cuda/bin:/usr/src/tensorrt/bin:${PATH} \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
# Retry downloads and fail on any index that does not download (otherwise a
# dropped index only shows up later as "Unable to locate package"); no docs.
COPY <<EOF /etc/apt/apt.conf.d/80-go1
Acquire::Retries "5";
APT::Update::Error-Mode "any";
APT::Install-Recommends "false";
EOF
COPY <<EOF /etc/dpkg/dpkg.cfg.d/80-go1-nodoc
path-exclude=/usr/share/doc/*
path-exclude=/usr/share/man/*
path-exclude=/usr/share/info/*
EOF
# Apt sources: Isaac ROS, its buildfarm (ROS 2 Lyrical for Noble), CUDA, ROS tools
RUN apt-get update && apt-get install -y ca-certificates curl gnupg python3 python3-venv \
    && key=/usr/share/keyrings/nvidia-isaac-ros.gpg \
    && curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key | gpg --dearmor -o "$key" \
    && echo "deb [signed-by=$key] https://isaac.download.nvidia.com/isaac-ros/${ISAAC_ROS_RELEASE} ${ISAAC_ROS_SUITE} main" \
        > /etc/apt/sources.list.d/nvidia-isaac-ros.list \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=$key] https://isaac.download.nvidia.com/isaac-ros/ubuntu/main noble main" \
        > /etc/apt/sources.list.d/nvidia-isaac-ros-buildfarm.list \
    && cuda_arch=$([ "$(dpkg --print-architecture)" = amd64 ] && echo x86_64 || echo sbsa) \
    && curl -fsSL -o /tmp/cuda-keyring.deb \
        "https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/${cuda_arch}/cuda-keyring_1.1-1_all.deb" \
    && curl -fsSL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb" \
    && dpkg -i /tmp/cuda-keyring.deb /tmp/ros2-apt-source.deb \
    && rm -rf /tmp/*.deb /var/lib/apt/lists/*
# isaac-ros-cli first: it pins CUDA 13.2 / TensorRT 10 in apt, and its
# pip-shim packages (torch, onnx) refuse to install until the environment is set.
RUN apt-get update && apt-get install -y isaac-ros-cli \
    && echo "ISAAC_ROS_ENVIRONMENT=docker-activated" > /etc/isaac-ros-cli/environment.conf \
    && rm -rf /var/lib/apt/lists/*
# The Isaac ROS stack (TensorRT, Triton, torch, ROS 2, Isaac ROS Deploy) plus
# rmw_fastrtps, which Lyrical's ros-base leaves out.
RUN apt-get update && apt-get install -y \
        tensorrt \
        triton-server \
        python3-torch-pip-shim \
        build-essential \
        python3-colcon-common-extensions \
        python3-rosdep \
        ros-lyrical-ros-base \
        ros-lyrical-rmw-fastrtps-cpp \
        ros-lyrical-rmw-cyclonedds-cpp \
        ros-lyrical-rmw-zenoh-cpp \
        ros-lyrical-foxglove-bridge \
        ros-lyrical-isaac-ros-deploy-ros2-control \
        ros-lyrical-isaac-ros-deploy-bringup \
        ros-lyrical-isaac-ros-deploy-converters \
        ros-lyrical-isaac-ros-triton \
    && rm -rf /var/lib/apt/lists/*
# rosdep: NVIDIA's rules (shipped with isaac-ros-cli) map ROS keys to their packages
RUN rosdep init \
    && echo "yaml file:///etc/isaac-ros-cli/docker/rosdep/extra_rosdeps.yaml" \
        > /etc/ros/rosdep/sources.list.d/00-nvidia-isaac.list
COPY utils/unitree_legged_sdk/include ${UNITREE_SDK_DIR}/include
COPY utils/unitree_legged_sdk/lib/cpp ${UNITREE_SDK_DIR}/lib/cpp
WORKDIR /ros2_ws
COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

FROM isaac-base AS isaac-build
COPY --from=pkg-manifests /tmp/src ./src
RUN apt-get update && rosdep update --rosdistro lyrical \
    && rosdep install --from-paths src --ignore-src -y --rosdistro lyrical \
    && rm -rf /var/lib/apt/lists/*
COPY src ./src
RUN . /opt/ros/lyrical/setup.sh \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log
RUN echo "source /opt/ros/lyrical/setup.bash" >> /root/.bashrc \
    && echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> /root/.bashrc
# Isaac ROS pulls in the whole CUDA toolkit and TensorRT SDK. A deployed policy
# needs only their runtime libraries: drop static libraries, the Windows engine
# builders, profilers and Java (~12 GB). --force-depends: the meta packages that
# require them stay installed, so apt-get install needs --fix-broken from here on.
RUN dpkg --purge --force-depends \
        $(dpkg-query -W -f='${Package}\n' | grep -E \
          '^(libnvinfer-(lean-|dispatch-|plugin-|vc-plugin-)?dev|libnvonnxparsers-dev|python3-libnvinfer-dev|libnvinfer-win-builder-resource10|(cuda-)?nsight.*|cuda-visual-tools-.*|lib(cublas|cufft|curand|cusolver|cusparse|npp|nvjpeg|nvjitlink)-dev-.*|libnvshmem3-dev-.*|cuda-(cupti|libraries|sandbox)-dev-.*|.*jre.*|java-common|ca-certificates-java)$') \
    && find / -xdev -name '*_static*.a' -path '*cuda*' -delete \
    && find /usr/lib/x86_64-linux-gnu /usr/lib/aarch64-linux-gnu -maxdepth 1 -name 'libnv*_static.a' -delete 2>/dev/null; \
    rm -rf /var/cache/* /tmp/* /root/.cache

# One flat layer: what the purge removed is gone from the image too.
FROM scratch AS isaac
COPY --from=isaac-build / /
ENV ROS_DISTRO=lyrical \
    UNITREE_SDK_DIR=/opt/unitree_legged_sdk \
    LANG=C.UTF-8 \
    PATH=/usr/local/nvidia/bin:/usr/local/cuda/bin:/usr/src/tensorrt/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility
WORKDIR /ros2_ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

# ================= Simulated Go1 (Isaac Sim) =================
# A Go1 in Isaac Sim that answers on the robot's UDP ports, so the stages
# above drive it unchanged (GO1_ROBOT_IP=127.0.0.1). See docs/simulation.md.
#   docker compose --profile sim build      (~11 GB download, Isaac Sim image)

# The URDF comes from the same xacro the driver uses: one robot description.
FROM deploy AS sim-urdf
RUN . install/setup.sh \
    && xacro install/go1_description/share/go1_description/xacro/robot.xacro -o /go1.urdf

FROM nvcr.io/nvidia/isaac-sim:6.2.0 AS sim
USER root
# ffmpeg encodes `go1_sim render` videos
RUN apt-get update && apt-get install -y --no-install-recommends ffmpeg \
    && rm -rf /var/lib/apt/lists/*
USER isaac-sim
# One folder for every cache (Kit's shaders in kit/cache, CUDA and Warp kernels, the
# converted robot USD), so a single volume keeps them and later starts skip the warm-up
ENV ACCEPT_EULA=Y \
    PRIVACY_CONSENT=Y \
    CUDA_CACHE_PATH=/isaac-sim/.cache/nv/ComputeCache \
    PYTHONPATH=/opt/go1_sim \
    GO1_SIM_URDF=/opt/go1_sim/go1.urdf \
    GO1_SIM_DESCRIPTION=/opt/go1_sim/go1_description
RUN mkdir -p /isaac-sim/.cache/nv /isaac-sim/.cache/kit \
    && ln -s /isaac-sim/.cache/kit /isaac-sim/kit/cache
COPY --from=sim-urdf /go1.urdf /opt/go1_sim/go1.urdf
COPY src/go1_description/meshes /opt/go1_sim/go1_description/meshes
COPY sim/go1_sim /opt/go1_sim/go1_sim
COPY --chmod=755 sim/entrypoint.sh /opt/go1_sim/entrypoint.sh
ENTRYPOINT ["/opt/go1_sim/entrypoint.sh"]
CMD ["run"]
