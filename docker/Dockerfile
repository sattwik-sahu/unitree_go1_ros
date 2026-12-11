ARG ROS_DISTRO=jazzy

FROM ros:${ROS_DISTRO}-ros-base AS base
# Declare the ROS_DISTRO variable in this scope
ARG ROS_DISTRO
# Unitree SDK installation directory var
ARG UNITREE_SDK_DIR=/opt/unitree_legged_sdk
ENV UNITREE_SDK_DIR=${UNITREE_SDK_DIR}
# Copy the Unitree Legged SDK into the image
COPY utils/unitree_legged_sdk/include ${UNITREE_SDK_DIR}/include
COPY utils/unitree_legged_sdk/lib/cpp ${UNITREE_SDK_DIR}/lib/cpp
# Alternative ROS middlewares (default stays Fast DDS). Pick one at runtime
# with RMW_IMPLEMENTATION=rmw_cyclonedds_cpp | rmw_zenoh_cpp (see .env.example)
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
        ros-${ROS_DISTRO}-rmw-zenoh-cpp \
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
        ros-${ROS_DISTRO}-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*
RUN echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu \
    && chown ubuntu:ubuntu /ros2_ws
USER ubuntu
RUN rosdep update \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc \
    && echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> ~/.bashrc

# ----------------- Deployment stage --------------------
# Helper stage --> Build the packages by copying only the package.xml files
FROM base AS pkg-manifests
COPY src /tmp/src
RUN find /tmp/src -type f ! -name package.xml -delete

# The actual deployment stage
FROM base AS deploy
ARG ROS_DISTRO
# Get the package manifests from the helper stage
COPY --from=pkg-manifests /tmp/src ./src
# Install ROS2 dependencies
RUN apt-get update && rosdep update \
    && rosdep install --from-paths src --ignore-src -y \
    && rm -rf /var/lib/apt/lists/*
# Build the ROS2 packages
COPY src ./src
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log
# Add sourcing the workspace to the bashrc
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc \
    && echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> /root/.bashrc
