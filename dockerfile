# Get base image from osrf/ros
FROM osrf/ros:jazzy-desktop-full

ARG ROS_DISTRO=jazzy
ARG MICRO_ROS_BRANCH=${ROS_DISTRO}
ARG PARALLEL_JOBS=2

ENV ROS_DISTRO=${ROS_DISTRO}
ENV MICROROS_WS=/ros

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Install dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon* \
    python3-colcon-common-extensions \
    python3-vcstool\
    build-essential \
    iputils-ping \
    iproute2 \
    net-tools \
    dnsutils \
    curl \
    git \
    ca-certificates \
    cmake \
    python3-pip \
    python3-rosdep \
    clang-tidy \
    flex \
    bison \
    libncurses-dev \
    libcurl4-openssl-dev\
    usbutils \
    ros-jazzy-joy \
    joystick \
    && rm -rf /var/lib/apt/lists/*

# Set up the micro-ROS agent workspace and build the agent into the image.
WORKDIR ${MICROROS_WS}
RUN mkdir -p src \
    && git clone --depth 1 --branch "${MICRO_ROS_BRANCH}" https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup \
    && source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -y \
    && colcon build --packages-select micro_ros_setup --parallel-workers "${PARALLEL_JOBS}" --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && source install/local_setup.bash \
    && ros2 run micro_ros_setup create_agent_ws.sh \
    && rosdep install --from-paths src --ignore-src -y \
    && ros2 run micro_ros_setup build_agent.sh

# Copy and build the rover control package into the same install space.
COPY src/ ${MICROROS_WS}/src/
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && rosdep install --from-paths src --ignore-src -y \
    && colcon build --packages-select rover_control --parallel-workers "${PARALLEL_JOBS}" --cmake-args -DCMAKE_BUILD_TYPE=Release

# Copy entrypoint script
COPY entrypoint.sh /ros/entrypoint.sh
RUN chmod +x /ros/entrypoint.sh

# Expose micro-ROS agent port
EXPOSE 8888/udp

# Set entrypoint
ENTRYPOINT ["/ros/entrypoint.sh"]