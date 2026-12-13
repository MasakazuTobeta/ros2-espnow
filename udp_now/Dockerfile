ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    libyaml-cpp-dev libcjson-dev python3-serial python3-pytest \
    && rm -rf /var/lib/apt/lists/*
