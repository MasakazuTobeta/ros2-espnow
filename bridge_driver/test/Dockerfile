ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    libyaml-cpp-dev libcjson-dev nlohmann-json3-dev python3-serial python3-pytest python3-matplotlib \
    ros-${ROS_DISTRO}-example-interfaces \
    && rm -rf /var/lib/apt/lists/*
COPY esp_now/common /src/esp_now/common
COPY udp_now /src/udp_now
COPY bridge_driver /src/bridge_driver
RUN cmake -S /src/udp_now -B /tmp/udp-build && cmake --build /tmp/udp-build
RUN /bin/bash -c 'source /opt/ros/${ROS_DISTRO}/setup.bash && mkdir -p /tmp/ws && cd /tmp/ws && colcon build --base-paths /src/bridge_driver'
COPY tests/ros-entrypoint.sh /src/tests/ros-entrypoint.sh
ENTRYPOINT ["/bin/bash", "/src/tests/ros-entrypoint.sh"]
