#!/bin/bash
set -eo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
cmake -S /src/udp_now -B /tmp/udp-build
cmake --build /tmp/udp-build
ctest --test-dir /tmp/udp-build --output-on-failure
mkdir -p /tmp/ws
cd /tmp/ws
colcon build --base-paths /src/common_interface /src/communication --packages-up-to communication
source install/setup.bash
ctest --test-dir /tmp/ws/build/common_interface --output-on-failure
cd /src/communication
export UDP_NOW_BINARY=/tmp/udp-build/udp-now
python3 -m pytest -q -o cache_dir=/tmp/pytest-cache \
    /src/udp_now/test/test_integration.py \
    /src/udp_now/test/test_spinel.py \
    /src/communication/test
