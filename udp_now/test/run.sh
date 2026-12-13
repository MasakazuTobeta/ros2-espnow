#!/bin/bash
set -eo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
cmake -S /src/udp_now -B /tmp/udp-build
cmake --build /tmp/udp-build
ctest --test-dir /tmp/udp-build --output-on-failure
export UDP_NOW_BINARY=/tmp/udp-build/udp-now
python3 -m pytest -q -o cache_dir=/tmp/pytest-cache /src/udp_now/test
