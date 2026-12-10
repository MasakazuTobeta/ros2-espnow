#!/bin/bash
set -e
unset ROS_STATIC_PEERS
if [ "$ROS_DISTRO" = humble ]; then
    export ROS_LOCALHOST_ONLY=1
    unset ROS_AUTOMATIC_DISCOVERY_RANGE
else
    unset ROS_LOCALHOST_ONLY
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
fi
exec /ros_entrypoint.sh "$@"
