#!/bin/bash
set -eo pipefail
image="${1:-udp-now-proxy:jazzy}"
prefix="udp-proxy-$$"
network="$prefix-network"
left="$prefix-left"
right="$prefix-right"
cleanup() {
    docker logs "$left" 2>/dev/null || true
    docker logs "$right" 2>/dev/null || true
    docker rm -f "$left" "$right" >/dev/null 2>&1 || true
    docker network rm "$network" >/dev/null 2>&1 || true
}
trap cleanup EXIT
docker network create --internal "$network" >/dev/null
docker run -d --name "$left" --network "$network" "$image" sleep infinity >/dev/null
docker run -d --name "$right" --network "$network" "$image" sleep infinity >/dev/null
# docker exec does not run the image entrypoint. Apply the same discovery
# settings to every ROS process, including the detached server.
ros=(bash /src/tests/ros-entrypoint.sh bash -c 'source /tmp/ws/install/setup.bash && exec "$@"' bash)
suite=/src/bridge_driver/test
docker exec "$left" "${ros[@]}" ctest --test-dir /tmp/ws/build/bridge_driver --output-on-failure
docker exec "$left" "${ros[@]}" python3 "$suite/peer_churn.py"
docker exec "$left" "${ros[@]}" python3 -m pytest -q "$suite"
left_ip=$(docker inspect --format '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$left")
right_ip=$(docker inspect --format '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$right")
docker exec -d "$right" "${ros[@]}" bash -c 'exec python3 "$@" > /tmp/server.log 2>&1' bash "$suite/host.py" 2 0.0.0.0 "$left_ip"
if ! docker exec "$left" "${ros[@]}" python3 "$suite/host.py" 1 0.0.0.0 "$right_ip"; then
    docker exec "$right" cat /tmp/server.log
    exit 1
fi
