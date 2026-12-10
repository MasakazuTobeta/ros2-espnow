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
docker exec "$left" /bin/bash /src/bridge_driver/test/entrypoint.sh bash -c 'source /tmp/ws/install/setup.bash && python3 /src/bridge_driver/test/peer_churn.py'
docker exec "$left" /bin/bash /src/bridge_driver/test/entrypoint.sh bash -c 'source /tmp/ws/install/setup.bash && python3 -m pytest -q /src/bridge_driver/test/test_review_reproductions.py /src/bridge_driver/test/test_usb_services.py /src/bridge_driver/test/test_relative_names.py /src/bridge_driver/test/test_latency_tools.py'
left_ip=$(docker inspect --format '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$left")
right_ip=$(docker inspect --format '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$right")
docker exec -d "$right" /bin/bash /src/bridge_driver/test/entrypoint.sh bash -c "source /tmp/ws/install/setup.bash && python3 /src/bridge_driver/test/host.py 2 0.0.0.0 '$left_ip' > /tmp/server.log 2>&1"
if ! docker exec "$left" /bin/bash /src/bridge_driver/test/entrypoint.sh bash -c "source /tmp/ws/install/setup.bash && python3 /src/bridge_driver/test/host.py 1 0.0.0.0 '$right_ip'"; then
    docker exec "$right" cat /tmp/server.log
    exit 1
fi
