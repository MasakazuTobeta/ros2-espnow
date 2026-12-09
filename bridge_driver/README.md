# C++ development driver

The `bridge_driver` ROS package connects the planned Spinel interface to runtime-typed ROS endpoints. It uses generic subscriptions/publishers for topics and dynamically loaded ROS type support and introspection for service requests/responses. Action forwarding uses the generated SendGoal, CancelGoal and GetResult services plus FeedbackMessage and GoalStatus topics. The generated service types and message fields come from the installed interface packages. No application service or action type registry is compiled into the driver. On Iron, the generic C++ library can omit the service lookup symbol. In that case the driver loads the Fast DDS C++ service handle for the static Fast DDS RMW, or the C++ introspection handle for introspection-based middleware.

Start UDP-NOW with `protocol: spinel`, then pass its PTY and the bridge YAML:

```bash
ros2 run bridge_driver driver --ros-args \
  -p port:=/dev/pts/3 -p config_file:=/path/to/bridge.yaml
```

For example, a receiving application that calls a remote server can use:

```yaml
topics:
  - name: /state
    type: std_msgs/msg/String
    directions: [rx]
services:
  - name: /sum
    type: example_interfaces/srv/AddTwoInts
    role: client
actions:
  - name: /fib
    type: example_interfaces/action/Fibonacci
    role: client
```

The opposite host uses `tx` and `role: server`. Install the same interface definitions and generated type support on both hosts. Names must be fully qualified. Topic QoS supports depth, reliability, durability and history. Service QoS uses the same fields. Action service QoS uses `qos`, while Feedback uses `feedback_qos`.

The driver derives scope and radio channel from the effective ROS domain, configures advertisements when the local graph changes, learns routes from advertisements and expires routes with a monotonic clock. It exposes remote services after discovery. Calls use independent session/sequence request IDs and finite deadlines. Action goals stay associated with their original MAC. Single-goal cancellation is supported, bulk cancellation is rejected, and confirmed terminal GetResult responses are cached for a bounded period. Generic Topic subscriptions filter the driver's own publishers using publisher GIDs before forwarding.

Parameters are `port`, `config_file`, `protocol_namespace`, `discovery_timeout_sec`, `response_timeout_sec`, `result_retention_sec` and `goal_recovery_sec`. Defaults for the four durations are 5, 10, 60 and 10 seconds respectively. These are development defaults. USB failures clear pending exchanges and unfinished goals. Reconnection attempts reuse the configured serial path and reinstall the current configuration. A persistent PTY symlink or stable hardware path is required if the OS renumbers the device.

Confirmed Action results remain available through the local proxy while USB is disconnected. The first confirmed result starts the retention timer. Discovery routes become usable after the radio confirms peer insertion. Once presence expires, the driver removes the peer after outstanding exchanges and active goal bindings release it. A new serial session clears stale radio registrations before rediscovery.

The driver cancels queued requests when their exchange expires. Once a serial write has started, delivery is uncertain and the driver finishes the frame. A server-side driver rejects a duplicate SendGoal UUID and preserves the first requester’s MAC. Removing a goal also updates the retained ROS Status array. Scripted PTY tests cover expiry during USB backpressure, duplicate requests from a second peer and Status after result retention.

## Isolated integration test

Build a test image and run two containers on a private Docker internal network:

```bash
docker build --build-arg ROS_DISTRO=jazzy \
  -f bridge_driver/test/Dockerfile -t udp-now-proxy:jazzy .
bash bridge_driver/test/run-isolated.sh udp-now-proxy:jazzy
```

Substitute any distribution in the [PR test matrix](../TEST.md#required-checks). Each container has its own localhost-only ROS graph and an independent UDP-NOW and C++ driver process. The client exercises remote Topic reception, a Service round trip, bidirectional Topic reflection suppression, Action Feedback, successful Result, cancellation, bulk-cancel rejection, duplicate Goal UUID rejection and cached Result retrieval. The ROS interfaces used in the test are never included or linked into the driver. A native-UDP cross-host run on Jazzy also passed between an x86_64 PC and a Jetson AGX Orin (aarch64), with client and server roles reversed in a second run. Both hosts used localhost-only ROS discovery. The cross-host run covered the same Topic, Service and Action assertions.

## Remaining work

This is a development implementation pending ESP32 cross-testing. The configuration management services (`get_config` and `edit_config`), full USB session synchronization and paged configuration transfer are pending. The shared network core still needs its ESP-IDF adapter. Its priority scheduler is covered by a deterministic unit test. Radio channel isolation and RF behavior are outside the current UDP transport model.

The isolated suite also disconnects the client PTY, checks the cached result and waits for proxy withdrawal. A scripted PTY exercises the 20-peer limit, insertion refusal, expiry and replacement. Competing servers, restart recovery and sustained overload still need ROS integration coverage before release. The four duration defaults are provisional. Cross-testing with a Spinel-capable ESP32 remains pending.
