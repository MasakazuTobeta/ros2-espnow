# C++ driver reference

The `bridge_driver` ROS package connects the Spinel interface to runtime-typed ROS endpoints. It uses generic subscriptions/publishers for topics and dynamically loaded ROS type support and introspection for service requests/responses. Action forwarding uses the generated SendGoal, CancelGoal and GetResult services plus FeedbackMessage and GoalStatus topics. The generated service types and message fields come from the installed interface packages. No application service or action type registry is compiled into the driver. On Iron, the generic C++ library can omit the service lookup symbol. In that case the driver loads the Fast DDS C++ service handle for the static Fast DDS RMW, or the C++ introspection handle for introspection-based middleware.

## Bridge configuration

Pass the serial path and YAML file as shown in the [driver quick start](../bridge_driver/README.md#start).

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

The opposite host uses `tx` and `role: server`. Install the same interface definitions and generated type support on both hosts. Names may be relative or absolute. Relative names resolve under the driver
namespace on the local ROS graph. Radio name hashes use the YAML spelling,
so matching relative names on separate hosts/namespaces share a wire identity.
An absolute name and a relative name have different radio identities. Topic QoS supports depth, reliability, durability and history. Service QoS uses the same fields. Action service QoS uses `qos`, while Feedback uses `feedback_qos`.

The driver derives scope and radio channel from the effective ROS domain, configures advertisements when the local graph changes, learns routes from advertisements and expires routes with a monotonic clock. It exposes remote services after discovery. Calls use independent session/sequence request IDs and finite deadlines. Action goals stay associated with their original MAC. Single-goal cancellation is supported, bulk cancellation is rejected, and confirmed terminal GetResult responses are cached for a bounded period. Generic Topic subscriptions filter the driver's own publishers using publisher GIDs before forwarding.

## Timing and reconnection

| Parameter | Default | Purpose |
| --- | --- | --- |
| `discovery_timeout_sec` | 5 s | Expire advertised peers and routes. |
| `response_timeout_sec` | 10 s | Bound a pending exchange. |
| `result_retention_sec` | 60 s | Retain a confirmed Action result. |
| `goal_recovery_sec` | 10 s | Allow time for a goal's peer to return. |

USB receive readiness and partial-write readiness wake the SingleThreadedExecutor
through a Waitable. Topic callbacks attempt nonblocking writes immediately.
The observer thread handles readiness only. The executor owns all protocol state.
Timeout/reconnection checks use `maintenance_interval_us` (default 1000, or 1 ms).
Set a positive integer at startup or with `ros2 param set`. Committed changes
reset the timer. ROS graph/RPC maintenance runs at most once per 10 ms.
The 256-command send queue emits WARN at 80% occupancy, rearms at 50%,
and drops new submissions with ERROR when full. Repeated discard, capacity,
radio-submission and timeout errors use a five-second steady-clock throttle
per log site, independently of ROS simulation time.

```bash
ros2 param set /espnow_driver maintenance_interval_us 1000
```

The `protocol_namespace` parameter defaults to `ros2-espnow` and contributes to the radio scope.

USB failures clear pending exchanges and unfinished goals. Reconnection attempts reuse the configured serial path and reinstall the current configuration. A persistent PTY symlink or stable hardware path is required if the OS renumbers the device.

Confirmed Action results remain available through the local proxy while USB is disconnected. The first confirmed result starts the retention timer. Discovery routes become usable after the radio confirms peer insertion. Once presence expires, the driver removes the peer after outstanding exchanges and active goal bindings release it. A new serial session clears stale radio registrations before rediscovery.

The driver cancels queued requests when their exchange expires. Once a serial write has started, delivery is uncertain and the driver finishes the frame. A server-side driver rejects a duplicate SendGoal UUID and preserves the first requester’s MAC. Removing a goal also updates the retained ROS Status array. Scripted PTY tests cover expiry during USB backpressure, duplicate requests from a second peer and Status after result retention.

A valid scoped Service/Action request can arrive before the sender's advertisement
or peer-insertion acknowledgement. The driver holds up to 50 such requests for
the response timeout, registers the actual source MAC, and dispatches only after
registration succeeds. USB disconnect clears this queue. Expired/overflowed
requests are logged and discarded. This avoids losing the first request during
asymmetric discovery.

## Isolated integration test

Build a test image and run two containers on a private Docker internal network:

```bash
docker build --build-arg ROS_DISTRO=jazzy \
  -f bridge_driver/test/Dockerfile -t udp-now-proxy:jazzy .
bash bridge_driver/test/run-isolated.sh udp-now-proxy:jazzy
```

Substitute any distribution in the [PR test matrix](../TEST.md#required-checks). Each container has its own localhost-only ROS graph and an independent UDP-NOW and C++ driver process. The client exercises remote Topic reception, a Service round trip, bidirectional Topic reflection suppression, Action Feedback, successful Result, cancellation, bulk-cancel rejection, duplicate Goal UUID rejection and cached Result retrieval. The ROS interfaces used in the test are never included or linked into the driver. A native-UDP cross-host run on Jazzy also passed between an x86_64 PC and a Jetson AGX Orin (aarch64), with client and server roles reversed in a second run. Both hosts used localhost-only ROS discovery. The cross-host run covered the same Topic, Service and Action assertions.

## Remaining work

Basic operation has been hardware-validated with up to four XIAO ESP32-C6 boards; see [TEST.md](../TEST.md#hardware-validation). The configuration management services (`get_config` and `edit_config`), full USB session synchronization and paged configuration transfer are pending. The shared network core has an opt-in native ESP-NOW adapter. Its priority scheduler is covered by a deterministic unit test. Radio channel isolation and RF behavior are outside the current UDP transport model.

The isolated suite also disconnects the client PTY, checks the cached result and waits for proxy withdrawal. A scripted PTY exercises the 20-peer limit, insertion refusal, expiry and replacement. Competing servers, restart recovery and sustained overload still need ROS integration coverage before release. The four duration defaults are provisional. Broader RF and multi-peer stress validation remains pending.

## USB mode and connection services

`~/set_bootloader` uses `std_srvs/srv/SetBool`. Set `data: true` to enter ROM
BOOT mode and `data: false` to restart the application. The service releases
the serial link and invokes esptool directly as a child process with fixed
arguments, without a shell. `esptool_path` defaults to `esptool.py`. Install
esptool 4.x in the driver's runtime environment or set its executable path.
The driver remains in C++. esptool supplies the USB reset sequence and ROM
synchronization already validated on XIAO ESP32-C6. The reset sequence targets native Espressif USB Serial/JTAG. XIAO ESP32-C6
is hardware-validated. Other transports require separate validation and can
return tool errors. Both transitions explicitly use `--before usb_reset`;
BOOT uses `--after no_reset`, execution uses `--after hard_reset`.

Service responses are deferred so the ROS executor continues running. A
second switch request fails while an operation is pending. Switching cancels
pending radio exchanges and unfinished goals using the normal USB disconnect
path. In BOOT mode, normal serial traffic and automatic reconnection are paused.
Returning to execution reopens the configured path, verifies Spinel identity,
and reinstalls peers/configuration. Success requires the initial configuration
acknowledgement. `mode_switch_timeout_sec` bounds the entire operation (default
10 seconds). Failures return `success: false` and preserve a diagnostic.
The configured serial path should be a stable by-id link. Manual BOOT-button
recovery can still require a physical power cycle as documented by the firmware.

`~/get_connection_state` uses standard `std_srvs/srv/Trigger`. Its `success`
reports whether the query completed, including when the device is disconnected.
Its `message` is JSON containing `port_available`, `connected`, `switching`,
`mode`, `bootloader`, `port`, `mac`, `profile_version`, `radio_payload_limit`,
`peer_limit`, `info_cached` and `last_error`. `connected` means a valid Spinel
identity and completed initial configuration. Mode is `running`, `bootloader`, `switching`, `disconnected` or
`unknown`. BOOT state records a verified esptool operation. The `bootloader`
value is `true` for confirmed ROM mode, `false` for a connected application and `null` when unconfirmed. Port presence alone cannot detect an
external BOOT/RESET operation. Transport errors invalidate the running state.
MAC and protocol/limit information come from the last valid Spinel identity.
`info_cached` marks information retained while disconnected or in BOOT mode.
Before the first identity, MAC is empty and firmware-derived numeric fields are zero. The
status query reads local state without resetting the device.

Validate native USB switching on real hardware. Hardware-free tests cover
state reporting, missing devices, concurrent requests, tool failures/timeouts
and configuration replay through a scripted PTY/tool executable. After a failed
switch, forwarding remains paused with mode `unknown`. Request
execution again after fixing the tool/device error.

Example service calls (with localhost-only ROS discovery enabled):

```bash
ros2 service call /espnow_driver/get_connection_state std_srvs/srv/Trigger '{}'
ros2 service call /espnow_driver/set_bootloader std_srvs/srv/SetBool '{data: true}'
ros2 service call /espnow_driver/set_bootloader std_srvs/srv/SetBool '{data: false}'
```

Host queue diagnostics are also included as `tx_queue_depth`,
`tx_queue_capacity`, `tx_inflight` and `tx_topic_messages`. Queue depth excludes
the active USB transaction. The message counter counts Topic callbacks received
from ROS since driver startup. These fields are read from host memory. `disconnect_count` monotonically counts
transport failures during this driver process, including failures that recovered
between state queries. A recovered connection can report `connected: true` and
an empty `last_error` while retaining a nonzero count. Error logs include the
underlying transport failure.

The node also starts when the configured device is absent, so its status service
remains available during reconnection. A Jazzy hardware test on XIAO ESP32-C6 completed two service-driven BOOT/run
round trips with esptool 4.7.0, checking status, MAC and configuration replay.
The radio-disabled firmware was used, with Docker networking disabled.

Example status JSON while the application is connected:

```json
{"port":"/dev/ttyACM3","port_available":true,"connected":true,"disconnect_count":0,"switching":false,"mode":"running","bootloader":false,"mac":"02:00:00:00:00:01","info_cached":false,"profile_version":1,"radio_payload_limit":1470,"peer_limit":20,"last_error":""}
```
