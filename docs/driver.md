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
An absolute name and a relative name have different radio identities. Topic QoS
supports depth, reliability, durability, history and optional `lifespan_ms`.
Specify the lifespan as an integer in milliseconds. Zero selects the default
10 ms retry interval and no lifespan limit. The source driver uses the
DDS source timestamp when available and starts the lifetime at receipt
otherwise. It forwards the remaining lifetime over USB for
[Topic retries](discovery.md#topic-data). Service QoS supports depth,
reliability, durability and history. Action service QoS uses `qos`, while
Feedback uses `feedback_qos`.

The driver derives scope and radio channel from the effective ROS domain and configures local advertisement descriptors. The ESP learns and expires wireless routes, selects destinations and manages radio peers. Linux keeps read-only observations for ROS proxy availability and exchange correlation. The driver exposes proxies after discovery. See the [Service lifecycle](discovery.md#service-request-lifecycle) for request IDs and deadlines and the [Action lifecycle](discovery.md#action-lifecycle) for Goal binding, cancellation and result retention. Generic Topic subscriptions filter the driver's own publishers using publisher GIDs before forwarding.

## Timing and reconnection

| Parameter | Default | Purpose |
| --- | --- | --- |
| `discovery_timeout_sec` | 5 s | Expire advertised peers and routes. |
| `response_timeout_sec` | 10 s | Bound a pending exchange. |
| `result_retention_sec` | 60 s | Retain a confirmed Action result. |
| `goal_recovery_sec` | 10 s | Allow time for a goal's peer to return. |

USB receive readiness and partial-write readiness wake the SingleThreadedExecutor
through a Waitable. A second Waitable dispatches Service and Action RPCs
(SendGoal, CancelGoal and GetResult) when their native RCL handles are ready.
Topic, Feedback and Status arrive through ROS subscription callbacks. The
executor owns protocol state; the USB observer reports readiness.
Timeout/reconnection checks use `maintenance_interval_us` (default 1000, or 1 ms).
Set a positive integer at startup or with `ros2 param set`. Committed changes
reset the timer. Proxy visibility and expiry maintenance run at most once per
10 ms. Local server availability is checked for advertisement configuration
at most once per 250 ms. See the [Action measurements](action-latency.md) for
Goal acceptance, cancellation and result timings.
The 256-command send queue emits WARN at 80% occupancy, rearms at 50%,
and drops new submissions with ERROR when full. Repeated discard, capacity,
radio-submission and timeout errors use a five-second steady-clock throttle
per log site, independently of ROS simulation time.

```bash
ros2 param set /espnow_driver maintenance_interval_us 1000
```

The `protocol_namespace` parameter defaults to `ros2-espnow` and contributes to the radio scope.

## Transport peers

`~/get_transport_peers` returns the active endpoint list as JSON in a
`std_srvs/srv/Trigger` response. Use `~/edit_transport_peers` with a
`rcl_interfaces/srv/SetParametersAtomically` request containing one string
parameter named `add` or `remove`. The driver sends these requests over the
active Spinel session and reports whether the attached transport supports them.

```bash
ros2 service call /espnow_driver/get_transport_peers std_srvs/srv/Trigger '{}'
ros2 service call /espnow_driver/edit_transport_peers \
  rcl_interfaces/srv/SetParametersAtomically \
  "{parameters: [{name: add, value: {type: 4, string_value: '192.168.20.30:47002'}}]}"
```

Use `name: remove` to delete an endpoint. UDP-NOW applies edits in memory
while retaining the PTY and routes to other peers. Its startup YAML supplies
the list on restart. The native ESP32 continues
to learn its radio peers through discovery.

## PHY rate

`phy_rate_kbps` defaults to integer `1000`. Supported values are
`250, 500, 1000, 2000, 5500, 6000, 9000, 11000, 12000, 18000, 24000`.
These are discrete PHY selections, not an arbitrary number between two bounds.
250/500 select Espressif LR; 1000–24000 select the listed 802.11b/g rates.
MCS/HE selections are outside this interface. Higher rates require suitable RF
conditions; the kbps value is not application throughput.

```bash
ros2 param set /espnow_driver phy_rate_kbps 6000
ros2 service call /espnow_driver/set_parameters_atomically \
  rcl_interfaces/srv/SetParametersAtomically \
  '{parameters: [{name: phy_rate_kbps, value: {type: 2, integer_value: 250}}]}'
```

Startup overrides use `-p phy_rate_kbps:=6000`. The standard `set_parameters`,
`set_parameters_atomically` and `get_parameters` services require no custom
interface. Their success means that the desired ROS parameter was accepted;
hardware application is asynchronous. Invalid values and rejected atomic edits
have no radio side effects. Query `~/get_connection_state` for
`requested_phy_rate_kbps`, nullable `applied_phy_rate_kbps`,
`phy_rate_pending` and `phy_rate_error`. The applied value changes only
on ESP acknowledgment. BUSY retries are separated by at least 50 ms with a
five-second admission deadline; serial timeout recovery remains active.
A failed desired value stays visible for diagnosis; change the parameter or reconnect to retry. During a
requested/applied mismatch, new driver data is withheld, not buffered for replay.

The ESP applies one common policy to the broadcast peer and existing/newly
discovered unicast peers. Reconnect replays the desired value before advertising
resumes. Advertisements, data, bridge ACKs and retries all use this rate.
MAC-layer ACK/control-frame rates remain SDK-managed. Updated native firmware
enables normal and LR reception together, with TX still defaulting to 1 Mbps.
LR reception requires the updated firmware at both ends. Different supported TX rates can coexist.
LR selection also changes advertisements. For communication beyond normal-rate
range, configure all participating transmitters for a suitable LR rate.
The earlier experimental `unicast_rate_kbps` name is replaced by `phy_rate_kbps`.
Upgrade the driver and firmware/UDP-NOW together for common rate control. UDP-NOW
checks configuration semantics but cannot validate RF performance. See the
[USB property](usb-protocol.md#properties) and [timing investigation](topic-fanout-timing.md).

Short-range C6 checks on 2026-12-11 received 1024-byte test payloads at LR and
the supported b/g selections through 24 Mbps. Automatic hardware checks cover
LR, 1, 5.5 and 6 Mbps. These checks do not establish a distance guarantee.

USB failures clear pending exchanges and unfinished goals. Reconnection attempts reuse the configured serial path and reinstall the current configuration. A persistent PTY symlink or stable hardware path is required if the OS renumbers the device.

Confirmed Action results remain available through the local proxy while USB is disconnected. The first confirmed result starts the retention timer. The ESP registers a peer before forwarding its discovery or request information to Linux. Once presence expires, the ESP retires unused radio peers and invalidates their handles. A new serial session clears stale radio registrations before rediscovery.

The driver cancels queued requests when their exchange expires. Once a serial write has started, delivery is uncertain and the driver finishes the frame. A server-side driver rejects a duplicate SendGoal UUID and preserves the first requester’s MAC. Removing a goal also updates the retained ROS Status array. Scripted PTY tests cover expiry during USB backpressure, duplicate requests from a second peer and Status after result retention.

A valid scoped Service/Action request can arrive before the sender's advertisement.
The ESP registers its actual source before ACK and USB forwarding, and supplies
an issued handle for the driver's response. Linux does not register the MAC or
wait for a later advertisement. USB disconnect invalidates the old context.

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

The isolated suite also disconnects the client PTY, checks the cached result and waits for proxy withdrawal. Core tests exercise peer capacity, insertion refusal, expiry, replacement and unique-server selection. Scripted PTYs verify read-only ROS availability, no driver peer edits and an ESP selection that differs from stale Linux observations. Broader competing-server, restart and sustained-overload ROS hardware coverage remains pending. The four duration defaults are provisional.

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
