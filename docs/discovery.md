# Bridge discovery draft

Status: requirements and provisional wire format, pending implementation.

## Behavior

ROS graph discovery stays local to each Linux driver through standard ROS 2 discovery. The driver reads bridge topics from YAML. Each entry specifies a topic name, ROS message type, and direction. Here, `tx` means subscribing locally and transmitting wirelessly, and `rx` means receiving wirelessly and publishing locally.

At startup and when the advertised set changes, the Linux driver installs the scope tag and local subscription and server descriptors on the ESP32. Once configured, the ESP32 uses its own 1 Hz timer and round-robin cursor to build and broadcast one advertisement per tick. An enabled, empty descriptor list produces an empty host announcement. This signals the radio's presence and last configured capabilities. Linux process and server health require separate observation.

The driver owns discovery state and per-topic destination sets. The ESP32 exposes its radio MAC, forwards received frames with their actual source MAC, and applies the driver's peer add/remove commands. Topic names are fully qualified and message types use canonical names such as `std_msgs/msg/String`. The wire description carries a 32-bit topic-name hash and a 32-bit type hash. A local `tx` entry matches a remote `rx` entry by both hashes. The driver registers the matching peer's MAC for unicast and sends to every matching destination. Peer registration failures must be reported.

## Linux driver proxies and QoS

At startup the C++ driver creates ROS endpoints from YAML. Each entry identifies the interface by its fully qualified name, canonical ROS type and local application role.

| Local application role | Endpoint created by the driver |
| --- | --- |
| Topic publisher (`tx`) | Subscription that forwards local samples to the radio |
| Topic subscriber (`rx`) | Publisher that delivers incoming samples locally |
| Service or Action client | Proxy server that forwards requests to the selected remote server |
| Service or Action server | Client that calls the local application server for incoming requests |

Install matching ROS interface definitions and their generated type support on both Linux hosts. Users can then add custom message, service and action types through YAML without rebuilding the driver, writing a bridge plugin or updating the firmware. Use generic `rclcpp` publishers and subscriptions for topics. For Humble-compatible Service and Action proxies, load type support by name at runtime, use ROS introspection to initialize and release message storage, and create endpoints through `rcl` and `rcl_action`. The driver shares request correlation and goal lifecycle handling across types.

Apply YAML QoS settings to each local ROS endpoint, using its standard ROS profile when omitted. A reliable local publisher can deliver samples received by the driver to compatible local subscribers. Across ESP-NOW, topics and Action Feedback use best-effort delivery with bounded queues. On overflow, discard the oldest pending sample for that topic or the oldest pending feedback for that goal. Wireless queue depths remain open. Lost feedback has no effect on goal state. SendGoal, CancelGoal and GetResult follow the Action lifecycle below.

## Scope and expiration

Proposed ROS parameters are `protocol_namespace` (string, default `ros2-espnow`) and `discovery_timeout_sec` (positive float, provisional default 5.0 seconds). Resolve the local ROS domain using ROS 2's effective domain setting. Build the scope string as `protocol_namespace + "-" + decimal(ROS_DOMAIN_ID)` with no leading zeros or whitespace. A scope parameter change clears discovery state before advertising the new scope.

The two-byte scope tag is CRC-16/CCITT-FALSE over the UTF-8 scope string. Use this tag to select compatible peers. Collisions between different scope strings are accepted by design. The JSON contains only topic information, and the scope tag is the sole scope-matching field. CRC and scope checks provide corruption detection and filtering. Sender authentication needs a separate design.

Store an expiration time for each (topic-name hash, type hash, sender MAC) entry using a monotonic clock. Each valid advertisement adds or refreshes only the entries it contains. Entries absent from that advertisement retain their existing deadlines. Remove expired entries from topic destinations. Track host liveness separately from valid advertisements, including empty lists. An empty list refreshes host liveness without refreshing topic entries.

A removed subscription expires naturally when its advertisements stop. Keep a unicast peer registered while at least one active matching topic destination uses it, and remove it when the last one expires. After restart, periodic advertisements renew entries and stale subscriptions age out.

A full driver purge disables the local advertisement timer, clears stored descriptors and pending advertisements on the ESP32, and clears learned routes and unicast peers. Keep the broadcast peer for future discovery. Resume advertising only after explicit configuration. Clearing learned peers alone is also available as a separate operation. The proposed USB peer operations are described in the [Spinel profile](usb-protocol.md).

## Provisional wire format

All integers are unsigned, encoded big-endian without padding. Each ESP-NOW frame contains the following fields.

| Field | Bytes | Meaning |
| --- | --- | --- |
| Scope tag | 2 | Hash of the scope string, first in every frame |
| Function code | 2 | `0x0101` for subscription advertisement version 1 |
| Sender MAC | 6 | MAC of the transmitting ESP32 interface |
| Data length | 2 | Number of payload bytes in this packet |
| Payload | Variable | Complete UTF-8 JSON advertisement |
| Frame CRC | 2 | CRC-16/CCITT-FALSE over all preceding frame bytes |

CRC-16/CCITT-FALSE uses polynomial `0x1021`, initial value `0xFFFF`, no input/output reflection, and final XOR `0x0000`. The check value for ASCII `123456789` is `0x29B1`. Use the same definition for the scope hash and frame CRC.

An example complete JSON document is:

```json
{"topics":[{"name_hash":"12345678","type_hash":"abcdef01"}]}
```

Both hashes provisionally use CRC-32/ISO-HDLC over UTF-8. Hash the fully qualified topic name for `name_hash` and the canonical type name, for example `std_msgs/msg/String`, for `type_hash`. Parameters are polynomial `0x04C11DB7`, initial value `0xFFFFFFFF`, reflected input/output, and final XOR `0xFFFFFFFF`. Its check value for ASCII `123456789` is `0xCBF43926`. Both drivers compute these hashes from their YAML configuration after resolving topic names and namespaces. Each JSON hash value is exactly eight lowercase hexadecimal digits, representing four binary bytes. The example values above are illustrative. Different names can produce identical hashes. Interface definition compatibility remains a separate concern because the name hash does not cover message fields.

Collisions in the (topic-name hash, type hash) pair are accepted by design for the intended deployment scale. Match routes using this pair without exchanging the original names for collision verification.

Unknown optional JSON keys may be ignored. Required fields and their types must be validated. `{"topics":[]}` is a valid advertisement.

## Advertisement scheduling and validation

The fixed header and CRC occupy 14 bytes. The ESP32 reports its usable ESP-NOW frame size to the driver. On each local 1 Hz tick, the ESP32 appends whole topic descriptions from the round-robin queue while the final encoded JSON plus 14 bytes fits. Count UTF-8 bytes, JSON syntax, and optional keys when checking size. Leave the first topic that does not fit for the next tick and stop after at most one pass through the queue. Each packet is valid independently.

A topic that cannot fit even by itself is an error. The driver reports the offending entry without truncating it. The ESP32 independently rejects an oversized description packet supplied over USB and returns a description-receipt error to the driver. USB error codes and limits remain to be specified.

Compute the full advertisement cycle time from the resulting batches. The configured expiry must exceed that cycle with margin for scheduling delay and packet loss. Report incompatible settings before starting the experiment. The provisional 5-second default must be reviewed when the topic set changes.

Verify the scope tag, function code, exact frame length, CRC, and agreement between the advertised MAC and actual radio source before processing JSON. Validate the entire JSON and required topic fields before updating state. Repeated valid advertisements refresh the same entries. Bound the learned entry count and report capacity exhaustion.

## Packet capacity

Budget 1,470 bytes per ESP-NOW v2 packet. Early ESP-IDF 5.4 releases used 1,490, corrected to 1,470 in 5.4.2. The runtime firmware limit still governs. See the [Espressif FAQ](https://github.com/espressif/esp-faq/blob/master/docs/en/application-solution/esp-now.rst).

With compact JSON, the two keys shown above, and no optional metadata, a nonempty packet occupies `26 + 48 * topic_count` bytes including the 14-byte header/CRC. Topic-name and type-name lengths do not affect packet size. Whitespace and optional keys consume additional capacity.

| Packet budget | Topics per packet | Bytes used | Bytes needed for one more topic |
| --- | --- | --- | --- |
| 1,470 (v2) | 30 | 1,466 | 1,514 |
| 250 (v1) | 4 | 218 | 266 |

A single topic needs 74 bytes and an empty advertisement needs 27 bytes. Each four-byte hash occupies eight hexadecimal characters in JSON. Always pack by actual serialized byte length.

## Verification

Follow the Docker and network isolation rules in [TEST.md](../TEST.md). Cover empty subscriptions, topic-name/type hash matching, multiple destinations, scope tag mismatches, CRC failures, round-robin fairness, packet loss, per-entry renewal and expiry, removed subscriptions, peer registration failures, purge, and sender restart. Confirm that omitted entries retain their original deadlines and invalid packets leave learned state untouched. Exercise exact frame-size boundaries, oversized single-topic descriptions, USB receipt errors, capacity limits, and advertisement cycles longer than the configured expiry.

On Humble and Jazzy, build the driver first, then install an independent interface package with a custom message, service and action. Configure both proxy roles through YAML and exercise topic delivery, a service round trip, and action feedback, cancellation and result retrieval over simulated serial. Check local QoS matching and inject wireless loss and queue overflow to verify the delivery rules.

## Service and Action discovery

Service and Action servers advertise their name/type hash pairs through the periodic broadcast mechanism, using separate `services` and `actions` arrays. Match and expire entries by interface kind, name hash, type hash, and sender MAC. Requests and action exchanges use unicast to the discovered server. Detailed payload schemas and forwarding procedures remain to be specified.

If multiple live MACs advertise the same Service or Action name/type hash pair, report an ERROR and block new requests for that interface. Repeated advertisements from the same MAC refresh its entry. Resume new requests when expiration or purge followed by rediscovery leaves exactly one live server. Use distinct fully qualified names for servers on different robots.

Keep existing requests and goals associated with their original server MAC. A duplicate advertisement must not redirect or resend them to another server. Track their outcomes through the existing exchange or timeout handling. Exact timeout, retry, and disconnection behavior remains to be defined.

Data packet layouts and loop prevention remain separate design topics.

### Service request lifecycle

The lifecycle rules below are agreed. Timing and implementation details remain open.

Assign a distinct end-to-end request ID to each ROS call, including calls with identical payloads. The driver submits each request once. Each transmitting ESP32 owns bounded radio retries for requests and responses, retaining the original ID. Link completion and Service completion are separate events. The receiving driver suppresses repeated deliveries of the same request ID within the retry window. Dispatch distinct requests asynchronously to the ROS server and let its executor, callback group and QoS govern concurrency and queuing.

Pin each pending call to its selected server. Release bridge state on response, expiry of that server's specific Service advertisement, or a finite per-call deadline, whichever occurs first. Autonomous advertisements can continue while the remote Linux server is frozen. Use monotonic timers and bounded pending tables on both sides. Expire pending ROS client records and ignore late responses. A timeout leaves the remote execution outcome unknown. Emit a diagnostic and omit the ROS response on timeout. The originating application's own timeout governs its wait.

Test two distinct calls with identical payloads, duplicate radio delivery, a lost response, expiry while waiting, and a frozen server whose ESP32 keeps advertising. Verify unrelated USB and ROS traffic continues. Timing values, retry triggers and the deferred ROS response implementation remain open.

### Action lifecycle

The lifecycle rules below are agreed.

Apply the Service exchange rules to SendGoal, CancelGoal and GetResult. Each call has its own request ID and bounded wait. Preserve the ROS Goal UUID across the bridge and bind it to the selected server MAC. Distinct UUIDs represent distinct goals even when their payloads match. A retransmitted SendGoal must not start a second execution.

Forward Feedback and Status as asynchronous updates correlated with their goals. Goal acceptance confirms admission. Cancel acceptance means cancellation is in progress. Obtain the final outcome from the server. Discovery expiry or an exchange timeout ends the local wait and leaves the remote outcome unknown. A later GetResult for the same UUID may recover it from the original server while the server retains the result. Keep exchange deadlines independent of expected goal duration.

Result retention and recovery across restarts remain open. Test a lost goal acceptance, cancellation racing with completion, and loss of connectivity during execution.
