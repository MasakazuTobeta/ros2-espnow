# Bridge discovery draft

Status: requirements and provisional wire format, pending implementation.

## Behavior

ROS graph discovery stays local to each Linux driver through standard ROS 2 discovery. The driver reads bridge topics from YAML. Each entry specifies a topic name, ROS message type, and direction. Here, `tx` means subscribing locally and transmitting wirelessly, and `rx` means receiving wirelessly and publishing locally.

Every driver broadcasts one self-contained JSON advertisement per second through its ESP32, cycling through its configured `rx` topics in round-robin order. A driver with zero subscriptions sends an empty list at the same interval, allowing discovery and liveness tracking for transmit-only hosts. This advertisement also serves as the host announcement.

The driver owns discovery state and per-topic destination sets. The ESP32 exposes its radio MAC, forwards received frames with their actual source MAC, and applies the driver's peer add/remove commands. Topic names are fully qualified and message types use canonical names such as `std_msgs/msg/String`. The wire description carries a 32-bit topic-name hash and a 32-bit type hash. A local `tx` entry matches a remote `rx` entry by both hashes. The driver registers the matching peer's MAC for unicast and sends to every matching destination. Peer registration failures must be reported.

## Scope and expiration

Proposed ROS parameters are `protocol_namespace` (string, default `ros2-espnow`) and `discovery_timeout_sec` (positive float, provisional default 5.0 seconds). Resolve the local ROS domain using ROS 2's effective domain setting. Build the scope string as `protocol_namespace + "-" + decimal(ROS_DOMAIN_ID)` with no leading zeros or whitespace. A scope parameter change clears discovery state before advertising the new scope.

The two-byte scope tag is CRC-16/CCITT-FALSE over the UTF-8 scope string. Use this tag to select compatible peers. Collisions between different scope strings are accepted by design. The JSON contains only topic information, and the scope tag is the sole scope-matching field. CRC and scope checks provide corruption detection and filtering. Sender authentication needs a separate design.

Store an expiration time for each (topic-name hash, type hash, sender MAC) entry using a monotonic clock. Each valid advertisement adds or refreshes only the entries it contains. Entries absent from that advertisement retain their existing deadlines. Remove expired entries from topic destinations. Track host liveness separately from valid advertisements, including empty lists. An empty list refreshes host liveness without refreshing topic entries.

A removed subscription expires naturally when its advertisements stop. Keep a unicast peer registered while at least one active matching topic destination uses it, and remove it when the last one expires. After restart, periodic advertisements renew entries and stale subscriptions age out.

A driver purge command clears learned peers and routes, and instructs the ESP32 to remove learned unicast peers. Keep the broadcast peer so periodic advertisements can discover hosts again. The proposed USB commands are specified in the [Modbus control draft](usb-control.md).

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

The fixed header and CRC occupy 14 bytes. The ESP32 reports its usable ESP-NOW frame size to the driver. On each 1 Hz tick, append whole topic descriptions from the round-robin queue while the final encoded JSON plus 14 bytes fits. Count UTF-8 bytes, JSON syntax, and optional keys when checking size. Leave the first topic that does not fit for the next tick and stop after at most one pass through the queue. Each packet is valid independently.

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

Data packets, delivery guarantees, loop prevention, Service, and Action forwarding remain separate design topics.
