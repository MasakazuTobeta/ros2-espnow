# Bridge discovery draft

Status: first-release requirements and provisional wire format. A development subset has been implemented and hardware-validated; see [driver status](driver.md#remaining-work) and [hardware validation](../TEST.md#hardware-validation).

## Behavior

ROS graph discovery stays local to each Linux driver through standard ROS 2 discovery. The driver reads bridge topics from YAML. Each entry specifies a topic name, ROS message type, and direction. Here, `tx` means subscribing locally and transmitting wirelessly, and `rx` means receiving wirelessly and publishing locally.

At startup and when the advertised set changes, the Linux driver installs the scope tag and local subscription and server descriptors on the ESP32. Once configured, the ESP32 uses its own 1 Hz timer and round-robin cursor to build and broadcast one advertisement per tick. An enabled, empty descriptor list produces an empty host announcement. This signals the radio's presence and last configured capabilities. Linux process and server health require separate observation.

The ESP32 owns wireless discovery and the authoritative endpoint-to-MAC table.
It validates scoped advertisements, merges advertised name/type hash pairs with
independent monotonic leases, registers radio peers and expires unused peers.
The shared network core implements the same rules in UDP-NOW. A local Topic TX
passes its identity and data over USB once; the ESP selects every live matching
subscriber. A new Service or Action request asks the ESP to select the unique
server. The driver never installs destinations or chooses a MAC from cached
advertisements. Registration failures prevent admission of the affected route.

Linux retains read-only observations for ROS proxy visibility, diagnostics and
request/Goal correlation. It may ask the ESP which MACs a Topic currently targets.
Existing exchanges use opaque handles issued by the ESP; a handle is invalidated
when its peer is forgotten. Driver cache expiry only affects local ROS visibility
and never edits ESP routes or the ESP-NOW peer table. The new request's actual
server is reported by the ESP before transmission, so stale Linux observations
cannot redirect an exchange.

The current shared core bounds discovery to 256 endpoint/MAC leases and the
reported unicast peer capacity. If a complete advertisement cannot fit, it is
rejected before changing its routes or registering its source. cJSON parses the
same descriptor format on ESP-IDF and Linux; a depth limit is checked before
parsing. Registration failure withholds the corresponding discovery/request
notification. Expired SDK peers use bounded deletion retries rather than a busy
loop; a persistent removal failure terminates the core so native panic/reboot
recovery can run.

Names may be relative or absolute; the YAML spelling is hashed for radio identity.
Canonical type names such as `std_msgs/msg/String` supply the type hash. The wire
uses one 32-bit name hash and one 32-bit type hash. Keep both equal across peers;
namespace expansion stays on each host's local ROS graph.

## Linux driver proxies and QoS

At startup the C++ driver reads endpoint definitions from YAML. Service proxy creation follows remote discovery as described below. Each entry identifies the interface by its fully qualified name, canonical ROS type and local application role.

| Local application role | Endpoint created by the driver |
| --- | --- |
| Topic publisher (`tx`) | Subscription that forwards local samples to the radio |
| Topic subscriber (`rx`) | Publisher that delivers incoming samples locally |
| Service or Action client | Proxy server that forwards requests to the selected remote server |
| Service or Action server | Client that calls the local application server for incoming requests |

Install matching ROS interface definitions and their generated type support on both Linux hosts. Users can then add custom message, service and action types through YAML without rebuilding the driver, writing a bridge plugin or updating the firmware. Use generic `rclcpp` publishers and subscriptions for topics. For Humble-compatible Service and Action proxies, load type support by name at runtime, use ROS introspection to initialize and release message storage, and create endpoints through `rcl` and `rcl_action`. The driver shares request correlation and goal lifecycle handling across types.

Apply YAML QoS settings to each local ROS endpoint, using its standard ROS profile when omitted. A reliable local publisher can deliver samples received by the driver to compatible local subscribers. Across ESP-NOW, topics and Action Feedback use best-effort delivery with bounded queues. On overflow, discard the oldest pending sample for that topic or the oldest pending feedback for that goal. Wireless queue depths remain open. Lost feedback has no effect on goal state. SendGoal, CancelGoal and GetResult follow the Action lifecycle below.

### Startup and runtime configuration

The `config_file` ROS parameter selects the startup YAML. Its optional `topics`, `services` and `actions` lists default to empty. Each topic has a name, type and `directions` list containing `tx`, `rx` or both. Each service or action has a name, type and `role` of `client` or `server`. Optional `qos` and Action `feedback_qos` configure local endpoints. Driver-wide deadlines remain ROS parameters. Validate the entire configuration before activating endpoints or configuring the radio. Report the entry and reason for unknown keys, duplicate registrations, invalid QoS or missing type support. A configured application server may start later.

The proposed driver management API uses two ROS services on the host:

| Service | Request | Response |
| --- | --- | --- |
| `~/get_config` | Empty | `string config` containing the current registered configuration as a JSON document accepted by the startup YAML loader |
| `~/edit_config` | `string edit` containing a JSON object with `op` and `config` | `bool success` and `string message` with the entry and reason on error |

Build the snapshot from the active registry, including edits and configured entries awaiting discovery. Keep these management services outside the radio bridge. The driver treats the startup YAML as read-only and applies runtime edits in memory. The calling node owns persistence: it decides whether to overwrite the startup YAML, save the returned snapshot elsewhere, or discard it.

For editing, identify a registration by list, fully qualified name and direction or role. Expand a bidirectional topic into two registrations before matching. A `put` creates missing registrations and merges supplied fields into matching ones, preserving omitted fields, including individual QoS policies. New entries require a type. A `remove` takes registration identifiers and removes only the selected directions or roles. Removing an absent entry succeeds. Example edit requests:

```json
{"op":"put","config":{"topics":[{"name":"/state","directions":["rx"],"type":"nav_msgs/msg/Odometry","qos":{"depth":5}}]}}
```

```json
{"op":"remove","config":{"topics":[{"name":"/state","directions":["rx"]}]}}
```

Serialize edits and validate the merged candidate using the startup rules. Apply each edit as a unit, reconcile affected endpoints and advertised descriptors, and preserve the previous configuration if the edit fails. Test startup, partial QoS updates, removal of just one direction, rollback on a mixed valid/invalid edit, and loading a caller-saved snapshot into a fresh driver. Verify that edit and readback leave the original startup file byte-for-byte intact.

### Local USB disconnect or ESP32 reset

On detecting either event, stop wireless forwarding and admission of new calls and goals. Discard queued topic samples and samples received while offline. Release pending calls with a diagnostic and treat remote outcomes as unknown. Immediately expire outstanding goal bindings, including those awaiting remote server recovery. A remote goal may still be running. Never issue automatic cancellation, replay SendGoal or restore a binding on reconnect, even for the same radio MAC. Keep previously confirmed results available locally until their existing cache deadlines. Withdraw remote proxies once no cached result requires them.

Keep the configuration services available. Offline edits update the in-memory registry. On reconnect, verify the profile and radio MAC, apply the latest registry, reconcile radio peers and rediscover routes before resuming new traffic. Test both same-radio reconnect and radio replacement after an offline edit. Verify that no queued sample or old call is replayed and that only already cached results remain retrievable for old goals.

### Bidirectional topics

A topic may have both `tx` and `rx` entries. Before forwarding a sample, the `tx` subscription checks the originating ROS publisher's identity. It skips samples published by the same driver's `rx` publishers. Samples from other local publishers remain eligible for transmission even when their payloads are identical. This rule prevents direct reflection by one driver. Configure external relays and remaps to avoid cycles through other publishers.

## Scope and expiration

At startup, the driver combines `protocol_namespace` (default `ros2-espnow`)
with the effective ROS domain as `protocol_namespace + "-" + decimal(ROS_DOMAIN_ID)`.
Use a driver restart to apply a new scope. The `discovery_timeout_sec`
parameter configures the lease duration (default 5 seconds).

Derive the ESP32 radio channel from the same effective domain ID using `channel = (ROS_DOMAIN_ID % 11) + 1`. Domains 0, 10 and 11 select channels 1, 11 and 1 respectively. Domains sharing a channel still use the full domain ID when computing their scope tags. Test the wrap at domain 11 and verify that peers on the same channel discard frames with a different scope tag.

The two-byte scope tag is CRC-16/CCITT-FALSE over the UTF-8 scope string. Use this tag to select compatible peers. Collisions between different scope strings are accepted by design. The JSON contains only advertised interface descriptors, and the scope tag is the sole scope-matching field. CRC and scope checks provide corruption detection and filtering.

The ESP stores an expiration time for each (endpoint kind, name hash, type hash, sender MAC) entry using its monotonic clock. Each valid advertisement adds or refreshes only the entries it contains. Entries absent from that advertisement retain their existing deadlines. Remove expired entries from topic destinations. The ESP tracks host liveness separately from endpoint leases, including empty lists. An empty list refreshes host liveness without refreshing topic entries.

A removed subscription expires in the ESP naturally when its advertisements stop. Keep a discovered unicast peer while its host lease is live or a queued/in-flight transmission or reliable radio exchange still needs it. Expire endpoint routes independently. Remove an expired, unused peer through the ESP radio adapter. After restart, periodic advertisements renew entries and stale subscriptions age out.

A full driver purge disables the local advertisement timer, clears stored descriptors and pending advertisements on the ESP32, and clears learned routes and unicast peers. Keep the broadcast peer for future discovery. Resume advertising only after explicit configuration. Clearing learned peers alone is also available as a separate operation. The USB query, configuration and purge operations are described in the [Spinel profile](usb-protocol.md). The driver issues explicit session purge/configuration commands, but never peer INSERT/REMOVE commands as part of discovery.

## Trust model

The first release assumes a trusted radio environment. A peer discovered in the same scope may invoke Services and Actions exposed through YAML, subject to the normal routing rules. Discovery and MAC registration establish routes without authenticating the sender. Radio frames are unencrypted. Key-based peer authentication and radio encryption are planned for a future release.

## Provisional wire format

Integer fields in the bridge envelope and hash fields are unsigned, encoded big-endian without padding. Each ESP-NOW frame contains the following fields.

| Field | Bytes | Meaning |
| --- | --- | --- |
| Scope tag | 2 | Hash of the scope string, first in every frame |
| Function code | 2 | `0x0101` for subscription advertisement version 1 |
| Sender MAC | 6 | MAC of the transmitting ESP32 interface |
| Data length | 2 | Number of payload bytes in this packet |
| Payload | Variable | Function-specific bytes (UTF-8 JSON for advertisements) |
| Frame CRC | 2 | CRC-16/CCITT-FALSE over all preceding frame bytes |

| Radio function | Version 1 code |
| --- | --- |
| Discovery advertisement (subscriptions and servers) | `0x0101` |
| Legacy Topic data | `0x0201` |
| Acknowledged Topic data | `0x0202` |
| Service request / response | `0x0301` / `0x0302` |
| Action SendGoal request / response | `0x0401` / `0x0402` |
| Action CancelGoal request / response | `0x0403` / `0x0404` |
| Action GetResult request / response | `0x0405` / `0x0406` |
| Action Feedback / Status | `0x0410` / `0x0411` |
| Request ACK / response ACK / Topic ACK | `0x0501` / `0x0502` / `0x0503` |

Feedback and Status payloads begin with the 4-byte Action name hash and 4-byte Action type hash, followed by the serialized FeedbackMessage or a single serialized GoalStatus. Both carry the Goal UUID in the ROS body and use best-effort unicast to the originating peer. At a 1,470-byte datagram limit, either body may occupy up to 1,448 bytes.

CRC-16/CCITT-FALSE uses polynomial `0x1021`, initial value `0xFFFF`, no input/output reflection, and final XOR `0x0000`. The check value for ASCII `123456789` is `0x29B1`. Use the same definition for the scope hash and frame CRC.

An example complete JSON document is:

```json
{"topics":[{"name_hash":"12345678","type_hash":"abcdef01"}]}
```

Both hashes provisionally use CRC-32/ISO-HDLC over UTF-8. Hash the fully qualified topic name for `name_hash` and the canonical type name, for example `std_msgs/msg/String`, for `type_hash`. Parameters are polynomial `0x04C11DB7`, initial value `0xFFFFFFFF`, reflected input/output, and final XOR `0xFFFFFFFF`. Its check value for ASCII `123456789` is `0xCBF43926`. Both drivers compute these hashes from their YAML configuration after resolving topic names and namespaces. Each JSON hash value is exactly eight lowercase hexadecimal digits, representing four binary bytes. The example values above are illustrative. Different names can produce identical hashes. Interface definition compatibility remains a separate concern because the name hash does not cover message fields.

Collisions in the (topic-name hash, type hash) pair are accepted by design for the intended deployment scale. Match routes using this pair without exchanging the original names for collision verification.

Unknown optional JSON keys may be ignored. Required fields and their types must be validated. `{"topics":[]}` is a valid advertisement.

## Advertisement scheduling and validation

Whenever the radio is free, the ESP32 selects one frame by priority. A due advertisement takes first priority when advertising is enabled, followed by a pending radio ACK, then ordinary data (including retries). Finish an in-flight frame before selecting again. Coalesce missed advertisement ticks into one due frame and advance the round-robin cursor only for the advertisement sent. ACKs are event-driven and may exceed 1 Hz.

Among ordinary data frames, give Service and Action requests, responses and retries priority over Topic, Feedback and Status frames. While both groups have queued data, send at most N consecutive frames from the first group before serving one from the second. Serve either group immediately when it alone has work. Recheck advertisement and ACK priority before every transmission.

The driver exposes discovery expiry, per-exchange response deadlines, remote Action server recovery time and result retention as ROS parameters. An exchange deadline applies to one request and places no limit on goal execution time. All peers use common firmware settings for the radio ACK timeout, retry limit, duplicate-record retention, queue capacities and burst limit N. Size duplicate retention to cover the final possible retry plus a delay margin.

Choose firmware values by measuring latency, drops and memory use under simultaneous Topic and Service traffic. Verify the burst limit with retries present and both groups backlogged, and verify uninterrupted service when only one group has traffic. Inspect queue depths and drop counters through `ESPNOW_STATS` and check the asynchronous notification on retry exhaustion.

Test with ordinary data queued and multiple ACKs arriving per second. Make an advertisement due during a data transmission and verify that the frame finishes, one advertisement goes next, and pending ACKs precede further data. Simulate several missed ticks and verify a single advertisement followed by the waiting ACK.

The fixed header and CRC occupy 14 bytes. The ESP32 reports its usable ESP-NOW frame size to the driver. On each local 1 Hz tick, the ESP32 appends whole topic descriptions from the round-robin queue while the final encoded JSON plus 14 bytes fits. Count UTF-8 bytes, JSON syntax, and optional keys when checking size. Leave the first topic that does not fit for the next tick and stop after at most one pass through the queue. Each packet is valid independently.

A topic that cannot fit even by itself is an error. The driver reports the offending entry without truncating it. The ESP32 independently rejects an oversized description packet supplied over USB and returns a description-receipt error to the driver. Use the [USB profile](usb-protocol.md) for error reporting and the device-reported datagram limit for validation.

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

## Application data frame limit

Each Topic sample, Service request or response and Action protocol message
must fit in one ESP-NOW datagram. Before USB submission, the driver checks the
frame size, including the radio header and CRC, against the native 1,470-byte
limit. It drops oversized frames and logs the byte count and limit with a
throttled `RCLCPP_ERROR`. The device also reports the limit in `ESPNOW_INFO`.

### Topic data

For acknowledged Topic unicast (`0x0202`), encode an 8-byte sample ID, the
4-byte topic-name hash, the 4-byte type hash, and the unchanged ROS serialized
sample. Use the same ID format as requests. The frame occupies `30 + N` bytes,
leaving 1,440 serialized bytes in a 1,470-byte datagram.

The receiver sends a Topic ACK (`0x0503`) with the same ID after accepting
the sample into its queue to Linux. It ACKs duplicates without enqueuing them
again. The receiver tracks a 64-sequence window per source MAC, Topic hash pair
and sender session. Frames older than the window are acknowledged and discarded.
An unseen sequence inside the window may still arrive out of order. The
sequence counter is shared, so other streams can contribute to sequence gaps.
The receiver keeps at most 256 active windows. A once-per-second sweep
removes windows idle for at least five seconds. At capacity, it drops samples
from new streams without an ACK until a slot becomes available.

The sender retries only unacknowledged destinations at 10 ms intervals,
up to two retries per destination. A full queue can prevent a retry. The
sender reports exhaustion in its radio drop counter. The USB submission reply
still reports the initial send status. Firmware and drivers on both ends must
support the acknowledged Topic format. Receivers still accept legacy
`0x0201` frames with no sample ID or Topic ACK.

A finite Topic `qos.lifespan_ms` sets the retry interval to the smaller of
10 ms and one quarter of the configured lifespan, rounded down with a 1 ms
minimum. The retry count is still two. The sender suppresses initial sends
and retries once the remaining lifetime is exhausted.

A newer sample with the same Topic name and type hashes ends ACK tracking for
the prior sample. For a still-subscribed destination that has not ACKed, send
the prior sample once before the new sample when its lifetime and retry budget
allow. Reuse a queued retry and count a retry already handed to the radio as
the final attempt. Do not wait for an ACK on this last attempt. Reserve room
for the new sample before adding any final retries.

Before publishing, verify the scope, function, sender MAC, length and CRC, and
match both hashes to a local `rx` entry. Use sequence-focused tests to verify
the retry limit, the ACK source, and duplicate suppression after a lost ACK.

### Service and Action request/response data

Use distinct function codes for Service request and response, and six more for Action SendGoal, CancelGoal and GetResult (one request and one response code per operation). All eight use the common envelope. Fields appear in the order shown. N is the size of the ROS serialized request or response.

| Frame | Payload | Total bytes | Maximum N at 1,470 bytes |
| --- | --- | --- | --- |
| Request | Request ID (8 bytes), Service or Action name hash (4), corresponding type hash (4), serialized request | `30 + N` | 1,440 |
| Response | Original request ID (8 bytes), serialized response | `22 + N` | 1,448 |

After validating the envelope, route requests by both hashes. Process a response only if its ID matches a pending call and its actual source MAC matches that call's selected server. Require the response function code for the pending operation and decode using its recorded type. Carry the complete ROS serialized request or response, including any Goal UUID already present. Apply the same request and response ACKs to all four operations. Test each code pair and discard a response for a different operation even if its ID and source MAC match.

### Radio acknowledgments

Use two distinct function codes in the common envelope, one acknowledging a request and one acknowledging a response. Each ACK carries exactly the original 8-byte request ID, for a payload length of 8 and a total frame size of 22 bytes including CRC. After validating the envelope, stop retries only for a pending transmission whose destination MAC matches the actual ACK source and whose request ID and request/response kind both match. Receiving an ACK never generates another ACK.

Test a delayed request ACK while a response with the same ID is awaiting acknowledgment. Verify that the response remains pending until a response ACK arrives from its destination. Also test a wrong source MAC and a mismatched ID.

## Verification

Configure the same topic for both directions on A and B, with separate local ROS graphs and a simulated radio link. Publish once from an application on A. Verify one application delivery on B and zero topic data transmissions back from B. Then publish the identical payload from an application on B and verify one delivery on A and zero reflections from A.

For application data, send three messages in sequence with a simulated ESP32: one exactly at the reported limit, one a byte over and one smaller. Verify that the first and third each produce one outgoing datagram and that the second produces the error log and no USB transmission.

Follow the Docker and network isolation rules in [TEST.md](../TEST.md). Cover empty subscriptions, topic-name/type hash matching, multiple destinations, scope tag mismatches, CRC failures, round-robin fairness, packet loss, per-entry renewal and expiry, removed subscriptions, peer registration failures, purge, and sender restart. Confirm that omitted entries retain their original deadlines and invalid packets leave learned state untouched. Exercise exact frame-size boundaries, oversized single-topic descriptions, USB receipt errors, capacity limits, and advertisement cycles longer than the configured expiry.

On Humble and Jazzy, build the driver first, then install an independent interface package with a custom message, service and action. Configure both proxy roles through YAML and exercise topic delivery, a service round trip, and action feedback, cancellation and result retrieval over simulated serial. Check local QoS matching and inject wireless loss and queue overflow to verify the delivery rules.

## Service and Action discovery

YAML selects which local Service and Action servers are eligible for advertisement. Include a descriptor only while the driver detects a matching application server on its local ROS graph. Exclude the driver's own proxies. When the last matching server disappears, remove its descriptor from the ESP32 configuration. Remote peers age out the previous advertisement at its existing deadline. If the driver freezes before updating the configuration, the ESP32 continues its autonomous 1 Hz broadcasts and pending calls remain bounded by their deadlines.

Test both interface kinds by starting the driver first, then starting, stopping and restarting the application server. Verify descriptor addition, removal, remote expiry and rediscovery. With an unchanged descriptor set, confirm that broadcasts continue without periodic USB configuration writes.

Service and Action servers advertise their name/type hash pairs through the periodic broadcast mechanism, using separate `services` and `actions` arrays. Match and expire entries by interface kind, name hash, type hash, and sender MAC. Requests and action exchanges use unicast to the discovered server. Detailed payload schemas and forwarding procedures remain to be specified.

If multiple live MACs advertise the same Service or Action name/type hash pair, report an ERROR and block new requests for that interface. Repeated advertisements from the same MAC refresh its entry. Resume new requests when expiration or purge followed by rediscovery leaves exactly one live server. Use distinct fully qualified names for servers on different robots.

Keep existing requests and goals associated with their original server MAC. A duplicate advertisement must not redirect or resend them to another server. Track their outcomes through the existing exchange or timeout handling. Timeout values and retry limits remain open.

### Local Service proxy availability

For each configured Service client, expose one local proxy server while exactly one matching remote server is live. With zero matches, keep the proxy absent. On conflict, stop admitting calls immediately and report the conflict. Recheck the unique destination when committing each new call for transmission so a stale ROS graph view cannot route it to an ambiguous peer. Discard calls taken while admission is closed.

Keep the ROS service handle alive while previously admitted calls can still return a response. Destroy it when those calls complete or expire if the route is still unavailable. During this interval and ROS discovery propagation, a client may still see the proxy in `wait_for_service()`. Automatically create or reopen the proxy as soon as exactly one match remains.

Test with a local client and simulated advertisements. Check availability after graph convergence at zero and one match. Add a second server during an outstanding call, verify zero new forwards and deliver the original server's response. Check that the proxy disappears while the conflict persists and returns when one advertisement expires. Finally expire the last match and verify withdrawal.

### Service request lifecycle

Before USB submission, the originating Linux driver assigns a distinct bridge request ID to each ROS call, including calls with identical payloads. The response echoes that ID. The driver submits each request once. Dispatch distinct requests asynchronously to the ROS server and let its executor, callback group and QoS govern concurrency and queuing.

Encode the request ID as a 32-bit session ID followed by a 32-bit sequence number, both unsigned and big-endian (8 bytes total). The driver generates a fresh random session ID at startup and increments a single sequence counter across Service and Action calls. Before the counter would wrap, start a new random session for subsequent calls. Pending exchanges retain their original IDs. Retries, ACKs and responses carry the full ID unchanged. Acknowledged Topic samples use the same ID layout and sequence counter. Action Feedback omits it. The ESP32 compares all 8 bytes and can retain its duplicate records across a driver restart without persisting counters or purging peers.

To verify restart handling, retain the peer's duplicate records and reuse a sequence number under a new session ID. The peer must accept the new call exactly once. Inject a delayed ACK and response for the old ID and verify that the new call still waits for its own ACK and response. Exercise the same case at sequence rollover with an earlier call still pending.

Each transmitting ESP32 retries a request or response with the original ID
every 100 ms, for up to four attempts including the initial send. A matching
radio ACK stops retries. After validating the frame, the receiving ESP32 checks for a live duplicate record keyed by source MAC, request ID and request/response kind. On a match, repeat the ACK without queuing another copy, even under load.

For a new ID, check current duplicate-table occupancy before insertion, counting only unexpired records. If more than 80% of slots are occupied or the queue to Linux is full, discard the frame without recording it or sending an ACK. Otherwise, reserve a record and enqueue the frame together, then send the ACK. Keep accepted records through the sender's retry window plus a delay margin. A queue ACK ends radio retries for that frame. The originating driver still waits for the ROS response.

The shared receive-side duplicate cache has a nominal capacity of 128 entries
across all peers and Service/Action request/response kinds. Keep records for two
seconds. New IDs are admitted only while current occupancy is at most 80%:
103 records can be retained, and the 104th new ID is left unacknowledged until
space becomes available. Existing duplicates still receive ACKs without another
Linux delivery. Do not evict live records to admit new IDs. Capacity is a count
limit, not an up-front allocation of all entries.

Test with ten slots and room in the Linux queue. At eight live records, accept a ninth. At nine, re-ACK a duplicate without redelivery and leave a new ID unacknowledged. After one record expires, verify that retrying the new ID enqueues it exactly once.

On retry exhaustion the ESP32 emits a timeout notification over USB. The
driver diagnostic for that notification remains pending. The ROS exchange
follows its regular completion and expiry rules. Test by dropping all request ACKs while allowing the server response through before expiry. The caller must receive that response once.

Pin each pending call to its selected server. Release bridge state on response, expiry of that server's specific Service advertisement, or a finite per-call deadline, whichever occurs first. Autonomous advertisements can continue while the remote Linux server is frozen. Use monotonic timers and bounded pending tables on both sides. Expire pending ROS client records and ignore late responses. A timeout leaves the remote execution outcome unknown. Emit a diagnostic and omit the ROS response on timeout. The originating application's own timeout governs its wait.

Test two distinct calls with identical payloads, duplicate radio delivery, a lost response, expiry while waiting, and a frozen server whose ESP32 keeps advertising. Verify unrelated USB and ROS traffic continues. Simulate a full receive queue and then a lost ACK. Verify that the retry is acknowledged after space becomes available and that a repeated frame reaches Linux only once.

### Local Action proxy availability

Accept new goals only while exactly one matching remote Action server is live. If the route becomes ambiguous, keep the local proxy available for existing goals and reject new SendGoal requests locally. Route UUID-specific CancelGoal and GetResult requests to the goal's original server and continue relaying its feedback and results. Once no goal requires the proxy, withdraw it if the route is still absent or ambiguous.

Test with a goal accepted by server A before server B advertises the same interface. During the conflict, verify that the client can still reach the proxy, a new goal is rejected without a radio transmission, and operations on the existing goal reach only A. After A expires, send a new goal to B and verify that the old goal remains bound to A with its outcome unknown.

### Action lifecycle

Apply the Service exchange rules to SendGoal, CancelGoal and GetResult. Each call has its own request ID and bounded wait. The originating ROS Action Client supplies the Goal UUID in SendGoal. Preserve it across the bridge and bind it to the selected server MAC. CancelGoal targeting that goal and GetResult carry the same UUID and receive fresh bridge request IDs. The ESP32 correlates ACKs using bridge request IDs and treats the Goal UUID as opaque. Goal admission is confirmed by the SendGoal response. Distinct UUIDs represent distinct goals even when their payloads match. A retransmitted SendGoal must not start a second execution.

#### Cancellation limit in the first release

Support single-goal cancellation by nonzero UUID with a zero timestamp. Forward an eligible request only to the goal's original server. For an unknown UUID, return `ERROR_UNKNOWN_GOAL_ID` locally. Reject every bulk form (zero UUID or any nonzero timestamp) locally with `ERROR_REJECTED` and an empty `goals_canceling` list. Verify zero radio transmissions for cancel-all, timestamp-only and UUID-plus-timestamp requests, including when the specified UUID is tracked.

#### Goal updates and results

Forward Feedback and Status as best-effort updates to the peer associated
with the Goal UUID. For Status, skip goals without a bridge binding and
snapshots that repeat the last submitted state. While waiting for the local
SendGoal response, keep the latest Status and queue it after the acceptance
response. The client-side driver publishes the latest known status of tracked
goals on the local Action Status topic. GetResult supplies the final outcome.

Test with two client hosts submitting distinct goals to the same server and a third goal submitted locally on the server host. Each radio destination must receive only its own goal's status. Drop the final status update and verify that GetResult still returns the confirmed outcome.

Goal acceptance confirms admission. Cancel acceptance means cancellation is in progress. Obtain the final outcome from the server. Discovery expiry or an exchange timeout ends the local wait and leaves the remote outcome unknown. A later GetResult for the same UUID may recover it from the original server while the server retains the result. Keep exchange deadlines independent of expected goal duration.

While the local ESP32 remains connected, if the original server's Action advertisement expires before a confirmed result arrives, keep the Goal UUID and original MAC for a finite recovery interval configured by a driver ROS parameter. Start the timer at advertisement expiry. A continuously advertised server can run long goals without triggering it. If the original MAC advertises the same Action again within the interval, clear the recovery timer and allow GetResult for the original UUID. Keep SendGoal single-execution and leave the binding unchanged if a different MAC advertises the Action. At timeout release the binding with the outcome unknown.

Test rediscovery just before the deadline and after expiry. Only rediscovery within the interval restores the route for the existing goal. Verify that neither case sends another SendGoal.

When the client-side Linux driver receives a confirmed terminal status and result payload from the original server, cache both by Goal UUID. Start a monotonic retention timer on first receipt, with the duration configured by a driver ROS parameter. Keep the proxy available and answer repeated GetResult requests locally throughout that interval, including while the server is unreachable. Release the cached result at expiry. If no confirmed result is cached, query only the original server when reachable. The ESP32 needs no result cache.

Test by disconnecting the server after receipt of a confirmed result. Repeated GetResult calls before expiry must return the same status and payload without radio traffic. Verify that reads do not extend retention and that the cached entry expires at the deadline. Test a lost goal acceptance, cancellation racing with completion, and loss of connectivity during execution.

The client-side Linux driver keeps goal bindings and cached results in memory. On driver restart, begin discovery with a fresh request session. Remote goals may continue running. Do not replay SendGoal or issue automatic cancellations. After the proxy reappears, treat GetResult for an untracked pre-restart UUID as an unknown goal without transmitting a radio request. Verify this behavior across a restart with both an active goal and a cached result.
