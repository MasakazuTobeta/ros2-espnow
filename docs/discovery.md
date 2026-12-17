# Bridge discovery and radio protocol

See the [driver reference](driver.md) for supported features and the
[hardware results](../TEST.md#hardware-validation) for validation coverage.

## Behavior

ROS discovery stays on each host. The driver loads YAML and sends the scope,
subscriptions and available servers to the attached ESP32 or UDP-NOW instance.
Once enabled, the core broadcasts one advertisement per second, even when
the descriptor list is empty. A broadcast confirms radio presence only.

The core owns peer registration and up to 256 endpoint/MAC leases. It rejects
an advertisement as a unit if registration fails or the leases would exceed
capacity. Each lease is keyed by endpoint and six-byte MAC. Sends and route
queries seek to the endpoint in the ordered table and visit only its live
destinations in MAC order. The core skips expiry scans until the earliest
lease is due. Test independent expiry and adjacent keys with
`pytest -k transport`.

Repeated SDK peer removal failures trigger firmware recovery.

| Operation | Destination selected by the core |
| --- | --- |
| Topic | All subscribers matching the name and type hashes |
| Service request or SendGoal | The single matching server |
| Ongoing exchange | The peer bound to the original handle |

The driver sends each sample once over USB. It uses discovery observations
for proxy visibility and diagnostics. The core reports the selected server
before sending a request and invalidates its handle when the peer expires.
Expiring a driver observation affects only local visibility.

## Linux driver proxies and QoS

The driver creates local endpoints from the roles in the startup YAML.

| Local application role | Endpoint created by the driver |
| --- | --- |
| Topic publisher (`tx`) | Subscription that forwards local samples to the radio |
| Topic subscriber (`rx`) | Publisher that delivers incoming samples locally |
| Service or Action client | Proxy server that forwards requests to the selected remote server |
| Service or Action server | Client that calls the local application server for incoming requests |

Install the same ROS types and generated type support on both hosts. The
driver loads types by name at runtime. Topics use generic `rclcpp` endpoints.
Service and Action proxies use introspection, `rcl` and `rcl_action`.

YAML QoS applies to local endpoints. Across the bridge, [Topic retries](#topic-data)
also apply to Action Feedback. Status uses best-effort unicast. Lost updates
do not change the goal state.

### Startup and runtime configuration

See the [driver reference](driver.md) for startup YAML, QoS and timing.
UDP-NOW [transport peer services](driver.md#transport-peers) manage IP endpoints.
The following services are proposed for editing the ROS endpoint registry.

| Service | Request | Response |
| --- | --- | --- |
| `~/get_config` | Empty | `string config` containing the current registered configuration as a JSON document accepted by the startup YAML loader |
| `~/edit_config` | `string edit` containing a JSON object with `op` and `config` | `bool success` and `string message` with the entry and reason on error |

Build the snapshot from the active registry, including edits and configured entries awaiting discovery. Keep these management services outside the radio bridge. The driver treats the startup YAML as read-only and applies runtime edits in memory. The calling node owns persistence: it decides whether to overwrite the startup YAML, save the returned snapshot elsewhere, or discard it.

Identify each registration by list, YAML name and direction or role. Expand a bidirectional topic into two registrations before matching. A `put` creates missing registrations and merges supplied fields into matching ones, preserving omitted fields, including individual QoS policies. New entries require a type. A `remove` takes registration identifiers and removes only the selected directions or roles. Removing an absent entry succeeds. Example edit requests:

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

The radio channel is `(ROS_DOMAIN_ID % 11) + 1`. Domains 0 and 11 share
channel 1. Each frame carries the CRC-16/CCITT-FALSE of the full UTF-8 scope
string. Scope collisions are accepted.

Each advertisement renews the host lease and only the listed endpoint leases.
The core tracks each kind, name hash, type hash and MAC against a monotonic
clock. Omitted entries expire independently. An empty advertisement renews
only the host. A peer remains registered while its lease is live or while
queued traffic, an active transmission or an exchange needs it.

A full purge disables advertising and clears descriptors, queued advertisements,
routes and unicast peers. The broadcast peer stays registered. The
[Spinel profile](usb-protocol.md) also supports a separate route purge.

## Trust model

Native ESP-NOW encrypts unicast data and ACKs with SDK CCMP. Each board
registers up to 17 encrypted peers (18 boards including itself). Broadcast
discovery stays public and unauthenticated. Both boards must learn each
other before exchanging encrypted data. An empty advertisement is enough.

Only discovery advertisements may use the broadcast MAC. All other
defined functions require unicast. Reject unknown functions and mismatched
destinations before learning peers, processing ACKs or forwarding over USB.
Count rejected radio frames as RX drops. Invalid USB send requests return
INVALID_ARGUMENT. Verify both directions, including routed sends.

A private 32-byte fleet key is embedded at build time. Derive the 16-byte
PMK and LMK from the first 16 bytes of HMAC-SHA256 keyed by the fleet key.
The PMK input is ASCII `PMK`. The LMK input is ASCII `LMK` followed by the
two six-byte station MACs in ascending byte order. Registration failure
never enables plaintext unicast.

Use [private firmware builds](../esp_now/README.md#fleet-key) on trusted
devices. Every holder of the fleet key can derive every pair's keys.
Discovery can still consume slots or influence routing. Keep UDP-NOW on
a trusted network. It emulates the peer limit without radio encryption.

## Peer diagnostics

Each native advertisement adds a `probe` hex string. It carries a new
12-byte random challenge, the latest challenge from each live advertising
peer in MAC order, then a 16-byte tag. Compute the tag as the first 16 bytes
of HMAC-SHA256 under the active fleet key over ASCII `ADV1`, the two-byte
big-endian scope, sender MAC and all challenge bytes in wire order.

A receiver evaluates a tag only when the echo list contains a recent local
challenge (less than three seconds old) newer than the last one evaluated
for that peer. A repeated proof cannot renew the verdict. Purge and local
key changes discard challenges. Results expire with the advertisement lease.
A missing probe, a legacy peer or UDP-NOW gives `unknown`. A fresh invalid
tag gives `mismatched`, including possible tampering. This diagnostic
does not authenticate descriptors or authorize traffic. Routing is unchanged.

Check matching and split fleets, replay, timeouts, expiry and recovery with
the [peer state service](driver.md#peer-state).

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
| Legacy Action Feedback / Status | `0x0410` / `0x0411` |
| Acknowledged Action Feedback | `0x0412` |
| Request ACK / response ACK / sample ACK | `0x0501` / `0x0502` / `0x0503` |

Acknowledged Feedback uses the [Topic sample layout](#topic-data) with Action
name and type hashes and a serialized FeedbackMessage (up to 1,440 bytes).
Status and legacy Feedback omit the sample ID and allow 1,448 serialized bytes.
Both endpoints must upgrade for acknowledged Feedback. Legacy Feedback is
receive-only.

CRC-16/CCITT-FALSE uses polynomial `0x1021`, initial value `0xFFFF`, no input/output reflection, and final XOR `0x0000`. The check value for ASCII `123456789` is `0x29B1`. Use the same definition for the scope hash and frame CRC.

The core emits compact UTF-8 JSON. Each entry contains the CRC-32/ISO-HDLC
of the exact YAML name and canonical type, each as eight lowercase hex digits.
For example, `state` and `/state` have different hashes. Namespace expansion
applies only to local ROS names. Hash collisions are accepted.

ESP-NOW and UDP-NOW serialize advertisements with cJSON into a bounded buffer.
If serialization fails, the core counts a TX drop and retries from the same
descriptor on the next advertisement tick.

```json
{"topics":[{"name_hash":"12345678","type_hash":"abcdef01"}],"services":[],"actions":[]}
```

The example uses placeholder hashes. CRC-32 uses polynomial `0x04C11DB7`, initial value and final
XOR `0xFFFFFFFF`, and reflected input and output. The check value for
`123456789` is `0xCBF43926`. Receivers accept omitted groups and ignore
unknown optional fields. An empty `{"topics":[]}` is valid.

## Advertisement scheduling and validation

The core queues up to 50 transmissions. After each completion, it selects
the next frame in this order.

1. Due advertisement
2. Pending ACK
3. Service or Action request, response or retry
4. Topic, Feedback or Status

When both data groups have work, the core sends at most four exchanges
before serving a stream frame. ACKs are event-driven and can exceed 1 Hz.
Missed advertisement ticks coalesce into one transmission.

Validate scope, function, length, CRC and radio source before accepting an
advertisement. The shared parser checks JSON depth and validates all descriptors
before merging any leases. Inspect queue depths and drops through `ESPNOW_STATS`.

## Packet capacity

A 1,470-byte frame includes 14 bytes of header and CRC. The core sends up to
29 complete descriptors per tick without probes and 19–28 with probes. It resumes
at the next descriptor on the following tick. Each frame stands alone.
For a nonempty list of N descriptors, allow more than `ceil(N / 19)` seconds
for discovery expiry, with margin for jitter and packet loss.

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
up to two retries per destination. The ACK interval starts at the ESP-NOW
send callback or synchronous transport completion. An earlier ACK cancels
tracking immediately. A retry waiting in the queue expires after one retry
interval. A full queue can also prevent a retry. The
sender reports exhaustion in its radio drop counter. The USB submission reply
still reports the initial send status. Firmware and drivers on both ends must
support the acknowledged Topic format. Receivers still accept legacy
`0x0201` frames with no sample ID or Topic ACK.

A finite Topic `qos.lifespan_ms` sets the retry interval to the smaller of
10 ms and one quarter of the configured lifespan, rounded down with a 1 ms
minimum. The retry count is still two. The sender suppresses initial sends
and retries once the remaining lifetime is exhausted.

A newer sample with the same Topic name and type hashes cancels pending
ACK timers and queued retries for the previous sample on all destinations.
A send already handed to the transport can finish without scheduling another
retry. Feedback also matches the Goal UUID. Both transports use
[policy B](topic-retries.md).

Before publishing, verify the scope, function, sender MAC, length and CRC, and
match both hashes to a local `rx` entry. Use sequence-focused tests to verify
the retry limit, the ACK source, and duplicate suppression after a lost ACK.
Delay send completion past two intervals and test ACKs on both sides of it.

### Service and Action request/response data

Use distinct function codes for Service request and response, and six more for Action SendGoal, CancelGoal and GetResult (one request and one response code per operation). All eight use the common envelope. Fields appear in the order shown. N is the size of the ROS serialized request or response.

| Frame | Payload | Total bytes | Maximum N at 1,470 bytes |
| --- | --- | --- | --- |
| Request | Request ID (8 bytes), Service or Action name hash (4), corresponding type hash (4), serialized request | `30 + N` | 1,440 |
| Response | Original request ID (8 bytes), serialized response | `22 + N` | 1,448 |

After validating the envelope, route requests by both hashes. Process a response only if its ID matches a pending call and its actual source MAC matches that call's selected server. Require the response function code for the pending operation and decode using its recorded type. Carry the complete ROS serialized request or response, including any Goal UUID already present. Apply the same request and response ACKs to all four operations. Test each code pair and discard a response for a different operation even if its ID and source MAC match.

### Radio acknowledgments

Use two distinct function codes in the common envelope, one acknowledging a request and one acknowledging a response. Each ACK carries exactly the original 8-byte request ID, for a payload length of 8 and a total frame size of 22 bytes including CRC. After validating the envelope, stop retries only for a pending transmission whose destination MAC matches the actual ACK source and whose request ID and request/response kind both match. Receiving an ACK never generates another ACK.

The shared core stores each pending ACK key inline (six-byte MAC, eight-byte
ID and direction). Topic and Feedback share a separate table from Service
and Action exchanges. Queue entries without ACK tracking have no key.

Test a delayed request ACK while a response with the same ID is awaiting acknowledgment. Verify that the response remains pending until a response ACK arrives from its destination. Also test a wrong source MAC and a mismatched ID.

## Verification

Configure the same topic for both directions on A and B, with separate local ROS graphs and a simulated radio link. Publish once from an application on A. Verify one application delivery on B and zero topic data transmissions back from B. Then publish the identical payload from an application on B and verify one delivery on A and zero reflections from A.

For application data, send three messages in sequence with a simulated ESP32: one exactly at the reported limit, one a byte over and one smaller. Verify that the first and third each produce one outgoing datagram and that the second produces the error log and no USB transmission.

Follow the Docker and network isolation rules in [TEST.md](../TEST.md). Cover empty subscriptions, topic-name/type hash matching, multiple destinations, scope tag mismatches, CRC failures, round-robin fairness, packet loss, per-entry renewal and expiry, removed subscriptions, peer registration failures, purge, and sender restart. Confirm that omitted entries retain their original deadlines and invalid packets leave learned state untouched. Exercise exact frame-size boundaries, oversized single-topic descriptions, USB receipt errors, capacity limits, and advertisement cycles longer than the configured expiry.

On Humble and Jazzy, build the driver first, then install an independent interface package with a custom message, service and action. Configure both proxy roles through YAML and exercise topic delivery, a service round trip, and action feedback, cancellation and result retrieval over simulated serial. Check local QoS matching and inject wireless loss and queue overflow to verify the delivery rules.

## Service and Action discovery

The driver advertises configured servers while a matching local application
server is visible. It excludes its own proxies and updates the radio when the
set changes. If the driver stalls, the radio continues advertising the last set.

Each server appears in `services` or `actions`. Multiple matching MACs trigger
an error and block new calls until one server remains. Existing calls and
goals stay bound to their original server.

### Local Service proxy availability

For each configured Service client, expose one local proxy server while exactly one matching remote server is live. With zero matches, keep the proxy absent. On conflict, stop admitting calls immediately and report the conflict. Recheck the unique destination when committing each new call for transmission so a stale ROS graph view cannot route it to an ambiguous peer. Discard calls taken while admission is closed.

Keep the ROS service handle alive while previously admitted calls can still return a response. Destroy it when those calls complete or expire if the route is still unavailable. During this interval and ROS discovery propagation, a client may still see the proxy in `wait_for_service()`. Automatically create or reopen the proxy as soon as exactly one match remains.

Test with a local client and simulated advertisements. Check availability after graph convergence at zero and one match. Add a second server during an outstanding call, verify zero new forwards and deliver the original server's response. Check that the proxy disappears while the conflict persists and returns when one advertisement expires. Finally expire the last match and verify withdrawal.

### Service request lifecycle

Before USB submission, the originating Linux driver assigns a distinct bridge request ID to each ROS call, including calls with identical payloads. The response echoes that ID. The driver submits each request once. Dispatch distinct requests asynchronously to the ROS server and let its executor, callback group and QoS govern concurrency and queuing.

Encode the request ID as a 32-bit session ID followed by a 32-bit sequence number, both unsigned and big-endian (8 bytes total). The driver generates a fresh random session ID at startup and increments a single sequence counter across Service and Action calls. Before the counter would wrap, start a new random session for subsequent calls. Pending exchanges retain their original IDs. Retries, ACKs and responses carry the full ID unchanged. Topics and acknowledged Action Feedback share the same ID layout and sequence counter. The ESP32 compares all 8 bytes and can retain its duplicate records across a driver restart without persisting counters or purging peers.

To verify restart handling, retain the peer's duplicate records and reuse a sequence number under a new session ID. The peer must accept the new call exactly once. Inject a delayed ACK and response for the old ID and verify that the new call still waits for its own ACK and response. Exercise the same case at sequence rollover with an earlier call still pending.

Service and Action requests and responses use the original ID for up to
four attempts. Reject a second pending submission with the same destination,
ID and direction as busy. Start each 100 ms ACK interval at transport completion.
Accept a matching ACK during transmission or while the single retry is
queued. Cancel that retry before dispatch. Stop retrying if the queue is
full, the retry waits 100 ms, or two seconds have elapsed since the first
attempt. Test delayed completion, queue contention and late ACKs in both
directions.

After validating the frame, the receiving ESP32 checks for a live duplicate record keyed by source MAC, request ID and request/response kind. On a match, repeat the ACK without queuing another copy, even under load.

The shared ESP-NOW and UDP-NOW receiver groups IDs into aligned blocks of
64 consecutive sequence numbers per source MAC, session and request/response
direction. A bitmap records each ID only after Linux queue admission. A block
expires two seconds after its last newly accepted ID. Duplicates do not extend
its lifetime. Of 128 blocks, the 80% admission rule allows 103 live blocks.
While above 80%, reject new blocks without an ACK. Existing blocks can still
accept unseen IDs when the queue has room. A radio ACK confirms queue
admission. The driver still waits for the ROS response.

Verify mixed Goal, Cancel and GetResult traffic across block boundaries,
out-of-order arrivals, independent sessions, backpressure and block expiry.

On retry exhaustion the ESP32 emits a timeout notification over USB. The
driver logs the missing radio ACK. The ROS exchange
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

Send Feedback and Status only to the peer bound to the Goal UUID.
Feedback uses the same ACK, retry budget, lifespan, supersession and duplicate
window as [Topic data](#topic-data). Separate streams by Action hashes and
Goal UUID (the first 16 bytes after the four-byte CDR encapsulation header).
An ACK confirms admission to the receiving device's Linux queue. It cannot
guarantee a ROS callback before a terminal result. Test concurrent goals,
lost ACKs, duplicate delivery and expiry on both transports.

For best-effort Status, skip goals without a bridge binding and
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
