# Spinel profile for USB

First-release design for a Linux host and an ESP32 network coprocessor. The C++ driver, UDP-NOW and opt-in ESP32 Spinel application implement a development subset; see the [driver status](driver.md#remaining-work). The host owns local ROS graph/proxy policy. The ESP32 owns wireless discovery, destination selection, route leases and radio peer registration.

## Frames and transactions

Use Spinel over HDLC-Lite on the USB serial byte stream. Use the Spinel header (flag bits 10 binary, interface ID 0, four-bit transaction ID), packed unsigned command and property IDs, and Spinel value encoding. Use the HDLC-Lite delimiter, escaping and FCS on USB. Size the decoded frame buffer for at least 2,048 bytes to fit a 1,470-byte radio datagram and metadata. Count the ESP-NOW packet limit separately. The USB decoder must accept partial reads and multiple frames per read.

The host uses TIDs 1 through 15 with one outstanding request at a time. Replies echo the TID. TID 0 carries unsolicited notifications, including while a request is outstanding. Both sides serialize writes at frame boundaries. A single host reader dispatches notifications and replies.

ESP32 and UDP-NOW share a 32-frame Spinel serial output queue. Reserve one slot for
the single outstanding transaction's nonzero-TID reply, so unsolicited receive
traffic cannot consume its storage. Finish a partially written frame, then send
the transaction reply before queued notifications. Preserve notification FIFO
order. Reject new unsolicited notifications when their 31 slots are occupied;
reliable radio admission must continue withholding ACK when forwarding fails.
Test notification saturation followed by a control reply, partial writes and
recovery after draining. This changes queue admission only, with no wire-format
or host timeout changes.

A host-requested radio send may wait in the ESP queue for at most 500 ms. If it
has not started, remove it and its queued retries and return LAST_STATUS(BUSY).
It must never transmit later after that rejection. This bounds queue starvation
under ACK-priority traffic while retaining the agreed radio priority order.
The native radio adapter separately bounds an in-flight send to one second;
control-reply priority leaves margin within the driver's two-second USB deadline.
The driver also rejects expired commands before their first serial byte is sent
and immediately advances to the next queued command. An unsent, expired command
must not occupy the active USB transaction until its timeout.

## Properties

Use standard Spinel property commands and value encoding. The IDs below are provisional experimental assignments. MAC addresses occupy six bytes. STREAM preserves every byte of the embedded radio datagram, including its CRC.

| Property | ID | Operations | Fields in wire order and behavior |
| --- | ---: | --- | --- |
| ESPNOW_INFO | 2000000 | GET → IS | Profile version (u16), local MAC, maximum radio datagram bytes (u16), unicast peer capacity (u16). |
| ESPNOW_PEERS | 2000001 | GET, INSERT, REMOVE, SET | Legacy/diagnostic access; normal routing is ESP-owned. GET returns the unicast MAC list. INSERT/REMOVE take one MAC and reply INSERTED/REMOVED after application. SET with an empty list purges unicast peers and preserves the broadcast peer. |
| ESPNOW_ADVERTISE | 2000002 | GET, SET | Enabled flag (bool), channel (u8), scope tag (u16), descriptors. Each descriptor contains kind (u8), name hash (u32) and type hash (u32). Disabling with an empty list clears descriptors and resets the cursor. |
| ESPNOW_STATS | 2000003 | GET → IS | Channel (u8), TX and RX queue depths (u16 each), then five u32 counters since boot: TX successes, TX failures, RX frames, TX drops and RX drops. |
| ESPNOW_STREAM | 2000004 | SET for TX, unsolicited IS for RX | TX carries destination MAC, byte length (u16) and datagram. RX carries actual source MAC, destination MAC, RSSI (i8), byte length (u16) and datagram. |
| ESPNOW_ACK_TIMEOUT | 2000005 | Unsolicited IS | Destination MAC, original bridge request ID (8 bytes unchanged), request/response kind (u8). |
| ESPNOW_ROUTED_STREAM | 2000006 | GET, SET, unsolicited IS | GET returns encoding version (u8, 4). TX: ESP-issued handle (u32; zero requests discovery), datagram length (u16), radio datagram. Routed RX: source handle (u32), then the legacy STREAM RX fields. |
| ESPNOW_DISCOVERY_CONFIG | 2000007 | GET, SET | Advertisement lease (positive u32 milliseconds), routed-RX notifications (bool). The driver installs this after route purge. |
| ESPNOW_ROUTE_SELECTED | 2000008 | Unsolicited IS | Request ID (8 bytes), selected MAC, issued handle (u32), operation (u16). Emitted before admitting a newly routed Service or SendGoal transmission. |
| ESPNOW_ROUTES | 2000009 | GET → IS, empty SET | GET request: kind (u8), name hash (u32 BE), type hash (u32 BE). Reply: count (u8), then MAC, issued handle (u32), remaining route lease (u32 ms) per recipient. Empty SET purges learned routes, contexts and unicast peers, preserving RX encoding and local advertisements. |
| ESPNOW_ROUTE_EXPIRED | 2000010 | Unsolicited IS | Invalidated handle (u32), peer MAC. Removes only that generation from Linux's read-only context cache. |
| ESPNOW_PHY_RATE | 2000012 | GET, SET | Common broadcast/unicast PHY policy in integer kbps (u32 LE), default 1000. Accept 250, 500, 1000, 2000, 5500, 6000, 9000, 11000, 12000, 18000 or 24000. |
| ESPNOW_FLEET_KEY | 2000014 | GET, SET | Native only. GET returns one byte (0 embedded, 1 RAM override). SET accepts exactly 32 raw bytes and returns LAST_STATUS only. |
| ESPNOW_PEER_STATE | 2000015 | GET → IS | Empty request. Repeated 16-byte records in MAC order. Each contains MAC (6 bytes), last advertisement RSSI (i8 dBm), key verdict (u8, 0 unknown, 1 matched, 2 mismatched), advertisement age (u32 LE ms), ACK timeouts (u32 LE). |

A key change requires an idle radio. Reject pending transmissions or retries
with BUSY. Remove peers, invalidate routes and clear replay history before
installing the new key. Advertisements resume discovery. Verify that a reboot
restores the embedded key and that neither GET nor SET echoes key bytes.

The optional transport peer property `2000013` uses six-byte endpoints: four
IPv4 octets followed by a big-endian port. A GET with an empty payload starts
a listing. The reply contains the list revision (u32 LE), total endpoints
(u32 LE), and up to 128 endpoints. Subsequent GET requests carry the revision
and endpoint offset (both u32 LE). A revision mismatch returns BUSY.
SET carries a one-byte operation (1 add, 2 remove) followed by one endpoint
and returns LAST_STATUS. Adding an existing endpoint or removing an absent
endpoint succeeds. Without this optional capability, both commands return
UNIMPLEMENTED.

The rate property selects LR at 250/500 kbps, 802.11b long-preamble rates at
1000/2000/5500/11000, and 802.11g at the remaining rates. Native firmware enables
LR reception alongside its normal protocols at boot. Both endpoints need
LR-capable, LR-enabled firmware to receive LR data; matching TX rates are not
required. The same policy applies to broadcast advertisements, unicast data,
Service/Action ACKs and retries, and later discovered peers. Broadcast and
existing unicast peers are updated in one transaction, including with zero
learned unicast peers.

SET returns BUSY while a radio send is in flight. Validate before changing SDK
state. On SDK failure restore every peer's previous rate, including broadcast;
an inability to restore a consistent policy is fatal and must restart the native application.
Reply IS only after successful application, otherwise report failure and retain
the old GET value. Route purge preserves the policy; reboot restores 1000 kbps.
UDP-NOW validates/stores the same policy without simulating modulation or airtime.
Common rate control requires updated host and firmware/emulator. The earlier
unicast-only experiment used property 2000011; it is now rejected. The new ID
prevents old firmware from acknowledging a policy that leaves broadcast unchanged.
The receive layout is unchanged.

The driver submits each Topic once, with handle zero. The ESP resolves the Topic
name/type hashes against its own learned subscription table and shares one
immutable datagram across destination queue entries. No matching subscription
means a successful no-op. Validate the frame and reserve capacity for every
recipient before enqueueing any transmission. Count queue capacity per recipient,
not per USB command. Reject congestion atomically with BUSY. Acknowledged
Topics retain the same immutable datagram for each recipient's pending retries.

A new Service request or SendGoal also uses handle zero. The ESP selects the
unique live matching server, rejects zero/multiple matches, and sends
ROUTE_SELECTED before radio submission. The driver uses this observation for
request/Goal correlation, even if its ROS availability cache was stale. Responses,
Feedback, Status, CancelGoal and GetResult use an ESP-issued handle associated
with the existing exchange. The ESP resolves and validates that handle; Linux
never supplies a destination MAC. Peer removal invalidates the handle, and a
later peer registration receives a fresh handle.

Each initial Topic send has a 500 ms queue-start deadline per recipient. Due
advertisements and ACKs retain priority between unicasts. Complete the single USB
transaction after every recipient finishes or expires: OK if all succeed,
FAILURE if a local send fails, or BUSY if any queued recipient expires. BUSY takes
precedence. The driver does not replay the full batch. The ESP handles
[Topic ACKs and retries](discovery.md#topic-data) per recipient after the
initial attempts.

For a finite-lifespan acknowledged Topic or Feedback sample, append the one-byte retry interval
and the four-byte remaining lifespan in milliseconds, little-endian, after the
routed datagram. The datagram length excludes the trailer. The driver encodes
the remaining lifetime immediately before the first USB write. The ESP starts
that budget when it accepts the command and skips expired queued attempts.
This extension needs an updated sender-side driver and ESP or UDP-NOW.

Upgrade the C++ driver, ESP firmware and UDP-NOW together for routed encoding 4.
The driver refuses forwarding with older routed encodings and never falls back
to Linux MAC selection. Version 4 adds acknowledged Feedback using the Topic retry trailer.
Upgrade both ends before sending Feedback.
Legacy STREAM remains available for older hosts and explicit low-level tests.
The legacy PEERS purge resets routed-RX mode for old hosts. The current driver
uses ROUTES purge, which preserves encoding so discovery can resume autonomously.


The host installs advertisement configuration at startup, on changes and after an ESP32 reset. The ESP32 applies the [domain-derived channel](discovery.md#scope-and-expiration) to its Wi-Fi radio before enabling advertisements or forwarding data. Report a channel configuration failure to the driver. The ESP32 keeps the active configuration in RAM and schedules broadcasts independently of USB traffic. An enabled empty list sends presence announcements. Full purge first disables and clears ADVERTISE, then purges ROUTES and the associated unicast peers. Acknowledge advertisement purge after pending broadcasts have been cancelled or drained. Apply a configuration that fits in one frame with one SET. Stage larger uploads and activate only after validating the complete configuration. Discard an interrupted upload and keep the previously active configuration running while the ESP32 remains powered.

Use LAST_STATUS(INVALID_ARGUMENT) for invalid field values, UNIMPLEMENTED for an unsupported operation, NOMEM for insufficient storage and BUSY for temporary congestion. A successful STREAM SET returns LAST_STATUS(OK) with its TID after the local ESP-NOW transmit completion callback reports success. Report a local transmit or queue failure with that TID. The callback result describes the local radio operation. The Spinel TID identifies the local USB transaction. Service and Action exchanges carry a driver-assigned request ID inside the datagram for [radio acknowledgments and response correlation](discovery.md#service-request-lifecycle). Serialize radio sends and track whether each send was autonomous or requested by the host. Only a host-requested send completes a USB transaction.

After exhausting radio retries for a Service or Action request or response, the ESP32 sends an unsolicited TID 0 notification containing the destination MAC, the full 8-byte request ID and the request/response kind. This reports an unconfirmed radio ACK independently of the original USB transaction.

## Reading ESP32 state

The driver can issue a GET on demand or after reconnect. The ESP32 replies with IS for the same property and TID, sampled from its live state. PEERS reports installed radio entries and ADVERTISE reports the active configuration, including whether the 1 Hz task is enabled. A disabled configuration and an enabled empty list have distinct readbacks. INFO and STATS provide device limits and runtime measurements. The ESP owns the mapping from remote subscriptions to recipients and their expiration deadlines. Linux may query a read-only view; query results never transfer routing authority to Linux.

Each read is independent and side-effect free. Reading leaves queued frames, counters and the advertisement cursor intact. For a descriptor list larger than one USB frame, the readback design must return the entire active list using bounded pages and detect configuration changes between pages. Tag each page with the active configuration generation. Restart readback from the first page if the generation changes.

## Example exchange

| Direction | TID | Message |
| --- | --- | --- |
| ESP32 → host | 0 | IS ESPNOW_ROUTED_STREAM carrying a discovery datagram and ESP-issued source handle |
| Host → ESP32 | 7 | SET ESPNOW_ROUTED_STREAM with handle zero and a Topic datagram, without destination MACs |
| ESP32 → host | 0 | IS ESPNOW_ROUTED_STREAM carrying incoming data while the send is outstanding |
| ESP32 → host | 7 | IS LAST_STATUS(OK) after all selected local transmissions complete |
| Host → ESP32 | 8 | GET ESPNOW_ROUTES for one Topic hash pair |
| ESP32 → host | 8 | IS ESPNOW_ROUTES reporting live recipients and their remaining leases |

On startup or reset, the ESP32 emits LAST_STATUS with the reset reason and TID 0. On reconnect, the host invalidates pending transactions, establishes a fresh session, checks the profile version and local radio MAC through INFO, reapplies the current in-memory configuration and requests route purge. The ESP rediscovers peers and routes autonomously before wireless forwarding resumes. Apply the [local disconnect rules](discovery.md#local-usb-disconnect-or-esp32-reset) to old goals. Make peer edits idempotent. On a USB request timeout, suspend forwarding. A data send has unknown delivery and must not be replayed automatically. Establish a fresh synchronized session before reusing an uncertain TID.

## Verification and open details

Use isolated simulated USB peers as described in [TEST.md](../TEST.md). Exercise an RX notification between request and reply, split/coalesced reads, bad FCS, maximum datagrams, full queues, timeout and reset during TX, and repeated 1 Hz broadcasts while USB is idle. Verify that full purge stops advertisements until reconfigured, including empty presence announcements, and that peer-only purge retains the local advertisement configuration. Check GET results after registration, purge, a rejected configuration update, and device reset. Interleave a TID 0 receive event with a GET response and verify that repeated reads do not consume events or reset counters. Interrupt a staged upload, change configuration during paged readback, and inject a stale reply during reconnection. Verify that the active configuration survives the interrupted upload, the host retries the readback, and the old reply cannot complete a new request. Page encoding, the session synchronization handshake and timeout values remain to be specified before freezing the ABI.

References: [Spinel command and property definitions](https://github.com/openthread/openthread/blob/main/src/lib/spinel/spinel.h) and [OpenThread HDLC implementation](https://github.com/openthread/openthread/tree/main/src/lib/hdlc).
