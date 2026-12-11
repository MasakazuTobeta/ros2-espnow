# Spinel profile for USB

First-release design for a Linux host and an ESP32 network coprocessor. The C++ driver, UDP-NOW and opt-in ESP32 Spinel application implement a development subset; see the [driver status](driver.md#remaining-work). The host owns ROS discovery policy and routes. The ESP32 owns its radio peer table and transfers complete ESP-NOW datagrams.

## Frames and transactions

Use Spinel over HDLC-Lite on the USB serial byte stream. Use the Spinel header (flag bits 10 binary, interface ID 0, four-bit transaction ID), packed unsigned command and property IDs, and Spinel value encoding. Use the HDLC-Lite delimiter, escaping and FCS on USB. Size the decoded frame buffer for at least 2,048 bytes to fit a 1,470-byte radio datagram and metadata. Count the ESP-NOW packet limit separately. The USB decoder must accept partial reads and multiple frames per read.

The host uses TIDs 1 through 15 with one outstanding request at a time. Replies echo the TID. TID 0 carries unsolicited notifications, including while a request is outstanding. Both sides serialize writes at frame boundaries. A single host reader dispatches notifications and replies.

The ESP32 serial output queue is bounded to 32 frames. Reserve one slot for
the single outstanding transaction's nonzero-TID reply, so unsolicited receive
traffic cannot consume its storage. Finish a partially written frame, then send
the transaction reply before queued notifications. Preserve notification FIFO
order. Reject new unsolicited notifications when their 31 slots are occupied;
reliable radio admission must continue withholding ACK when forwarding fails.
Test notification saturation followed by a control reply, partial writes and
recovery after draining. This changes queue admission only, with no wire-format
or host timeout changes.
UDP-NOW applies the same reservation to its 50-frame serial queue in Spinel mode.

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
| ESPNOW_PEERS | 2000001 | GET, INSERT, REMOVE, SET | GET returns the unicast MAC list. INSERT/REMOVE take one MAC and reply INSERTED/REMOVED after application. SET with an empty list purges unicast peers and preserves the broadcast peer. |
| ESPNOW_ADVERTISE | 2000002 | GET, SET | Enabled flag (bool), channel (u8), scope tag (u16), descriptors. Each descriptor contains kind (u8), name hash (u32) and type hash (u32). Disabling with an empty list clears descriptors and resets the cursor. |
| ESPNOW_STATS | 2000003 | GET → IS | Channel (u8), TX and RX queue depths (u16 each), then five u32 counters since boot: TX successes, TX failures, RX frames, TX drops and RX drops. |
| ESPNOW_STREAM | 2000004 | SET for TX, unsolicited IS for RX | TX carries destination MAC, byte length (u16) and datagram. RX carries actual source MAC, destination MAC, RSSI (i8), byte length (u16) and datagram. |
| ESPNOW_ACK_TIMEOUT | 2000005 | Unsolicited IS | Destination MAC, original bridge request ID (8 bytes unchanged), request/response kind (u8). |

The host installs advertisement configuration at startup, on changes and after an ESP32 reset. The ESP32 applies the [domain-derived channel](discovery.md#scope-and-expiration) to its Wi-Fi radio before enabling advertisements or forwarding data. Report a channel configuration failure to the driver. The ESP32 keeps the active configuration in RAM and schedules broadcasts independently of USB traffic. An enabled empty list sends presence announcements. Full purge first disables and clears ADVERTISE, then clears PEERS and local learned routes. Acknowledge advertisement purge after pending broadcasts have been cancelled or drained. Apply a configuration that fits in one frame with one SET. Stage larger uploads and activate only after validating the complete configuration. Discard an interrupted upload and keep the previously active configuration running while the ESP32 remains powered.

Use LAST_STATUS(INVALID_ARGUMENT) for invalid field values, UNIMPLEMENTED for an unsupported operation, NOMEM for insufficient storage and BUSY for temporary congestion. A successful STREAM SET returns LAST_STATUS(OK) with its TID after the local ESP-NOW transmit completion callback reports success. Report a local transmit or queue failure with that TID. The callback result describes the local radio operation. The Spinel TID identifies the local USB transaction. Service and Action exchanges carry a driver-assigned request ID inside the datagram for [radio acknowledgments and response correlation](discovery.md#service-request-lifecycle). For v1, serialize radio sends and track whether each send was autonomous or requested by the host. Only a host-requested send completes a USB transaction.

After exhausting radio retries for a Service or Action request or response, the ESP32 sends an unsolicited TID 0 notification containing the destination MAC, the full 8-byte request ID and the request/response kind. This reports an unconfirmed radio ACK independently of the original USB transaction.

## Reading ESP32 state

The driver can issue a GET on demand or after reconnect. The ESP32 replies with IS for the same property and TID, sampled from its live state. PEERS reports installed radio entries and ADVERTISE reports the active configuration, including whether the 1 Hz task is enabled. A disabled configuration and an enabled empty list have distinct readbacks. INFO and STATS provide device limits and runtime measurements. The Linux driver owns the mapping from remote subscriptions to topic routes and their expiration deadlines.

Each read is independent and side-effect free. Reading leaves queued frames, counters and the advertisement cursor intact. For a descriptor list larger than one USB frame, the readback design must return the entire active list using bounded pages and detect configuration changes between pages. Tag each page with the active configuration generation. Restart readback from the first page if the generation changes.

## Example exchange

| Direction | TID | Message |
| --- | --- | --- |
| Host → ESP32 | 7 | INSERT ESPNOW_PEERS with peer B's MAC |
| ESP32 → host | 0 | IS ESPNOW_STREAM carrying a discovery datagram from C |
| ESP32 → host | 7 | INSERTED ESPNOW_PEERS with B's MAC |
| Host → ESP32 | 8 | SET ESPNOW_STREAM with B's MAC and the datagram |
| ESP32 → host | 8 | IS LAST_STATUS(OK) |

On startup or reset, the ESP32 emits LAST_STATUS with the reset reason and TID 0. On reconnect, the host invalidates pending transactions, establishes a fresh session, checks the profile version and local radio MAC through INFO, reapplies the current in-memory configuration and reconciles PEERS. Rediscover routes before resuming wireless forwarding. Apply the [local disconnect rules](discovery.md#local-usb-disconnect-or-esp32-reset) to old goals. Make peer edits idempotent. On a USB request timeout, suspend forwarding. A data send has unknown delivery and must not be replayed automatically. Establish a fresh synchronized session before reusing an uncertain TID.

## Verification and open details

Use isolated simulated USB peers as described in [TEST.md](../TEST.md). Exercise an RX notification between request and reply, split/coalesced reads, bad FCS, maximum datagrams, full queues, timeout and reset during TX, and repeated 1 Hz broadcasts while USB is idle. Verify that full purge stops advertisements until reconfigured, including empty presence announcements, and that peer-only purge retains the local advertisement configuration. Check GET results after registration, purge, a rejected configuration update, and device reset. Interleave a TID 0 receive event with a GET response and verify that repeated reads do not consume events or reset counters. Interrupt a staged upload, change configuration during paged readback, and inject a stale reply during reconnection. Verify that the active configuration survives the interrupted upload, the host retries the readback, and the old reply cannot complete a new request. Page encoding, the session synchronization handshake and timeout values remain to be specified before freezing the ABI.

References: [Spinel command and property definitions](https://github.com/openthread/openthread/blob/main/src/lib/spinel/spinel.h) and [OpenThread HDLC implementation](https://github.com/openthread/openthread/tree/main/src/lib/hdlc).
