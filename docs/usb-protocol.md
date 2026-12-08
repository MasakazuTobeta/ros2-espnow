# Proposed Spinel profile for USB

Design proposal for a Linux host and an ESP32 network coprocessor. Both endpoints would require new firmware/driver protocol support. The host owns ROS discovery policy and routes. The ESP32 owns its radio peer table and transfers complete ESP-NOW datagrams.

## Frames and transactions

Use Spinel over HDLC-Lite on the USB serial byte stream. Use the Spinel header (flag bits 10 binary, interface ID 0, four-bit transaction ID), packed unsigned command and property IDs, and Spinel value encoding. Use the HDLC-Lite delimiter, escaping and FCS on USB. Size the decoded frame buffer for at least 2,048 bytes to fit a 1,470-byte radio datagram and metadata. Count the ESP-NOW packet limit separately. The USB decoder must accept partial reads and multiple frames per read.

The host uses TIDs 1 through 15 and can start with one outstanding request. Replies echo the TID. TID 0 carries unsolicited notifications, including while a request is outstanding. Both sides serialize writes at frame boundaries. A single host reader dispatches notifications and replies.

## Properties

Use the standard Spinel property commands. The following ESP-NOW property names and layouts are proposals. Select experimental property IDs during prototyping and verify allocation before freezing the ABI.

| Property | Operations | Value and effect |
| --- | --- | --- |
| ESPNOW_INFO | GET → IS | Profile version, six-byte local radio MAC, maximum datagram bytes, unicast peer capacity |
| ESPNOW_PEERS | GET, INSERT, REMOVE, SET | List of six-byte unicast MACs. INSERT/REMOVE take one MAC and reply INSERTED/REMOVED after applying it. SET with an empty list purges learned unicast peers and replies IS with the empty list. Preserve the broadcast peer for discovery. |
| ESPNOW_ADVERTISE | GET, SET | Proposed configuration holds an enable flag, scope tag and local descriptors (kind, name hash, type hash). The ESP32 validates and atomically activates the configuration. SET disabled with an empty list purges stored advertisements, resets the cursor and stops periodic TX. |
| ESPNOW_STATS | GET → IS | Current radio channel, TX/RX queue depths, and cumulative counts of radio TX completions (success/failure), radio frames received, and queue drops per direction since ESP32 boot. |
| ESPNOW_STREAM | SET from host, unsolicited IS from ESP32 | TX carries destination MAC and one length-prefixed radio datagram. RX carries actual source MAC, destination MAC, signed RSSI and one length-prefixed datagram. Deliver RX as soon as a frame arrives. |

The host installs advertisement configuration at startup, on changes and after an ESP32 reset. The ESP32 keeps it in RAM and schedules broadcasts independently of USB traffic. An enabled empty list sends presence announcements. Full purge first disables and clears ADVERTISE, then clears PEERS and local learned routes. Acknowledge advertisement purge after pending broadcasts have been cancelled or drained. If a configuration exceeds a USB frame, the upload procedure must support staging before activation.

Use standard LAST_STATUS for errors. A successful STREAM SET returns LAST_STATUS(OK) with its TID after the local ESP-NOW transmit completion callback reports success. Report a local transmit or queue failure with that TID. The callback result describes the local radio operation. Service responses and Action results need their own end-to-end correlation. For v1, serialize radio sends and track whether each send was autonomous or requested by the host. Only a host-requested send completes a USB transaction.

## Reading ESP32 state

The driver can issue a GET on demand or after reconnect. The ESP32 replies with IS for the same property and TID, sampled from its live state. PEERS reports installed radio entries and ADVERTISE reports the active configuration, including whether the 1 Hz task is enabled. A disabled configuration and an enabled empty list have distinct readbacks. INFO and STATS provide device limits and runtime measurements. The Linux driver owns the mapping from remote subscriptions to topic routes and their expiration deadlines.

Each read is independent and side-effect free. Reading leaves queued frames, counters and the advertisement cursor intact. For a descriptor list larger than one USB frame, the readback design must return the entire active list using bounded pages and detect configuration changes between pages. Page encoding remains open.

## Example exchange

| Direction | TID | Message |
| --- | --- | --- |
| Host → ESP32 | 7 | INSERT ESPNOW_PEERS with peer B's MAC |
| ESP32 → host | 0 | IS ESPNOW_STREAM carrying a discovery datagram from C |
| ESP32 → host | 7 | INSERTED ESPNOW_PEERS with B's MAC |
| Host → ESP32 | 8 | SET ESPNOW_STREAM with B's MAC and the datagram |
| ESP32 → host | 8 | IS LAST_STATUS(OK) |

On startup or reset, the ESP32 emits LAST_STATUS with the reset reason and TID 0. On reconnect, the host invalidates pending transactions, reads INFO, verifies the profile version and reconciles PEERS before resuming traffic. Make peer edits idempotent. After a transmit timeout, report delivery as unknown and avoid automatic replay. Establish a fresh synchronized session before reusing an uncertain TID.

## Verification and open details

Use isolated simulated USB peers as described in [TEST.md](../TEST.md). Exercise an RX notification between request and reply, split/coalesced reads, bad FCS, maximum datagrams, full queues, timeout and reset during TX, and repeated 1 Hz broadcasts while USB is idle. Verify that full purge stops advertisements until reconfigured, including empty presence announcements, and that peer-only purge retains the local advertisement configuration. Check GET results after registration, purge, a rejected configuration update, and device reset. Interleave a TID 0 receive event with a GET response and verify that repeated reads do not consume events or reset counters. Specify field widths, status mapping, timeout and session synchronization before implementation.

References: [Spinel command and property definitions](https://github.com/openthread/openthread/blob/main/src/lib/spinel/spinel.h) and [OpenThread HDLC implementation](https://github.com/openthread/openthread/tree/main/src/lib/hdlc).
