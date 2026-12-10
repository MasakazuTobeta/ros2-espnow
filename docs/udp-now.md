# UDP-NOW emulator design

Run one Linux UDP-NOW process per virtual ESP32. The driver connects to its
raw pseudoterminal (PTY) for both serial directions. Closing the emulator
exercises the driver's serial disconnect and recovery path. See the
[configuration example](../udp_now/README.md#start-an-emulator).

## Transport modes

| Mode | PTY | UDP datagram |
| --- | --- | --- |
| Spinel | [Spinel over HDLC-Lite](usb-protocol.md) | One complete [ESP-NOW application frame](discovery.md#provisional-wire-format), including sender MAC and CRC |
| Legacy (default) | Shared byte-array serial codec | One unchanged broadcast payload, up to 1,490 bytes |

The Spinel network core implements framing, advertisement scheduling, logical
peer state, queue policy, ACKs, retries and duplicate suppression on Linux and
ESP32. The platform adapter supplies serial I/O, radio events and monotonic
time. The emulator reports synthetic RSSI of −40 dBm. It does not simulate
RF channel isolation, interference, loss or hardware timing.

## Endpoint routing

Only datagrams from an exact configured IPv4 address and port are accepted.
Peer entries must be distinct and exclude the local endpoint. Broadcast fans
out from the bound socket to every listed peer. In Spinel mode, any valid radio
frame from a configured endpoint teaches the emulator the source MAC's return
address. This lets it send an ACK and reply even when the first frame is a
Service or Action request and the sender's first advertisement is still pending.
Unicast uses the learned endpoint. A successful UDP send indicates local
submission. Reliable exchanges still require a peer ACK.

## Spinel implementation limits

The scheduler rotates through the configured descriptors, sending up to 29 per
advertisement to fit a 1,470-byte radio frame. See the [Spinel properties](usb-protocol.md#properties)
for USB field layouts and the [radio format](discovery.md#provisional-wire-format)
for wireless frames.

The emulator supports 20 registered peers, 50 outstanding transmissions and 100
duplicate records. Admission closes above 80% duplicate occupancy. Reliable
transmissions have four total attempts at 100 ms intervals and two seconds of
duplicate retention. The scheduler serves due advertisements, then ACKs, then
ordinary data, with at most four reliable frames before waiting best-effort
data. Paged configuration transfer and the USB session handshake remain open.

The [test suite](../TEST.md#local-validation) exercises legacy broadcast,
Spinel transport and ROS proxy behavior in Docker. Physical validation is
recorded in the [hardware results](../TEST.md#hardware-validation).
