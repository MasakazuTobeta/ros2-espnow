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

The Linux emulator and ESP32 use the same Spinel application loop, HDLC codec,
32-frame serial output queue and network core. Each iteration consumes bounded
serial input and radio events, advances the network timers and attempts a
nonblocking write. The platform adapter supplies the clock, wake-up mechanism,
serial I/O and medium-specific routing. Linux waits on PTY and UDP readiness
plus the next network deadline. ESP32 uses task notifications with hardware
completion, watchdog and LED deadlines.

The emulator reports synthetic RSSI of −40 dBm. Native completion, RF channel
isolation, interference and loss depend on the hardware. The legacy profile
uses the existing shared byte-array codec.

The receive path borrows the decoded serial frame and UDP datagram during
dispatch. Frame validation and payload slicing use byte views. The first radio
send and its retries share one immutable frame. A serial output queue owns its
HDLC bytes until the write completes. ROS generic publishers use their own
serialized message buffers.

## Endpoint routing

Only datagrams from an exact configured IPv4 address and port are accepted.
Peer entries must be distinct and exclude the local endpoint. Broadcast fans
out from the bound socket to every listed peer. In Spinel mode, the shared
core checks the envelope and scope before the emulator records the source
MAC's return address. This lets it send an ACK and reply even when the first frame is a
Service or Action request and the sender's first advertisement is still pending.
Unicast uses the learned endpoint. A successful UDP send indicates local
submission. Reliable exchanges still require a peer ACK.

The startup YAML supplies the initial endpoints. Use the [driver transport
peer services](driver.md#transport-peers) to edit the Spinel list at runtime.
The emulator keeps its socket, PTY, and learned routes for retained endpoints.
Removal excludes an endpoint from send and receive immediately and discards
its learned routes and pending transmissions. Added endpoints join broadcast
fan-out and learn routes through discovery. Restart the emulator to change
its bound endpoint, protocol, or MAC.

## Spinel implementation limits

The scheduler rotates through the configured descriptors, sending up to 29 per
advertisement to fit a 1,470-byte radio frame. See the [Spinel properties](usb-protocol.md#properties)
for USB field layouts and the [radio format](discovery.md#provisional-wire-format)
for wireless frames.

Spinel uses the native limit of 19 registered unicast peers, a 50-entry transmit
queue and a 128-entry duplicate cache. Admission closes above 80% duplicate occupancy. Reliable
transmissions have four total attempts at 100 ms intervals and two seconds of
duplicate retention. The scheduler serves due advertisements, then ACKs, then
ordinary data, with at most four reliable frames before waiting best-effort
data. Paged configuration transfer and the USB session handshake remain open.

The [test suite](../TEST.md#local-validation) exercises shared serial
backpressure and deadlines, legacy broadcast, Spinel transport and ROS proxy
behavior in Docker. Physical validation is recorded in the
[hardware results](../TEST.md#hardware-validation).
