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

The shared Spinel loop processes bounded serial and radio batches, updates
timers and drains a 32-frame serial queue. Linux waits on PTY and UDP
readiness or the next timer. ESP32 uses task notifications and also tracks
radio completion, watchdog and LED deadlines.

Decoders borrow input bytes during dispatch. Radio retries share the original
immutable datagram. The serial queue owns each HDLC frame until written.

UDP send completion means local submission. The emulator reports synthetic
RSSI of −40 dBm. Use hardware to evaluate channel isolation and RF loss.

## Endpoint routing

Configure distinct IPv4 address and port pairs. Each instance accepts packets
only from listed endpoints and sends broadcasts to every entry. After frame
and scope validation, it maps the sender MAC to its UDP endpoint for unicast.
This allows a reply to a request arriving before the first advertisement.

Use [transport peer services](driver.md#transport-peers) for runtime edits.
The emulator preserves the socket, PTY and routes for retained peers.
Removal drops the endpoint's routes and queued traffic. New peers join the
next broadcast. A restart reloads the startup YAML.

## Spinel implementation limits

The shared core supports 19 unicast peers. See the radio protocol for
[advertisement size](discovery.md#packet-capacity),
[queue priorities](discovery.md#advertisement-scheduling-and-validation),
[Topic retries](discovery.md#topic-data) and
[Service and Action retries](discovery.md#service-request-lifecycle).
