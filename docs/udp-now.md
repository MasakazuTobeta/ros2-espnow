# UDP-NOW emulator design

The [development baseline](../udp_now/README.md) implements the current firmware byte-array transport and an opt-in shared Spinel network core. ROS proxy integration and the remaining platform behavior below are tracked in the baseline README.

Run one Linux UDP-NOW process per virtual ESP32, alongside its driver. Allocate a raw pseudoterminal (PTY), report the slave device path for the driver's explicit serial port, and use the master end for the same [Spinel profile](usb-protocol.md) as the firmware. Both serial directions use that single device. Closing the emulator exercises the driver's serial disconnect path.

Each UDP payload contains one complete [ESP-NOW application frame](discovery.md#provisional-wire-format), including the original sender MAC and CRC. Keep HDLC framing on the PTY. Compile the same C++ application sources into the ESP-IDF firmware and the Linux UDP-NOW executable. The shared code owns Spinel/HDLC processing, radio frame encoding and validation, advertisement scheduling, logical peer state, queue policy, ACKs, retries and duplicate suppression.

Select platform I/O at build time. The ESP32 adapter handles USB, ESP-NOW peer operations and radio callbacks. The Linux adapter handles the PTY, UDP endpoints and broadcast fan-out. Both supply received bytes, radio events and monotonic time to the shared code. Keep platform-specific headers and conditional compilation at this boundary. A protocol change is implemented once and exercised through both builds.

Proposed emulator startup YAML for node A:

```yaml
mac: "02:00:00:00:00:01"
bind: "127.0.0.1:47001"
peers: ["127.0.0.1:47002", "127.0.0.1:47003"]
```

For a broadcast, send the same frame once from the bound socket to each configured remote endpoint. This list models radio reachability. Learn a sender MAC's return endpoint from a valid advertisement received from a listed endpoint. For ordinary unicast, require a registered radio peer and send only to its mapped endpoint. A successful UDP send reports local submission. Radio acknowledgment still requires an ACK frame from the peer.

For integration tests, run one driver/emulator pair per container on a Docker internal network with localhost-only ROS discovery and a common domain ID. Check that both peers receive A's advertisement, that a topic subscribed to only by B reaches B alone, and that a Service request receives the expected ACK and response. Compare UDP payloads with firmware frame fixtures byte for byte. See the [isolation and loop checks](../TEST.md).

The emulator learns a MAC-to-UDP return endpoint from every valid frame sent
by a configured peer. A first Service/Action request can therefore receive its
ACK and reply before that sender's advertisement arrives. The ROS driver queues
requests until native/core peer registration completes.
