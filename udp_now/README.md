# UDP-NOW development baseline

This executable emulates the firmware currently in the repository. It exposes a raw PTY and transfers the existing driver's byte-array broadcast payload unchanged in UDP datagrams. The real firmware and emulator compile the same C++ serial framing encoder and streaming decoder from `firmware/common/serial_frame.hpp`.

An opt-in Spinel transport also implements the six USB properties, scoped periodic advertisements, MAC endpoint learning and reliable request/response transport for Service and Action operation codes. The [C++ development driver](../bridge_driver/README.md) supplies runtime-typed ROS proxies and basic Action lifecycle handling. See the [target design](../docs/udp-now.md). UDP-NOW currently supports IPv4 endpoints and up to 1,490 payload bytes, matching the current ByteArray interface. UDP transport does not model RF loss, channel interference or hardware timing.

Build with CMake and libyaml-cpp. Start each instance with its own YAML:

```yaml
bind: "127.0.0.1:47001"
peers: ["127.0.0.1:47002", "127.0.0.1:47003"]
```

`udp-now config.yaml` prints its PTY path on stdout and diagnostics on stderr. Configure the driver with `--ros-args -p port:=/dev/pts/N`. Keep the emulator running while the driver uses the PTY. Peer entries must be distinct, exclude the local endpoint and include the sender's exact bound endpoint for incoming UDP traffic to be accepted. Each instance fans out outgoing payloads to all listed peers. Received datagrams are delivered only to the local PTY. A bounded 50-frame output queue drops arrivals when full and logs the event.

Run the driver integration suite in Docker:

```bash
docker build --build-arg ROS_DISTRO=jazzy -t udp-now-test udp_now
docker run --rm --network none -e ROS_LOCALHOST_ONLY=1 \
  -v "$PWD:/src:ro" udp-now-test bash /src/udp_now/test/run.sh
```

The test starts three independent emulator processes and three real driver nodes with separate ROS topic remaps. It sends unique data, every byte value and the payload limit through the normal ROS publishing entry point, checks exactly one delivery per receiving peer during a one-second observation window, checks zero reflected messages at the origin and reverses the sender. Firmware compilation and physical radio interoperability require separate validation.

Validation was run on the working tree based on `a6d9b1d`, using the Docker commands above for Humble and Jazzy with localhost-only ROS discovery and no external test network. The shared codec unit test covers empty, all-byte and maximum-length frames and rejection of oversized serial frames. The driver regression tests cover a ROS port override and an escape sequence arriving one byte at a time. The legacy firmware has also built for ESP32-C3, S3 and C6 with ESP-IDF release-v5.4. Physical radio interoperability remains unverified.


## Spinel transport

Select the new shared C++ network core explicitly:

```yaml
protocol: spinel
mac: "02:00:00:00:00:01"
bind: "127.0.0.1:47001"
peers: ["127.0.0.1:47002"]
```

The PTY uses Spinel over HDLC-Lite with FCS validation. The current Python ROS driver uses the legacy protocol. The Spinel integration test acts as a protocol-level host and exchanges opaque serialized Service and Action bodies. It tests all four request/response pairs through two independent emulator processes. It also tests advertisement JSON, registration readback, request deduplication, invalid configuration rollback and retry-exhaustion notifications.

The provisional single-frame ADVERTISE encoding is enabled (u8), channel (u8), scope (u16 little-endian), then zero or more 9-byte descriptors. Descriptor kind 0 denotes a topic subscription, 1 a Service server and 2 an Action server. Hashes are u32 little-endian. PEERS is a flat array of six-byte MACs. Timeout kind 0 denotes a request and 1 a response. Radio frames retain their big-endian envelope and CRC. RSSI is a synthetic -40 dBm.

Bring-up limits are 20 registered peers, 50 outstanding transmissions, 100 duplicate records with admission closed above 80% occupancy, 100 ms retry spacing, four total attempts and 2 s duplicate retention. These are provisional common test values. This baseline emits at most 29 descriptors per advertisement so the three JSON arrays fit in 1,470 bytes.

The shared core is header-only and builds on Linux. Firmware integration currently shares the legacy codec, with wiring of the new network core to ESP-IDF still pending. Channel metadata is configured and reported but RF channel isolation is not emulated. The scheduler prioritizes due advertisements, ACKs, then ordinary data, with a burst of four reliable data frames before a waiting best-effort frame. Paged configuration transfer and the USB session handshake remain implementation work. Unknown source endpoints are rejected at UDP ingress. Routes are learned from valid discovery packets sent by configured endpoints.

Run the separate [isolated ROS integration suite](../bridge_driver/README.md#isolated-integration-test) to exercise the C++ driver. The protocol-only tests in this directory continue to validate transport independently of ROS proxy behavior.
