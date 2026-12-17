# Project TODOs

- [x] Confirm XIAO ESP32-C6 as the production board and ESP-IDF 5.4 as the build version; serial paths remain local configuration.
- [ ] Implement and test serial port discovery using USB descriptions and idle ports.
- [ ] Document the standard development environment and dependency installation procedure.
- [x] Document the [USB profile](docs/usb-protocol.md), [discovery design](docs/discovery.md) and [hardware procedures](docs/firmware-bringup.md).
- [ ] Define branch, commit, and PR conventions.
- [x] Encrypt ESP-NOW unicast traffic with per-pair keys.
- [ ] Authenticate discovery and support individual device credentials.

- [x] Connect the shared Spinel core to ESP-IDF and verify basic native ESP-NOW bridging with up to four XIAO ESP32-C6 boards.
- [ ] Compare hardware and [UDP-NOW](udp_now/README.md) under sustained traffic, loss and queue saturation.
- [x] Apply one configurable PHY policy to broadcast advertisements and unicast traffic, including LR reception/discovery; retain 1 Mbps by default.
- [ ] Parallelize future capacity measurements across independent pairs of idle ESP32s, using as many verified pairs as available to increase repetition counts and reduce elapsed time. Isolate each pair's radio traffic with separate channels and scopes, retain localhost-only ROS, and record pair/device identities and matching firmware/settings. Check RF, USB and CPU contention against serial controls, and report per-pair and aggregate results so variation between boards remains visible.
- [ ] Complete C++ driver configuration management and adversarial reconnect/overload tests before release.
- [ ] Implement and test the [firmware recovery requirements](docs/firmware-bringup.md#recovery-requirements): detect stalled USB output even while the processing loop runs, bound recovery attempts, and restart the ESP32 on unrecoverable stalls or critical resource exhaustion. Define progress deadlines and healthy idle/host-absent states; inject USB stalls and allocation failures and verify reset reasons and resumed operation.
- [ ] Reduce ESP32 power consumption while Collab has not started, including immediately after power-on, wherever this can preserve USB connectivity and avoid host OS errors. Define the Collab-start signal and wake-up conditions before selecting a power-saving mode; retain watchdog coverage and verify USB stability and normal startup on hardware.
- [ ] Expose the latest received RSSI per configured subscription Topic through a driver Service accepting the Topic name and returning RSSI in dBm. Preserve per-packet RSSI from ESP32 to driver (already carried by Spinel RX metadata); cache it with the corresponding Topic without changing ROS message payloads. Define unknown-Topic and no-reception responses, and test updates using UDP-NOW's synthetic RSSI and real hardware.
- [ ] Report received broadcasts from other ESP32s to the driver with source MAC and per-packet RSSI. Maintain an `unordered_map` keyed by MAC with the latest RSSI (dBm) and last-received timestamp; update it on each received broadcast. Provide a Service supporting list/show queries and returning the records as JSON, including an empty list before any reception. Define timestamp format and stale-entry retention, and test repeated updates and multiple senders with UDP-NOW and hardware.
- [ ] Improve sustained Service/Action throughput while preserving bounded duplicate suppression: the two-second reliable-ID cache now has capacity 128, with 103 admitted entries under the 80% rule (roughly 51 new incoming reliable frames/s). See the [Service investigation](docs/service-latency.md#load-isolation).
- [x] Resolve sustained-Service USB response timeouts caused by queued radio sends exceeding the host deadline. Bound unsent host sends to 500 ms with BUSY rejection, prioritize control replies and skip expired unsent host commands. The fresh [Service capacity evaluation](docs/service-capacity.md#hardware-evaluation-2026-12-11) completed all 110 searches and 728 probes without reconnects, resets, allocation failures or history-limit rejection.
