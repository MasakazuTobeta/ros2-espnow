# UDP-NOW

UDP-NOW emulates one ESP32 on Linux. It prints a virtual serial port (PTY) for
the ROS driver and exchanges application frames with other instances over IPv4
UDP. In Spinel mode it runs the same application loop, serial framing and network
core as the native ESP-NOW firmware.

## Start an emulator

Build from the repository root with CMake, yaml-cpp and cJSON development packages installed (`libyaml-cpp-dev` and `libcjson-dev` on Ubuntu):

```bash
cmake -S udp_now -B .runtime/udp-now/build
cmake --build .runtime/udp-now/build
```

Create `.runtime/udp-now/a.yaml`. Give each instance its own MAC and
bound endpoint. List the other reachable instances under `peers`:

```yaml
protocol: spinel
mac: "02:00:00:00:00:01"
bind: "127.0.0.1:47001"
peers: ["127.0.0.1:47002"]
```

Run `.runtime/udp-now/build/udp-now .runtime/udp-now/a.yaml`. For the second
instance, use a separate YAML file, swap the two endpoints and choose a different MAC.
Keep both processes running. Pass each printed PTY path as the `port` parameter
of its [C++ driver](../bridge_driver/README.md#start). For the legacy
[Python driver](../communication/README.md), omit `protocol` and `mac`.

## Update peers while running

Use the [driver's transport peer services](../docs/driver.md#transport-peers)
to list, add, or remove endpoints through the same PTY. Edits apply to the
running emulator. The startup YAML remains the source for the initial list.

If a new peer has an endpoint allowlist, add this instance there as well.

See the [emulator design](../docs/udp-now.md) for routing and protocol limits.
Run `pytest -k transport` from the repository root after the
[one-time test setup](../TEST.md#local-validation).
