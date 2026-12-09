# ros2-espnow

ros2-espnow is a ROS 2 bridge for exchanging data directly between mobile robots over ESP-NOW. Each robot runs a ROS 2 node on its host computer and connects to an ESP32 over USB. The ESP32 broadcasts to nearby peers without a Wi-Fi access point. Robots can continue using their usual network for other traffic.

The first milestone is a three-robot state exchange. Each robot should receive updates from the other two. If one robot restarts, the remaining pair should keep exchanging updates, and the returning robot should resume automatically. Validation of this behavior is pending.

Operate the first release only in a radio environment where all participating devices are trusted. ESP-NOW traffic is unencrypted, and the bridge accepts requests from discovered peers without authenticating their identity. See the [discovery trust model](docs/discovery.md#trust-model).

## Bridge implementations

The [C++ driver](bridge_driver/README.md) bridges YAML-configured ROS 2 Topics, Services and Actions using runtime type support. The [UDP-NOW emulator](udp_now/README.md) provides the Spinel serial interface through a Linux PTY and carries the radio frames over UDP. It supports development and integration testing before ESP32 cross-testing. Action cancellation supports one goal UUID per request. See the [discovery and routing design](docs/discovery.md).

The current [ESP32 firmware](firmware/README.md) and [Python driver](communication/README.md) use the legacy byte-array protocol. Applications publish to `/communication/broadcast` and receive on `/communication/message` using [ByteArray](common_interface/msg/ByteArray.msg). Connecting the C++ driver to real hardware requires the planned ESP-IDF Spinel adapter.

The [ROS CI matrix](.github/workflows/udp-now.yaml) covers Humble, Iron, Jazzy, Kilted and Lyrical. The [firmware workflow](.github/workflows/compile.yaml) builds for ESP32-C3, S3 and C6.

## Getting started

Clone the latest development snapshot with a shallow history.

```bash
git clone --depth 1 --branch develop https://github.com/MasakazuTobeta/ros2-espnow.git
cd ros2-espnow
```

Run `pytest` from the repository root for the complete hardware-free matrix after the [one-time test setup](TEST.md#local-validation).

Run the hardware-free Topic, Service and Action integration test from the repository root. The test uses two Docker containers on an internal network with localhost-only ROS discovery in each container.

```bash
distro=jazzy
docker build --build-arg ROS_DISTRO="$distro" -f bridge_driver/test/Dockerfile -t "udp-now-proxy:$distro" .
bash bridge_driver/test/run-isolated.sh "udp-now-proxy:$distro"
```

Repeat with `distro=humble` for Humble. Keep machine-specific YAML, captures and test logs under the ignored `.runtime/` directory.

See the [testing guide](TEST.md) for firmware builds and validation procedures, the [contributing guide](CONTRIBUTING.md) for design and implementation conventions, and the [project TODOs](TODO.md) for open development tasks.

## Origins and license

The initial driver and firmware come from [SwarmTalk](https://github.com/kasperg3/swarmtalk). Its README identifies the license as MIT. The full license text and copyright notice for the inherited code are pending confirmation.
