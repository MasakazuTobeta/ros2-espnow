# ros2-espnow

ros2-espnow is a ROS 2 bridge for exchanging data directly between mobile robots over ESP-NOW. Each robot runs a ROS 2 node on its host computer and connects to an ESP32 over USB. The ESP32 broadcasts to nearby peers without a Wi-Fi access point. Robots can continue using their usual network for other traffic.

The first milestone is a three-robot state exchange. Each robot should receive updates from the other two. If one robot restarts, the remaining pair should keep exchanging updates, and the returning robot should resume automatically. Validation of this behavior is pending.

Operate the first release only in a radio environment where all participating devices are trusted. ESP-NOW traffic is unencrypted, and the bridge accepts requests from discovered peers without authenticating their identity. See the [discovery trust model](docs/discovery.md#trust-model).

## Current interface

| ROS 2 topic | How an application uses it |
| --- | --- |
| `/communication/broadcast` | Publish a byte array for the local ESP32 to broadcast. |
| `/communication/message` | Subscribe to byte arrays received through the local ESP32. |

Both topics use [common_interface/msg/ByteArray](common_interface/msg/ByteArray.msg). The ROS message holds up to 1,490 bytes. The usable wireless payload depends on the ESP-NOW version and packet overhead.

The [Python driver](communication/communication/driver.py) handles serial framing on the host. The [ESP32 firmware](firmware/main/esp_comms.cpp) transfers data between USB and the radio. Applications decide how to interpret messages, which peers take part in a task, and what to do when updates stop.

See the [discovery design draft](docs/discovery.md) for the planned subscription advertisements and unicast destination selection.

The planned first release of Action bridging supports cancellation of a single goal by UUID. Cancel-all and time-based cancellation requests are unsupported. See the [Action cancellation limit](docs/discovery.md#cancellation-limit-in-the-first-release).

The [C++ development driver](bridge_driver/README.md) and [UDP-NOW emulator](udp_now/README.md) exercise the planned Topic, Service and Action bridge without hardware. Both use the Spinel profile. The existing Python driver remains available for legacy firmware.

## Development priorities

- **Receive traffic from multiple peers.** The driver currently reads at most one frame per 100 ms timer callback. The first host-side test will simulate two peers sending at 10 Hz each and measure delivery, backlog, and latency.
- **Recover from disconnects.** Exercise USB disconnects and restarts on three robots. Check that the other two continue exchanging data and that reconnecting does not replay stale messages.
- **Expose a configurable ROS interface.** Planned work includes topic, type, and namespace configuration, plus per-sender diagnostics for received and missing updates.

The required ROS 2 targets are Humble and Jazzy, with compatibility also targeted for Kilted and Lyrical. The current [CI workflow](.github/workflows/compile.yaml) builds firmware for ESP32-C3, S3, and C6. The ROS 2 test matrix and three-board validation are pending.

## Getting started

Clone the latest development snapshot with a shallow history.

```bash
git clone --depth 1 --branch develop https://github.com/MasakazuTobeta/ros2-espnow.git
cd ros2-espnow
```

Run experiments in Docker by default. From the repository root, start a ROS 2 container with the source mounted read-only. This example uses Jazzy. Set `distro=humble` to repeat it on Humble.

```bash
distro=jazzy
docker run --rm -it --network none -e ROS_LOCALHOST_ONLY=1 -v "$PWD:/src:ro" -w /tmp/ws "ros:${distro}-ros-base" bash
```

Inside the container, run the byte-array example, build the bridge packages, and inspect the message type. This check requires no ESP32 or serial device.

```bash
python3 /src/test_standalone_example.py
colcon build --base-paths /src/common_interface /src/communication
source install/setup.bash
ros2 interface show common_interface/msg/ByteArray
```

See the [testing guide](TEST.md) for firmware builds and validation procedures, the [contributing guide](CONTRIBUTING.md) for design and implementation conventions, and the [project TODOs](TODO.md) for open development tasks.

## Origins and license

The initial driver and firmware come from [SwarmTalk](https://github.com/kasperg3/swarmtalk). Its README identifies the license as MIT. The full license text and copyright notice for the inherited code are pending confirmation.
