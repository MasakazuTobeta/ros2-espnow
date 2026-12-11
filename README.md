# ros2-espnow

ros2-espnow bridges YAML-configured ROS 2 Topics, Services and Actions between
robots over ESP-NOW. Each Linux host runs a C++ driver connected to an ESP32
over USB. The boards discover peers by broadcast and exchange data by unicast
without a Wi-Fi access point.

| To use the bridge | Start here |
| --- | --- |
| On XIAO ESP32-C6 | Build the native Spinel [firmware profile](esp_now/README.md#build-profiles) and start the [C++ driver](bridge_driver/README.md#start). |
| Without hardware | Run one [UDP-NOW emulator](udp_now/README.md) per virtual board and point each driver at its emulator's serial port. |
| With the legacy byte-array interface | Use the default firmware profile with the [Python driver](communication/README.md). |

Discovery, domain separation and forwarding have been verified with up to four
XIAO ESP32-C6 boards. Sustained load and range remain open. The current release
requires trusted peers because radio traffic is unencrypted and unauthenticated.
See the [hardware results](TEST.md#hardware-validation),
[Topic performance measurements](docs/topic-latency.md#repeated-evaluation-2026-12-11),
[Service performance measurements](docs/service-latency.md) and [trust model](docs/discovery.md#trust-model).

## Getting started

Clone the latest development snapshot with a shallow history.

```bash
git clone --depth 1 --branch develop https://github.com/MasakazuTobeta/ros2-espnow.git
cd ros2-espnow
```

After the [one-time test setup](TEST.md#local-validation), run `pytest` from the
repository root. The hardware-free matrix covers ROS 2 Humble, Iron, Jazzy,
Kilted and Lyrical, plus firmware builds for ESP32-C3, S3 and C6. Idle matching
ESP32 devices can also be tested automatically; read the
[hardware test consent notice](TEST.md#automatic-hardware-tests-and-consent) first.

Keep machine-specific YAML, captures and test logs under the ignored `.runtime/` directory.

See the [testing guide](TEST.md) for firmware builds and validation procedures, the [contributing guide](CONTRIBUTING.md) for design and implementation conventions, and the [project TODOs](TODO.md) for open development tasks.

## Origins and license

The initial driver and firmware come from [SwarmTalk](https://github.com/kasperg3/swarmtalk). Its README identifies the license as MIT. The full license text and copyright notice for the inherited code are pending confirmation.
