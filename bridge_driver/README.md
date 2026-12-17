# C++ driver

`bridge_driver` bridges YAML-configured ROS 2 Topics, Services and Actions
through the Spinel USB interface. It loads installed ROS type support at runtime.
Use it with UDP-NOW for hardware-free development or the native ESP32 Spinel
profile for radio bridging. Multi-board validation is recorded in the testing guide.

The driver uses nlohmann/json. UDP-NOW and ESP32 share the cJSON advertisement parser.
Install `nlohmann-json3-dev` alongside `libyaml-cpp-dev` for native Ubuntu builds.
The test image includes both libraries.

## Start

Pass the serial device and bridge configuration file:

```bash
ros2 run bridge_driver driver --ros-args \
  -p port:=/dev/pts/3 -p config_file:=/path/to/bridge.yaml
```

Use the PTY printed by UDP-NOW or the verified hardware device path. Relative
YAML names resolve under the Node namespace and share their wire identity across
namespaces. Install the referenced ROS interface packages on both hosts.
See the [driver reference](../docs/driver.md) for configuration, QoS and lifecycle
behavior.

## USB management

| Service | Standard ROS type | Purpose |
| --- | --- | --- |
| `~/set_bootloader` | `std_srvs/srv/SetBool` | `true` enters BOOT, `false` returns to execution and restores configuration. |
| `~/reload_fleet_key` | `rcl_interfaces/srv/SetParametersAtomically` | Select a [temporary ESP-NOW key](../docs/driver.md#temporary-fleet-key) by file path. |
| `~/get_peer_state` | `std_srvs/srv/Trigger` | Lists [peer RSSI, advertisement age, key status and ACK timeouts](../docs/driver.md#peer-state). |
| `~/get_connection_state` | `std_srvs/srv/Trigger` | Returns JSON in `message`, including port presence, BOOT state and MAC. |

Use the [transport peer services](../docs/driver.md#transport-peers) to list
or edit UDP-NOW endpoints while the driver runs.

Mode switching requires esptool 4.x, configured with `esptool_path`.
Service fields, examples and recovery behavior are in the
[USB service reference](../docs/driver.md#usb-mode-and-connection-services).

## Isolated integration test

Run `pytest` at the repository root after the [test setup](../TEST.md#local-validation).
The [testing guide](../TEST.md) covers the ROS distribution matrix and hardware
checks. Individual container commands are in the
[driver reference](../docs/driver.md#isolated-integration-test).

For site measurements, use the opt-in [latency measurement tool](../docs/latency-measurement.md).
