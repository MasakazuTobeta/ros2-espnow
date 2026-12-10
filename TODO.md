# Project TODOs

- [x] Confirm XIAO ESP32-C6 as the production board and ESP-IDF 5.4 as the build version; serial paths remain local configuration.
- [ ] Implement and test [serial port discovery](communication/README.md#planned-port-discovery) for available bridge devices.
- [ ] Document the standard development environment and dependency installation procedure.
- [x] Document the [USB profile](docs/usb-protocol.md), [discovery design](docs/discovery.md) and [hardware procedures](docs/firmware-bringup.md).
- [ ] Define branch, commit, and PR conventions.
- [ ] Add key-based peer authentication and ESP-NOW traffic encryption in a future release.

- [x] Connect the shared Spinel core to ESP-IDF and verify basic native ESP-NOW bridging with up to four XIAO ESP32-C6 boards.
- [ ] Compare hardware and [UDP-NOW](udp_now/README.md) under sustained traffic, loss and queue saturation.
- [ ] Complete C++ driver configuration management and adversarial reconnect/overload tests before release.
