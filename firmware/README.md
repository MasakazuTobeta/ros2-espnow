# ESP32 firmware

The firmware forwards data between USB Serial/JTAG and ESP-NOW. The [CI workflow](../.github/workflows/compile.yaml) builds for ESP32-C3, ESP32-S3, and ESP32-C6 with ESP-IDF `release-v5.4`. The tracked [sdkconfig](sdkconfig) selects ESP32-S3. End-to-end board validation for this fork is pending.

## Build and flash

Use the [firmware build instructions](../TEST.md#esp32-firmware) to select the target and build under `.runtime/`. Verify the connected chip and serial port before flashing. From the repository root, with `state` set to the verified target's build configuration directory, run `idf.py -C firmware -B "$state/build" -D SDKCONFIG="$state/sdkconfig" -p PORT flash monitor` with the actual port. Press `Ctrl-]` to leave the monitor.
