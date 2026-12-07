# ESP32 firmware

The firmware forwards data between USB Serial/JTAG and ESP-NOW. The [CI workflow](../.github/workflows/compile.yaml) builds for ESP32-C3, ESP32-S3, and ESP32-C6 with ESP-IDF `release-v5.4`. The tracked [sdkconfig](sdkconfig) selects ESP32-S3. End-to-end board validation for this fork is pending.

## Build and flash

Activate the ESP-IDF environment and work in `firmware/`. Identify the connected board's chip and serial port. Check that the configured target matches the chip. If it differs, run `idf.py set-target TARGET` with the actual chip target and review the resulting configuration changes. See the [firmware build instructions](../TEST.md#esp32-firmware).

Run `idf.py build` first. When ready to write the board, replace `PORT` with its verified serial device and run `idf.py -p PORT flash monitor`. Press `Ctrl-]` to leave the monitor.
