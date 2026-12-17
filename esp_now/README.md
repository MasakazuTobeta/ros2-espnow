# ESP32 firmware

The firmware connects a Linux host to ESP-NOW over USB. The Spinel application shares logic with UDP-NOW and supports both
USB-only validation and native ESP-NOW bridging with the C++ driver. Serial
and radio events wake the application; advertisements and retries retain their
configured timing. See the [scheduling design](../docs/topic-latency.md#event-driven-firmware).

The production target is XIAO ESP32-C6. The harness also supports Core2 V1.1
through its onboard USB-UART bridge. CI builds C3, S3 and C6 with ESP-IDF 5.4.

## Fleet key

The first native build creates a random 32-byte key at
`.runtime/esp_now/fleet.key` in the repository root. All native builds in
this checkout reuse it across chip targets, build directories and
`idf.py fullclean`. Back it up securely before removing `.runtime/`.

For another checkout, securely copy the key to the same location before
building or pass `-D BRIDGE_KEY_FILE=/absolute/path/to/fleet.key` to
[idf.py](../TEST.md#esp32-firmware). Different keys and older plaintext
firmware allow discovery but prevent unicast communication.

Each ESP32 boot restores the embedded key. The driver can load a
[temporary key](../docs/driver.md#temporary-fleet-key) into RAM over USB.

Keep the key, build directory and firmware private. The binary contains
the key. The pytest build matrix uses disposable checkouts with independent
test keys, so use CI artifacts only for testing.

## Build profiles

| Profile | Purpose |
| --- | --- |
| Default | Spinel with native ESP-NOW. Select the target chip explicitly. |
| `sdkconfig.spinel` | Radio-disabled Spinel validation harness. |
| `sdkconfig.spinel` + `sdkconfig.xiao_c6` | XIAO C6 with 4 MB flash and an application heartbeat LED. |
| Add `sdkconfig.esp_now` | Enable native ESP-NOW radio with explicit profiles. |

The native ESP-NOW profile uses station mode without joining an access point.
ESP-NOW exchanges link-layer frames, so the firmware skips TCP/IP stack initialization.
It disables SoftAP, Enterprise Wi-Fi, WPA3-SAE, and OWE to reduce flash usage.
Use a fresh local sdkconfig to apply the profile defaults.

The firmware uses ESP-IDF ROM routines for the radio CRC and Spinel FCS.
UDP-NOW and the driver compute the same checksums in software.

Keep local builds under `.runtime/` and verify the connected device before
flashing. See [TEST.md](../TEST.md#esp32-firmware) for build instructions and
[firmware bring-up](../docs/firmware-bringup.md) for board configuration, USB
mode switching, LED behavior and validation results.
