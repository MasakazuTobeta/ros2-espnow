# ESP32 firmware

The firmware connects a Linux host to ESP-NOW over USB. The default build uses
the legacy byte-array protocol. The opt-in Spinel application shares logic with UDP-NOW and supports both
USB-only validation and native ESP-NOW bridging with the C++ driver. Serial
and radio events wake the application; advertisements and retries retain their
configured timing. See the [scheduling design](../docs/topic-latency.md#event-driven-firmware).

The production target is XIAO ESP32-C6. The harness also supports Core2 V1.1
through its onboard USB-UART bridge. CI builds C3, S3 and C6 with ESP-IDF 5.4.

## Build profiles

| Profile | Purpose |
| --- | --- |
| Default | Legacy firmware. The tracked SDK configuration targets S3. |
| `sdkconfig.spinel` | Radio-disabled Spinel validation harness. |
| `sdkconfig.spinel` + `sdkconfig.xiao_c6` | XIAO C6 with 4 MB flash and an application heartbeat LED. |
| Add `sdkconfig.esp_now` | Enable native ESP-NOW radio. |

Keep local builds under `.runtime/` and verify the connected device before
flashing. See [TEST.md](../TEST.md#esp32-firmware) for build instructions and
[firmware bring-up](../docs/firmware-bringup.md) for board configuration, USB
mode switching, LED behavior and validation results.
