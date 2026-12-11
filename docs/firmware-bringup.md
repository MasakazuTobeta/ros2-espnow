# ESP32 firmware bring-up

The production target is XIAO ESP32-C6. Core2 V1.1 provides an ESP32/UART
single-board development target. The default legacy entry point is
`esp_now/main/esp_comms.cpp`. The opt-in Spinel harness uses
`esp_now/main/spinel_bridge.cpp` and shares `NetworkCore` with UDP-NOW.
Its optional native ESP-NOW adapter is `esp_now/main/radio_adapter.hpp`. Radio callbacks
hand data to bounded nonblocking queues before application processing.

Use the [firmware build instructions](../TEST.md#esp32-firmware) and verify
the chip and serial device before flashing. Keep builds, device mappings,
backups and experiment evidence under `.runtime/`.

## Radio-disabled Spinel harness

Select `CONFIG_BRIDGE_SPINEL=y` using `sdkconfig.spinel` to build the initial
single-board harness in `main/spinel_bridge.cpp`. It shares the HDLC decoder
and NetworkCore with UDP-NOW. `SOC_USB_SERIAL_JTAG_SUPPORTED` selects the
transport at compile time. ESP32 uses UART0 at 115200 baud, 8N1. C3, S3 and C6
use USB Serial/JTAG. UART0 explicitly routes TX to GPIO1 and RX to GPIO3 through the onboard
USB serial bridge on Core2. No additional wiring is required.

This harness does not initialize Wi-Fi. Every radio submission returns failure.
It supports local Spinel configuration and state queries, but cannot validate
wireless delivery or report a successful transmission. The legacy firmware
remains the default. Switching protocols requires matching host configuration.

Run with a clean, target-specific SDK configuration, following TEST.md. Add
`-D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.spinel"` before `set-target`
and `build`. The overlay disables application and bootloader console output
and increases the main task stack for the shared C++ core. ROM boot bytes can
still appear on UART at reset. Hosts must discard input until valid HDLC/FCS.
The UART/USB output queue holds up to 32 encoded frames and writes incrementally
without blocking the main loop. Reopening a serial port without resetting the board preserves firmware
state. DTR/RTS control or power cycling can reset the board. The host must explicitly replay or purge configuration as needed.

After verifying the port and flashing this harness, run the opt-in hardware
checks from the repository root in a container containing pytest and pyserial:

```bash
docker run --rm --network none --device /dev/ttyACM3:/dev/ttyACM3 \
  -e BRIDGE_TEST_PORT=/dev/ttyACM3 -v "$PWD:/src:ro" \
  udp-now-test:jazzy python3 -m pytest -q -o cache_dir=/tmp/pytest-cache \
  /src/esp_now/test/hardware_spinel.py
```

Replace the example port with the verified device. On XIAO C6, append
`-k 'not core2'` to exclude the Core2-specific reset test. These tests edit and purge
local configuration. They are explicitly selected and require BRIDGE_TEST_PORT.
The root hardware-free suite continues to run without accessing serial devices.

The native adapter connects ESP-NOW callbacks through bounded nonblocking
queues and applies channel and peer changes before acknowledging configuration.
It keeps radio admission and completion separate. Basic Topic, Service and
Action operation has been verified with up to four XIAO ESP32-C6 boards; see
[TEST.md](../TEST.md#hardware-validation). RF stress remains unvalidated.

## Core2 experiment findings (2026-12-10)

The original ESP32 build failed to link USB Serial/JTAG symbols. The opt-in
harness built for ESP32, C3, S3 and C6. On Core2, merely installing the UART
driver produced no USB response with the console disabled. Explicitly setting
UART0 TX/RX to GPIO1/GPIO3 resolved this. Identity queries also succeeded with
the host's default DTR/RTS settings after the pin fix. Reopening the Core2 port
with the test control-line sequence reset the board and cleared configuration.
The driver must replay configuration after reconnection. The opt-in reset test
checks this observed Core2 behavior and is specific to its USB serial adapter.

Seven opt-in USB tests passed, including 100 consecutive identity queries,
configuration readback and atomic rejection, peer registration/removal/purge,
HDLC overflow/FCS recovery, request validation, radio failure/retry expiry and
control-line reset. The hardware-free root suite passed all 14 cases. The three
firmware cases also passed with the additional Spinel builds enabled.

The full 16 MB original flash was backed up locally before flashing. The Core2
now runs the radio-disabled harness. Core2 wireless delivery remains untested.
The production XIAO C6 USB and native radio results are recorded below and in
[TEST.md](../TEST.md#hardware-validation). The harness remains opt-in.

## XIAO ESP32-C6 application LED

Add `sdkconfig.xiao_c6` after `sdkconfig.spinel` in SDKCONFIG_DEFAULTS when
building for XIAO ESP32-C6. This profile selects 4 MB flash and enables
`CONFIG_BRIDGE_XIAO_C6_LED`. The board's active-low user LED is on GPIO15,
according to the [board documentation](https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/)
and [RIOT pin configuration](https://guides.riot-os.org/boards/seeedstudio-xiao-esp32c6/).

The application turns the LED on when app_main starts. Every 500 ms the
communication loop toggles the current LED state. Each radio TX completion
or RX callback also toggles the current state immediately. A short critical
section covers both the state change and GPIO write. Without radio traffic, a repeating one-second blink indicates
that the application loop is running. Both unicast and broadcast events toggle the same LED. A failed TX completion
also counts as activity. Every event writes its own toggle, even during a burst.
There is no event hold timer or scheduled revert. The initial level is on. The communication loop drives the heartbeat, while
radio callbacks can toggle the LED independently. USB/peer connectivity and radio delivery must still be
checked through Spinel. The ROM bootloader has no application heartbeat, and
its LED pin state is outside this firmware's control. LED appearance alone
cannot conclusively identify bootloader mode.

The LED option defaults to disabled and is selectable only for the C6 Spinel
build. Core2 and generic C3/S3/C6 builds retain their existing GPIO configuration.
Verify the profile by building for C6, querying Spinel over USB, and observing
several complete LED cycles on hardware. A host cannot directly verify the
visible light without additional measurement hardware.

## XIAO ESP32-C6 USB bring-up (2026-12-10)

On the first production board, the 4 MB original flash was backed up and the
radio-disabled Spinel firmware with the XIAO LED profile was flashed and
hash-verified. After entering download mode with BOOT, esptool's RTS reset
left the board in download mode. Hub port OFF/ON caused USB re-enumeration
but the ROM bootloader still responded. Physical USB disconnection and
reconnection with BOOT released started the application successfully.

Six USB tests passed on C6, covering identity and 100 repeated queries,
configuration readback/atomic rejection, peer registration/removal/purge,
malformed HDLC/FCS and overflow recovery, invalid requests, and simulated
radio submission failure with retry expiry. The Core2-specific reset test was
excluded. Radio operation remains
disabled in this harness. Evidence is stored locally under `.runtime/`.

## USB boot/run switching (validated on 2026-12-10)

On XIAO ESP32-C6 with the Spinel harness running, USB-only round trips work.
ESP-IDF release-v5.4's esptool 4.14.0 completed four consecutive round trips
using explicit USB reset. Every entry was verified by a ROM MAC reply, and
every return by Spinel identity plus ten repeated queries. A fifth round trip
using `default_reset`, the RAM stub and `hard_reset` also passed.

| Initial state | Operation | Observed result |
| --- | --- | --- |
| Running application | `--before usb_reset --after no_reset --no-stub read_mac` | ROM download mode, matching MAC |
| USB-entered download mode | `--before no_reset --after hard_reset --no-stub read_mac` | Application running, Spinel replies |
| Running application | `--before default_reset --after hard_reset read_mac` | ROM/stub exchange followed by working application |
| BOOT-button-entered download mode | RTS hard reset, soft reset, or tested hub port power requests | Application did not respond in earlier trials |
| BOOT-button-entered download mode | Physical USB reconnect with BOOT released | Application running, Spinel replies |

Use `python -m esptool --chip esp32c6 --port "$port" --baud 115200` followed
by the operation from the table in the ESP-IDF Python environment. Resolve
`port` from the verified by-id link each time. In Docker, retain the same
`/dev/ttyACM*` name inside and outside the container for USB descriptor detection.
Close the ROS driver/serial monitor before mode switching and replay bridge
configuration after restarting the application. These checks used `read_mac`
and did not rewrite flash. The board was left running the LED/Spinel harness.

The supported automatic workflow starts from a working USB application.
Manual BOOT entry is a recovery procedure when the USB application is unavailable.
The prior hub power experiment did not measure physical VBUS voltage, so it
does not establish equivalence to unplugging the USB cable. See the
[esptool reset documentation](https://docs.espressif.com/projects/esptool/en/latest/esp32c6/esptool/advanced-options.html)
for USB reset and boot-strapping behavior. Visible LED verification is separate.

## Native ESP-NOW adapter

Enable `CONFIG_BRIDGE_ESP_NOW` with `sdkconfig.esp_now` after the Spinel and
board profiles. The profile enables size optimization to fit the standard 1 MB application
partition. The adapter initializes Wi-Fi in station mode without joining
an access point. XIAO C6 selects the onboard antenna through GPIO3/GPIO14.
The shared core applies channel and peer changes through checked callbacks.
One hardware peer slot is reserved for broadcasts, leaving 19 unicast peers.

Wi-Fi callbacks only enqueue bounded RX packets and TX completion. The main
loop processes input, timers and serial output. Exactly one radio operation
is in flight. Host STREAM success follows the ESP-NOW completion callback.
UDP-NOW retains its synchronous socket-send behavior. Actual received RSSI is
forwarded by hardware. A missing TX callback triggers a fatal restart after
one second so a late completion cannot be confused with the next operation.

For a multi-board test, run drivers in separate namespaces with the
same relative YAML names and ROS domain. The ROS endpoints then differ while
their wire hashes match. Publish tagged payloads once and count remote delivery
over a fixed observation interval. Test ROS-only delivery isolation before
accepting a radio result. Store exact device mappings and captures in `.runtime/`.

## Watchdog coverage

The Spinel profile enables a five-second Task Watchdog with panic/reset handling.
Existing SDK configurations can retain earlier values: enable
`CONFIG_ESP_TASK_WDT_PANIC` and `CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT`, or regenerate
the local configuration with the Spinel defaults. The native build check rejects
configurations that silently disable recovery.
Register the bridge application task after platform initialization and feed it
from its processing loop. Bound idle notification waits to one second so an
idle radio-disabled or LED-free board remains healthy. Blocking the bridge task
while the scheduler and idle tasks continue running must still trigger recovery.
Do not feed its watchdog from another task or disable existing idle-task monitors.

XIAO ESP32-C6 uses one FreeRTOS HP core. This application does not start the LP
core, and the ULP coprocessor is disabled. ESP32-S3 can use two normal FreeRTOS
cores; retain idle-task monitoring on both enabled cores. Task subscriptions
follow tasks rather than assuming a particular core. A future LP-core program
would need a separate liveness mechanism; the HP task watchdog does not establish
LP application health.

Build checks verify panic handling and idle-core coverage on C3, S3 and C6.
Hardware validation must include a quiet interval longer than two watchdog
periods and a temporary injected bridge-task stall that yields to FreeRTOS.
Confirm a Task-WDT reset reason, then restore the ordinary application. A serial
reconnect alone is not proof of either a watchdog reset or memory exhaustion.

On 2026-12-11, XIAO C6 hardware passed a temporary ten-second yielding stall
immediately after task registration: the five-second watchdog rebooted the board,
and the next boot reported `ESP_RST_TASK_WDT`. With the injected stall skipped
after that reset, uptime advanced by 12.5 seconds with both radio and LED disabled.
The normal firmware was restored afterward. C3 and dual-core S3 coverage is
build-checked; equivalent fault injection on those boards remains untested.

### Recovery requirements

Firmware must recover or restart within a defined deadline when outstanding work
stops progressing. Track successful progress through USB output and radio
completion; repeatedly running a loop or attempting a failed write is insufficient
evidence of health. Keep queues, retry counts and recovery attempts bounded.
Temporary saturation may reject work or withhold ACK, but persistent stalls,
critical allocation failures and unrecoverable state must trigger an ESP32 restart.
Preserve control-reply capacity and report the reset reason after reconnection.

Healthy idle operation, an absent host and an unavailable peer need explicit
non-stalled states. Retain task and active-core idle watchdog monitoring, and
never feed a failed component's watchdog from an unrelated task. Test a blocked
task, a live loop with stalled USB output, missing radio completion, queue
saturation and critical allocation failure. Verify the restart reason and resumed
operation, plus a quiet interval without spurious resets.

The task watchdog and one-second missing-radio-completion restart are implemented.
USB-output progress deadlines and critical-allocation fault injection remain
tracked implementation work in [TODO.md](../TODO.md).
