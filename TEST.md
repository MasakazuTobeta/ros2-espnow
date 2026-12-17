# Testing and Validation

## Experiment Environment

Use Docker by default for experiments. Start with the [container example](docs/driver.md#isolated-integration-test). Store local test evidence under `.runtime/`. Record the source commit, container image (tag and digest when available), ROS distribution, and command with each result. For hardware experiments, also record the board and firmware, and map the serial device used by the experiment. Simulated serial tests require no USB device mapping.

## Network isolation and forwarding loops

Run ROS 2 tests with localhost-only discovery, including CLI tools. On Humble,
set `ROS_LOCALHOST_ONLY=1`. On Iron and later, unset `ROS_LOCALHOST_ONLY` and set
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Unset `ROS_STATIC_PEERS` for these
DDS-based tests. The transport and proxy suites apply this policy through their shared ROS test entrypoint.
In Docker, run local test nodes in the same container with `--network none`.

If a test requires discovery across containers or hosts, enable it only on an isolated test network. For containers, use a dedicated Docker internal network with only the test participants attached. For multiple hosts, use a dedicated network with no route to the shared LAN. A separate ROS domain ID alone does not isolate the network.

Localhost discovery still allows radio forwarding. Check remaps and relays for
loops before testing. For three peers, publish one unique sample on A after
discovery. Verify one delivery each on B and C and no reflection to A.

### Python ROS 2 experiments

Use an RMW build with the QoS event wakeup fix whenever an experiment runs
Python ROS 2 nodes. For Jazzy with Fast DDS, use a build that contains
[rmw_fastrtps PR #972](https://github.com/ros2/rmw_fastrtps/pull/972).
Apply the verified build to every participating container or host. Before
collecting results, verify the RMW identifier and the loaded library path in
the Python process. Record the library hash and the fix revision or package
version. If the fix cannot be verified, stop the Python experiment.

## Required Checks

- Add or update unit tests for changed behavior. For a bug fix, include a regression test that fails on the original implementation. Use simulated serial input for host tests so they can run in CI without hardware.
- Run builds and unit tests in pull request CI. Report a separate result for each target distribution: Humble, Iron, Jazzy, Kilted and Lyrical.

PRs targeting `develop`, `main` or `master` run the [ESP-IDF build matrix](.github/workflows/compile.yaml) for ESP32-C3, S3 and C6 and the [UDP-NOW integration suite](.github/workflows/udp-now.yaml) for all five target distributions. GitHub Actions selects the same root pytest cases by distribution and chip, and runs the complexity case once. Each firmware job builds the native Spinel radio profile and preserves the binary paths referenced by `flasher_args.json` in the uploaded artifact. The driver tests exercise reconnection and configuration replay using a replacement PTY. Record locally executed checks and outstanding coverage in the PR.

Where relevant, validate empty payloads, boundary sizes, delimiter and escape bytes, fragmented reads, and malformed frames.

Validate communication changes with simulated input and relevant hardware tests. Record the board and firmware used, or identify any hardware checks still pending.

## Local Validation

From the repository root on Linux, use Docker, Bash and a Python virtual environment. Set up the environment once:

```bash
python3 -m venv .runtime/test-venv
source .runtime/test-venv/bin/activate
python -m pip install -r requirements-test.txt
```

Run `pytest` with that environment active. The root suite runs the transport and proxy suites for all five ROS distributions, the complexity check and firmware builds for all three chips. The first run downloads Docker images and build dependencies. No ROS installation or attached hardware is required on the host. Use `pytest --collect-only -q` to list the cases or `pytest -k jazzy` for a single distribution.

### C++ driver and UDP-NOW

Run the [UDP-NOW transport suite](udp_now/README.md) and the [isolated ROS proxy suite](bridge_driver/README.md#isolated-integration-test) on each target distribution. The proxy suite creates its own Docker internal network and two independent localhost-only ROS graphs. It removes the test containers and network on exit.

### Driver fault injection

Root `pytest` runs the following scenarios in the isolated proxy and transport
suites for every target ROS distribution.

| Area | Faults and recovery checks |
| --- | --- |
| USB and configuration | Incomplete notifications, throttled error bursts, queue overflow, rejected PHY settings, USB timeout, configuration replay and delayed notifications from the previous connection. |
| Topic routing | Oversized data, damaged frames, unmatched scope, source, name and type, and reflection suppression for identical samples. |
| Service and Action | A missing reply, wrong peer, unrelated operation or ID, duplicate reply, competing servers, and cancellation that is outside the supported scope. |
| UDP-NOW peer edits | Hold a remote Service response while adding and removing an unrelated endpoint. Verify the pending and next calls each execute once and the driver retains its serial connection. |
| Mixed load | Saturate the outbound RPC table with Service and Action calls while Topic and diagnostics continue, and saturate the inbound RPC table while the application is stalled. |
| Shared radio core | Serial backpressure followed by a reliable retry, mismatched ACKs, bounded retry exhaustion and subsequent transmission. Consecutive header-only and empty advertisement inputs exercise rejection counters and valid RPC and USB progress without using a radio or socket. |
| Repeated broadcast advertisements | A third peer sends 24 valid announcements at up to 10 Hz while the other two exchange tagged Topic traffic and query USB state. UDP-NOW runs this on loopback in CI. |

Scripted NCP tests use a Linux PTY. The peer edit test uses two UDP-NOW instances.
For faults with an ERROR
diagnostic, check the reason and require a valid follow-up operation within a
deadline while the original process stays alive. For intentionally filtered
traffic, check for no delivery or forwarding. For rejected ROS requests,
check the return code. Verify that radio ACK exhaustion produces a throttled
error and that a later valid response still completes the call.

These suites cover host processes and the shared radio core. Physical RF
interference, watchdog reset causes and firmware resource exhaustion are tracked
separately in the [firmware recovery requirements](docs/firmware-bringup.md#recovery-requirements).

### ESP32 Firmware

Activate ESP-IDF 5.4 and build from the repository root. Use a fresh
configuration per chip and profile. For the XIAO ESP32-C6 run

```bash
state="$PWD/.runtime/esp_now/xiao-c6"
mkdir -p "$state"
idf.py -C esp_now -B "$state/build" -D SDKCONFIG="$state/sdkconfig" \
  -D IDF_TARGET=esp32c6 \
  -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.spinel;sdkconfig.esp_now;sdkconfig.xiao_c6" build
```

For generic C3 and S3 boards, set the corresponding target and omit the
XIAO overlay. See [firmware profiles](esp_now/README.md#build-profiles).

### Three-radio advertisement load

On an isolated radio bench with three dedicated, compatible ESP32s, opt in
to the same bounded advertisement scenario used by UDP-NOW. The test
selects a dedicated scope, verifies traffic and control requests during
and after the announcements, then restores the three radios' configurations.

```bash
BRIDGE_TEST_ADVERTISEMENT_LOAD=1 pytest -q tests/test_hardware.py
```

The check is skipped unless explicitly enabled. Once enabled, the check
requires three compatible devices. RF isolation is required for this test. The Docker
network isolates IP traffic.

### Automatic hardware tests and consent

**Hardware test notice:** Running `pytest` with two or more idle devices that
match the Espressif USB identification criteria constitutes consent for hardware
tests to access those devices, transmit over ESP-NOW and overwrite their firmware
without further confirmation. Disconnect any devices whose firmware or state must
be preserved before running the tests, and keep your own firmware backups.
The current automatic checks verify the installed firmware and do not flash it.

The root suite discovers native Espressif USB devices by VID `303a`, PID `1001`,
the USB JTAG/serial product description and a MAC-formatted serial number. It
excludes devices open by accessible host processes or mapped into running Docker
containers. Detection is best effort; keep test devices dedicated to this suite.
Only devices returning the matching MAC and native Spinel radio profile are used.
The profile must support ESP-owned routed encoding 4 and the common PHY-rate
property and report 17 unicast slots. Upgrade older boards separately.
Use the same [fleet key](esp_now/README.md#fleet-key) on all test boards.
For a negative check, flash one board with a different key. Verify that
advertisements still arrive and neither application receives unicast data.
Repeat with matching keys and verify delivery in both directions.
For the [temporary key](docs/driver.md#temporary-fleet-key) check, override
one board, then both, and finally reset both. Expect unicast to fail only
in the mismatched phase. Avoid toggling USB reset lines between phases.
With fewer than two eligible devices, the hardware case is skipped. No hardware
is needed for the remaining root tests or CI.

The automatic case checks the 17-peer limit, slot reuse, maximum-length escaped frames, oversized-frame
rejection, 1 Hz advertisements, Feedback replay and retry exhaustion,
and ROS Topic, Service and Action forwarding
(including cancellation). It runs
in Docker with `--network none` and localhost-only ROS discovery, retaining
results under `.runtime/hardware-tests/`. Raw-radio checks restore configuration
and peer tables; ROS checks disable advertisements and purge test peers afterward.
It also verifies autonomous advertisement learning, Topic transmission with
handle zero, separate endpoint/host expiry and peer removal without a driver
process or periodic USB commands.

To override automatic selection, set both `BRIDGE_TEST_PORTS` and
`BRIDGE_TEST_MACS` to two space-separated values. `BRIDGE_TEST_ROS_DISTRO` selects
the hardware-test ROS distribution (default `jazzy`). Run just these checks with
`pytest -q tests/test_hardware.py`. Tests do not reset or flash unrelated devices.

### Hardware validation

Basic native ESP-NOW operation was verified on 2026-12-10 with up to four XIAO
ESP32-C6 boards, identical Spinel/XIAO/native-radio firmware and the Jazzy C++
driver. Drivers used separate namespaces and identical relative YAML names,
with localhost-only DDS in Docker `--network none`.

| Check | Observed result |
| --- | --- |
| Discovery | Each expected peer supplied four advertisements in a 4.2-second window. |
| Domain separation | Domains 0 and 11 were isolated on channel 1; domain 1 used channel 2. Peer tables matched each group. |
| Topic forwarding | One tagged publish per board; exactly one delivery per same-domain endpoint, none across domains, no repeated forwarding over at least 2.2 seconds per tag. |
| Service | Matching responses with exactly one server execution per call. |
| Action | Goal acceptance, Feedback, Result and single-goal cancellation. |
| Peer unavailable | With one board in BOOT mode, the other three continued Topic delivery; delivery resumed after returning it to RUN. |
| USB management | ROS-service-driven BOOT/RUN transitions, mode/MAC queries and configuration replay. |

These are short functional checks. Two exploratory best-effort Topic samples
were missed; sustained reliability, range and interference remain unmeasured.
See the [Topic evaluation](docs/topic-latency.md) for later latency and
queue-growth measurements. Original flash backups and exact commands, images, firmware hashes,
device maps and logs stay under the ignored `.runtime/` directory. Test nodes
were stopped, advertising disabled and peers purged after each run.

Core2 V1.1 and XIAO C6 also passed the opt-in radio-disabled Spinel harness
checks. See [firmware bring-up](docs/firmware-bringup.md) for profiles, native
radio settings and USB recovery. The two-radio tests above verify automatically
discovered devices. The older radio-disabled harness requires an explicitly
selected serial device.

### USB service and measurement tests

The isolated proxy suite covers absent devices, asynchronous mode switches,
concurrent requests, traffic suspension, tool failures/timeouts and acknowledged
configuration replay using a scripted esptool and PTY on every target ROS
distribution. Real USB reset behavior is separately hardware-validated on C6.

The opt-in [latency tool](docs/latency-measurement.md) compares direct ROS with
the entire bridge using one host clock. It records raw events, losses,
duplicates, medians, p95 and maximum values. Run `--direct-only` first and inspect
`status.json`; the default direct-overhead p95 quality limit is 10 ms. Tests for
aggregation, callback timestamps, missing samples, quality rejection and cleanup
framing run in the normal proxy suite. Full DDS investigation data stays in
`.runtime/`; no upstream ROS patch or investigation overlay is shipped here.

The [Topic latency evaluation](docs/topic-latency.md) records event-driven USB
handling, fixed-data-size queue-growth boundaries and their measurement method.
Capacity tests query host queue diagnostics over ROS and drain between trials.
Their command-line tool and plotting support are in `bridge_driver/tools/`;
Matplotlib is needed only for rendering saved data. Capacity tests cover fixed data sizes, historical coordinate conversion, repeated
search ordering, fresh hint validation, censored boundaries and summary statistics.

The opt-in [Topic fan-out evaluation](docs/topic-fanout.md) uses six native radios
to compare one publishing bridge with one through five subscribing bridges.
Loss, duplicate, first-arrival and all-receiver aggregation tests run in the
normal proxy suite; the repeated hardware experiment remains opt-in.

PHY-rate tests exercise discrete LR/b/g validation, in-flight BUSY rejection,
failed application, policy retention and transactional rollback, including fatal
rollback failure. PTY tests use standard ROS parameter services to check desired
versus acknowledged state, atomic rejection, superseded updates, BUSY retry and
reconnect replay. UDP-NOW stores the policy but does not emulate PHY behavior.
Automatic hardware checks cover 250/500 kbps LR plus 1/5.5/6 Mbps with the reverse
direction left at 1 Mbps, rate retention through purge and installation before
peer registration. ROS hardware checks change the sender through the standard
parameter Service and verify Topic delivery while the receiver stays at 1 Mbps.
Native tests also check broadcast delivery before unicast registration, automatic
LR/6 Mbps advertisement discovery, and shared-policy rollback on broadcast failure.
High-rate RF qualification is separate; see the [driver rate reference](docs/driver.md#phy-rate).

The event-driven Spinel core also tests idle-to-receive clock updates, retry and
advertisement deadlines, duplicate expiry and LED heartbeat deadlines. Hardware
validation covers maximum-length escaped USB frames and periodic advertising;
UART support is compile-checked separately when Core2 hardware is unavailable.


The [Service](docs/service-latency.md) and [Action](docs/action-latency.md)
evaluations cover native RCL readiness, hidden-proxy wait-set capacity and
stale snapshots. PTY regressions set maintenance to five seconds and require
Service and SendGoal data handling within 400 ms. They also check Goal ownership,
Status ordering and suppression of repeated states. Driver CTest and pytest use
the same localhost-only ROS entrypoint. Shared-core tests cover bounded
reliable-ID cache admission and duplicate suppression.

Service capacity tooling tests response-deadline failures, both USB queues,
concurrent calls, empty opposite payloads, censored boundaries and repeated
request/response searches without hardware. See the opt-in
[Service capacity measurement](docs/service-capacity.md) for the physical experiment.

Native firmware builds check the effective Task-WDT panic/reset settings and
idle-task coverage on every active FreeRTOS core. The C6 LP coprocessor stays
disabled. See [watchdog coverage](docs/firmware-bringup.md#watchdog-coverage) for
hardware fault-injection and idle validation; these are separate from the normal
firmware-free host test suite.

Transport CTest exercises the shared Spinel application with fragmented input
and partial output. It checks that decoded payloads reference the input
frame and that reliable retries reuse their encoded frame. It also fills
the shared serial notification queue and verifies that control replies fit
and FIFO framing survives blocked writes. Draining restores admission.

For firmware recovery changes, follow the [fault-injection requirements](docs/firmware-bringup.md#recovery-requirements).
Exercise stalled task execution and stalled communication with a live processing
loop separately. Require bounded recovery or an observed ESP32 restart followed
by resumed operation, and verify that normal idle and recoverable overload do not
cause reset loops.
