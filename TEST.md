# Testing and Validation

## Experiment Environment

Use Docker by default for experiments. Start with the [container example](README.md#getting-started). Store local test evidence under `.runtime/`. Record the source commit, container image (tag and digest when available), ROS distribution, and command with each result. For hardware experiments, also record the board and firmware, and map the serial device used by the experiment. Simulated serial tests require no USB device mapping.

## Network isolation and forwarding loops

Run ROS 2 tests with localhost-only discovery by default. Set `ROS_LOCALHOST_ONLY=1` before starting any ROS process, including CLI tools. For DDS on Jazzy and later, the equivalent discovery setting is `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` with `ROS_STATIC_PEERS` unset. In Docker, run local test nodes in the same container with `--network none`.

If a test requires discovery across containers or hosts, enable it only on an isolated test network. For containers, use a dedicated Docker internal network with only the test participants attached. For multiple hosts, use a dedicated network with no route to the shared LAN. A separate ROS domain ID alone does not isolate the network.

Localhost discovery still allows a connected ESP32 to forward messages over the radio. Before a multi-peer test, check topic remaps and relays on every peer for a path from `/communication/message` back to `/communication/broadcast`.

For the three-peer simulation, wait until all subscribers are ready. Record the observation window before the run and start counting before publishing a uniquely tagged payload once on A. Pass only if all counts below hold for that payload over the full window.

| Observation | Expected count |
| --- | --- |
| Outgoing serial frames on A | Exactly one |
| Deliveries on B's and C's respective `/communication/message` topics | Exactly one on each |
| Outgoing serial frames on B and C | Zero on each |

A missed delivery, duplicate delivery, or extra transmission fails the test.

## Required Checks

- Add or update unit tests for changed behavior. For a bug fix, include a regression test that fails on the original implementation. Use simulated serial input for host tests so they can run in CI without hardware.
- Run builds and unit tests in pull request CI. Report a separate result for each target distribution: Humble, Iron, Jazzy, Kilted and Lyrical.

PRs targeting `develop`, `main` or `master` run the [ESP-IDF build matrix](.github/workflows/compile.yaml) for ESP32-C3, S3 and C6 and the [UDP-NOW integration suite](.github/workflows/udp-now.yaml) for all five target distributions. GitHub Actions selects the same root pytest cases by distribution and chip, and runs the complexity case once. Each firmware job uploads the binaries and flash arguments produced by its test. The driver tests exercise reconnection and configuration replay using a replacement PTY. Record locally executed checks and outstanding coverage in the PR.

Where relevant, validate empty payloads, boundary sizes, delimiter and escape bytes, fragmented reads, and malformed frames.

Validate communication changes with simulated input and relevant hardware tests. Record the board and firmware used, or identify any hardware checks still pending.

## Local Validation

From the repository root on Linux, use Docker, Bash and a Python virtual environment. Set up the environment once:

```bash
python3 -m venv .runtime/test-venv
source .runtime/test-venv/bin/activate
python -m pip install -r requirements-test.txt
```

Run `pytest` with that environment active. The root suite runs the transport and proxy suites for all five ROS distributions, package lint checks, the complexity check and firmware builds for all three chips. The first run downloads Docker images and build dependencies. No ROS installation or attached hardware is required on the host. Use `pytest --collect-only -q` to list the cases or `pytest -k jazzy` for a single distribution.

### C++ driver and UDP-NOW

Run the [UDP-NOW transport suite](udp_now/README.md) and the [isolated ROS proxy suite](bridge_driver/README.md#isolated-integration-test) on each target distribution. The proxy suite creates its own Docker internal network and two independent localhost-only ROS graphs. It removes the test containers and network on exit.

### ESP32 Firmware

Activate ESP-IDF and run from the repository root. The tracked configuration targets ESP32-S3. Keep the local configuration and build output together under `.runtime/`.

```bash
state="$PWD/.runtime/firmware/esp32s3"
mkdir -p "$state"
test -f "$state/sdkconfig" || cp firmware/sdkconfig "$state/sdkconfig"
idf.py -C firmware -B "$state/build" -D SDKCONFIG="$state/sdkconfig" build
```

For another chip, select a separate target directory and run `set-target` for the verified target using the same project, build and configuration options before building. The firmware CI uses ESP-IDF `release-v5.4` and targets ESP32-C3, S3 and C6.
