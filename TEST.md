# Testing and Validation

## Experiment Environment

Use Docker by default for experiments. Start with the [container example](README.md#getting-started). Record the source commit, container image (tag and digest when available), ROS distribution, and command with each result. For hardware experiments, also record the board and firmware, and map the serial device used by the experiment. Simulated serial tests require no USB device mapping.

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
- Run builds and unit tests in pull request CI. Humble and Jazzy must pass. Also target compatibility with Kilted and Lyrical and report their CI results separately.

The current [workflow](.github/workflows/compile.yaml) builds firmware on PRs targeting `main` or `master`. PRs targeting `develop` do not trigger it. The ROS 2 CI matrix is pending. Record locally executed checks and outstanding coverage in the PR.

Where relevant, validate empty payloads, boundary sizes, delimiter and escape bytes, fragmented reads, and malformed frames.

Validate communication changes with simulated input and relevant hardware tests. Record the board and firmware used, or identify any hardware checks still pending.

## Local Validation

The commands below assume a writable checkout in a container with the required dependencies. Run them from the repository root. The README example uses a read-only mount and builds in a temporary workspace.
If the environment is incomplete, report which checks could not run and why.

### ROS 2

```bash
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select common_interface communication planning
source install/setup.bash
colcon test --packages-select communication planning
colcon test-result --verbose
```

Narrow the selected packages to match the change when appropriate. `communication/test/` and `planning/test/`
contain ament lint tests. Distinguish existing failures from failures introduced by the change.

### Examples Without ROS 2

```bash
python3 test_standalone_example.py
python3 test_all_examples.py
```

These primarily check example data conversions; actual driver and wireless behavior require separate validation.
`test_readme_examples.py` requires ROS 2 and a built `common_interface` package.

### C++ driver and UDP-NOW

Run the [UDP-NOW transport suite](udp_now/README.md) and the [isolated ROS proxy suite](bridge_driver/README.md#isolated-integration-test) on Humble and Jazzy. The proxy suite creates its own Docker internal network and two independent localhost-only ROS graphs. It removes the test containers and network on exit.

### ESP32 Firmware

Activate the ESP-IDF environment before running these commands. The current CI uses ESP-IDF `release-v5.4`
and builds for `esp32c3`, `esp32s3`, and `esp32c6`.

```bash
cd firmware
idf.py build
```

When switching chips, review the effect on `sdkconfig` before running
`idf.py set-target <esp32c3|esp32s3|esp32c6>`.
For shared firmware changes, check the effect on CI target chips where possible.
