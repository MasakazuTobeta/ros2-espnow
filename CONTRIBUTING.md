# Contributing

Fork the repository, create a feature branch, commit and push your changes to your fork, and open a pull request. Describe the behavior change and include your validation results.

## Design and Implementation

- Before implementing a feature or changing a protocol, create or update a short design note. Record the intended behavior, the chosen approach, and how to verify it. A section in the relevant package README is sufficient for a small change.
- Choose the simplest design and implementation that meets the requirements. Keep documentation concise and link to the canonical specification when several components share it.
- Design firmware failures for bounded recovery: bound queues, retries and waits, and monitor progress of outstanding work as well as task execution. If congestion, resource exhaustion or inconsistent state cannot recover within a defined deadline, restart the ESP32 rather than remain unresponsive. Distinguish healthy idle operation from stalled work, preserve watchdog coverage on active cores, and verify recovery with fault injection. Follow the [firmware recovery requirements](docs/firmware-bringup.md#recovery-requirements).
- Keep cyclomatic complexity at or below 10 per Python or C++ function or method. When a function exceeds the limit, simplify its control flow or separate distinct responsibilities.
- Follow ROS 2 coding standards and the naming conventions in the surrounding code. Explain any new dependency.
- Use English for repository documentation, agent instructions, code comments, and user-facing messages. Update the relevant documentation when behavior, interfaces, or configuration procedures change.

## Local data

Create `.runtime/` at the repository root for machine-specific YAML, device mappings, captures, experiment results, logs, handoffs and persistent local build outputs. Git and the root Docker build context ignore this directory. Keep shared test fixtures, configuration examples and design documents in their respective packages. Use a temporary workspace for disposable container builds. If storing a ROS workspace under `.runtime/`, create `.runtime/COLCON_IGNORE` to skip it during package discovery.

## Changing Communication Logic

- For Spinel changes, review the C++ driver, shared network core and both platform adapters. Use the [USB protocol](docs/usb-protocol.md) and [radio protocol](docs/discovery.md) as references.
- Check frame delimiters, escaping, lengths, byte order, and structure layout.
- For the legacy Python driver and firmware, check both send and receive paths. The `ByteArray` interface accepts up to 1,490 bytes. Its topics are `/communication/broadcast` for outgoing data and `/communication/message` for incoming data.
- Explain downstream effects when changing topic names, message types, parameters, or wire formats.
- For wire format changes, document which host and firmware versions can communicate and how users should upgrade.

Follow [TEST.md](TEST.md) for required tests and validation commands.

See [TODO.md](TODO.md) for outstanding project tasks.
