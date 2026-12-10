# Codex Working Guide

Follow [CONTRIBUTING.md](CONTRIBUTING.md) for repository language, design, implementation, and compatibility requirements. Follow [TEST.md](TEST.md) for testing and validation. These instructions apply throughout the repository. Add directory-specific guidance in a local `AGENTS.md`.

## Project Overview

- The C++ ROS 2 driver bridges configured Topics, Services and Actions over USB to the ESP32. UDP-NOW exposes the same Spinel interface through a Linux PTY for hardware-free testing.
- The legacy Python driver and default firmware profile use the byte-array protocol.

## Main Directories

| Path | Purpose |
| --- | --- |
| `bridge_driver/` | Runtime-typed C++ ROS driver, measurement tool and isolated integration tests |
| `esp_now/common/` | Shared serial framing and Spinel network core |
| `esp_now/main/` | ESP-IDF platform code and legacy firmware |
| `udp_now/` | Linux PTY/UDP emulator and transport tests |
| `communication/`, `common_interface/` | Legacy Python driver and byte-array ROS interface |
| `tests/` | Root pytest matrix used locally and in CI |

## Working Practices

- During a session, match the language of the user's messages for explanations, progress updates, questions, and final responses.
- Check `git status` and relevant files before making changes, and preserve existing uncommitted work.
- Read related READMEs, implementation, configuration, and tests before editing.
- If documentation and implementation disagree, inspect the implementation and build configuration, and report the discrepancy.
- Keep changes within the requested scope; avoid unrelated formatting or refactoring.
- Keep checkout-local data under the ignored repository-root `.runtime/` directory as described in CONTRIBUTING.md.
- Inspect changes to tracked configuration files such as `esp_now/sdkconfig` after builds.

## Hardware and External Operations

- Proceed with ordinary code edits, local builds, and tests within the requested scope.
- Flash hardware, open serial connections, transmit wirelessly, or access devices through containers within the authorization provided by the request.
- Confirm the actual port and chip before hardware operations; do not apply README examples to hardware without checking them.
- Push, release, or publish only when requested by the user.

## Completion Report

- Briefly explain what changed and why.
- List validation performed and its results, along with any checks skipped and the reasons.
- State any compatibility impact or remaining hardware validation.
