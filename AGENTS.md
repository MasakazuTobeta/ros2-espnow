# Codex Working Guide

Follow [CONTRIBUTING.md](CONTRIBUTING.md) for repository language, design, implementation, and compatibility requirements. Follow [TEST.md](TEST.md) for testing and validation. These instructions apply throughout the repository. Add directory-specific guidance in a local `AGENTS.md`.

## Project Overview

- A communication system connecting ROS 2 and ESP-NOW, referred to as SwarmTalk in existing documentation.
- The host uses ROS 2, with a legacy Python driver and a C++ development driver. The ESP32 firmware uses ESP-IDF and C++.
- The basic data path is ROS 2 topics → serial communication → ESP32 → ESP-NOW.

## Main Directories

| Path | Purpose |
| --- | --- |
| `bridge_driver/` | Runtime-typed C++ ROS driver and isolated integration tests |
| `udp_now/` | Linux PTY/UDP emulator and transport tests |
| `communication/` | ROS 2 communication driver and serial processing |
| `common_interface/` | ROS 2 interfaces, including `ByteArray.msg` |
| `firmware/` | ESP32 firmware; the current build source is `main/esp_comms.cpp` |
| `planning/` | Multi-agent path planning and coordination |
| `config/` | Per-agent ROS 2 parameters |
| `experiments/` | Experimental code and data |
| `_site/` | Web installer, diagrams, and firmware distribution manifests |
| `.github/workflows/compile.yaml` | ESP-IDF builds and GitHub Pages deployment |

## Working Practices

- During a session, match the language of the user's messages for explanations, progress updates, questions, and final responses.
- Check `git status` and relevant files before making changes, and preserve existing uncommitted work.
- Read related READMEs, implementation, configuration, and tests before editing.
- If documentation and implementation disagree, inspect the implementation and build configuration, and report the discrepancy.
- Keep changes within the requested scope; avoid unrelated formatting or refactoring.
- Avoid adding build artifacts, caches, or local environment settings to version control unintentionally.
- Inspect changes to tracked configuration files such as `firmware/sdkconfig` after builds.

## Hardware and External Operations

- Proceed with ordinary code edits, local builds, and tests within the requested scope.
- Flash hardware, open serial connections, transmit wirelessly, or access devices through containers within the authorization provided by the request.
- Confirm the actual port and chip before hardware operations; do not apply README examples to hardware without checking them.
- Push, release, or publish only when requested by the user.

## Completion Report

- Briefly explain what changed and why.
- List validation performed and its results, along with any checks skipped and the reasons.
- State any compatibility impact or remaining hardware validation.
