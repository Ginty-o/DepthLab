# DepthLab

This is a *VIBE CODED APP* please note that development is sporadic and meant to solve one users direct use case. However, there is useful information in the repo for controlling an EINSTAR 2 laser scanner outside of EXStar hub, this is not a decompiled version of EXstar hub.

Start with the [Studio workflow](docs/studio.md). Create a project, record continuously over USB or [Wi-Fi](docs/e186.md) with [selectable camera profiles](docs/e187.md), stop to build a mesh, then review, trim, measure or export. See [Home](docs/home.md) for marker setup and working with multiple scans.

An independent Rust scanner application for the EINSTAR 2. The goal is fresh capture and 3D reconstruction on clean Windows without SHINING 3D host software. Keep stock firmware and factory calibration. The first application is mapping a basement with structural beams, stairs and utilities.

See [D36.11 SD adapter and EXStar comparison](docs/d36-physical.md) and [D36 stereo, volume and accuracy tests](docs/d36.md) for the current offline quality experiments and replay instructions. Inputs come from [D33 physical exposure trials](docs/d33-physical.md), [D34 surface reconstruction](docs/d34.md) and [D35 boundary and accuracy results](docs/d35.md).

See [D6.1 rapid preview and benchmarks](docs/rapid.md) for 40 Hz USB and 90 Hz offline processing.

See [live depth and stationary filtering](docs/live-depth.md) for D5 and D6.

See [stereo reconstruction](docs/stereo.md) for single-view USB point clouds and PLY export.

Start with [DepthLab Studio](docs/studio.md) for the Rust desktop app and development roadmap.

See [guided camera calibration](docs/guided-calibration.md) for the optional USB overlay, offline simulations and candidate solver. Build with `cargo build --workspace --release --locked`.

See [camera coordinates and factory board detection](docs/board.md) for the ccf, board-info and board commands.

See [unified USB and Wi-Fi sensor recording](docs/sessions.md) for ambient capture, verification and CSV export.

The CLI audits saved IR Rapid data, renders individual frames and inspects USB descriptors. On Windows, E14 obtained live ambient camera images directly over USB. See [capture instructions](docs/acquisition.md#e14--ambient-usb-burst). E90 adds offline stereo geometry for native USB pairs.

Earlier work includes [hardware characterization](docs/hardware.md). Cold-start acquisition passed E15. See [USB startup and recovery](docs/initialization.md) for repeated checks and offline burst validation. E16–18 added health, camera limits, modes, physical gestures and CSV monitoring. See [CLI validation procedures](docs/hardware-trials.md) for repeated tests, motion decoding, color and active lighting. See [Track B monitored camera tests](docs/camera.md) for ambient camera profiles and fan observations. Studio provides acquisition, tracking, reconstruction and review.

See [current SDK, recording and playback](docs/sdk-review.md) and [wireless plan](docs/wireless-plan.md) for the latest implementation and scope.

## PowerShell quick start

From the repository root, using Rust 1.95 on Windows x64 MSVC

~~~powershell
cargo test --workspace --locked
cargo run --locked -- usb
cargo build --release --locked
~~~

Close scanner software and connect one idle EINSTAR 2 for the optional manual check. Run `cargo run --locked -- usb --check-claim` to claim and release interface 2 without vendor commands. Plain `usb` reports link speed and descriptors. High means 480 Mbit/s and Super means 5 Gbit/s. These are nominal rates.

Use a finalized 640 by 512 float IR Rapid recording with at least 241 frames for this example. Replace the example location and choose an unused output filename. E59 found the original keyboard location now contains a near-mode project. Use scripts/test-import.py for a synthetic regression instead.

~~~powershell
$project = Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'EXStar Hub\Group_1\Project_1'
.\target\release\depthlab.exe audit $project
.\target\release\depthlab.exe frame $project 240 target\preview.png
~~~

Indices start at zero. Near values appear pale, far values blue, missing values nearly black. Each frame has its own percentile scale.

## Track A

See [standalone acquisition](docs/acquisition.md) for bounded USB input checks, device requirements and the unsent manufacturer inquiry. E12 verified direct status replies with EXStar closed. On Windows run `depthlab usb --status` or `depthlab usb --camera-limits` with EXStar closed. The latter temporarily changes the reported connection state. Neither requests images. Use `depthlab trace LOG` offline to verify TX2 frame headers in a prior SnSyncService log.

## Continue development

- [Status and next tests](docs/STATUS.md)
- [Architecture](docs/architecture.md)
- [Decision history](docs/decisions.md)
- [Experiment log](docs/experiments.md)
- [Agent instructions](AGENTS.md)

[Independent wireless capture and playback](docs/wireless-results.md) covers E79. Short direct AP ambient acquisition works without vendor software. Keep camera data private.
