# Working in DepthLab

## Current priority

For Studio E157 onward, read docs/studio.md and docs/home.md first. The GUI uses continuous, manually stopped IR with white fill. The 4 s default and timed presets described in past experiments apply only to their separate test tools. Keep active trials explicitly supervised with a prompt stop, verify lights off and idle, and preserve stock firmware protections. Use offline playback and disposable projects for routine UI tests.

Keep the CLI as the default Cargo package. Studio development is approved in apps/studio. Read docs/studio.md. The owner approved a separate live calibration overlay in apps/guide. Read docs/guided-calibration.md before using it. Preserve 40/40 measured markers in all three cameras. See docs/calibration-ux.md for the future scan app. Use offline simulation first. For routine supervised USB tests the owner asks us to assume normal cooling without repeated fan or vent confirmations. Keep firmware cooling, telemetry and fault handling active. Flag abnormal readings. Read docs/calibration-feedback.md before the explicit -WhiteCheck board pulse. Read docs/steady-white.md before an explicitly supervised -SteadyWhite run. Ambient remains the default. Never treat the general calibration request as approval for lasers or continuous illumination. The explicit -UntilDone mode runs until completion, manual stop or fault. The owner requires hardware control, characterization and documentation before reconstruction. Read docs/hardware.md and record evidence by function. Keep unknown codes raw. E89 reviewed the SDK and opened app development. Read docs/stereo.md for stationary native USB reconstruction. Preserve FAST. Studio IR snapshot is an active monitored optical trial requiring operator readiness. Keep the original snapshot at the same explicit optical scope as --optics-test ir. Read docs/volume.md for E98-E101. Start at the 4 s default before longer supervised sessions. Studio Scan now requests both IR and white fill. Combined operation has supervised evidence in E102 and E103. Keep operator checks and timed shutdown. Read docs/tracked-mesh.md for supervised recording and offline replay. Read docs/rapid.md for the separate D6.1 supervised four-second IR mode. Confirm the operator and clear target before using it.

## Start each session

1. Read README.md and docs/STATUS.md. Check `git status --short --branch` and `git log -5 --oneline` before editing. Preserve user changes.
2. Check docs/architecture.md and relevant entries in docs/decisions.md and docs/experiments.md. The repository should be usable without chat history.
3. Identify the next verifiable step for the current user request. Use the backlog for context.

## Keep changes local to one responsibility

- Keep CLI parsing and presentation in apps/cli. Device I/O belongs in crates/usb, proprietary layout in crates/exstar and image output in crates/render. Keep crates/core independent of those.
- Prefer a focused module until a new hardware, dependency or data boundary warrants another crate. Avoid empty scaffolding and global device state.
- Keep ordinary tests deterministic and hardware-free. Use synthetic fixtures. Preserve native units until calibrated.
- Treat recordings as read-only. Store captures in local/ or outside Git. Keep private scans, serials, credentials, vendor binaries and machine-specific paths out of commits.
- Plain usb reads descriptors. The explicit --check-claim option briefly claims and releases interface 2 on an idle scanner. The --listen and --check-button diagnostics consume scanner input and must run separately from EXStar. See docs/acquisition.md. The Windows status client sends fixed queries for connection, health, physical keys, modes and camera properties. Camera size requests can change reported connection state for several seconds. Do not equate that with preview readiness. The separate --ambient experiment actively configures and triggers cameras. Only run for an authorized physical capture with an idle scanner aimed at a static target and vendor apps closed. Verify idle and quiet USB afterward. Experiments E19 onward are in docs/hardware-trials.md. The --ir-test and --texture-light-test commands and Test-Optics.ps1 activate illumination. Only run with the owner present, cleared target and explicit scope. The --imu-test, --imu-motion and --indicator-test commands also change device state. Keep hardware operations explicit and separate from tests. Preserve stock firmware, calibration, drivers and vendor installations during development.
- Treat --init-check and --early-stop as active ambient captures. Use scripts/Test-Initialization.ps1 with a fresh label and read docs/initialization.md first. Offline verify-burst never connects to the scanner.
- Keep firmware cooling active. Read docs/camera.md before Track B tests. Use Test-Camera.ps1 for supervised ambient probes. The fan field 255 is ambiguous. Verify cooling before illumination. Never infer airflow from the blockage flag.
- Standalone capture is the goal. Record vendor dependencies for comparison experiments.

## Verify and hand off

The CLI is the default package. Include the workspace flags to check the libraries too.

~~~powershell
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo test --workspace --locked
cargo build --release --locked
git diff --check
~~~

For decoder changes, repeat the README audit when the fixture is available. For hardware checks record whether the device and vendor services were present. Report skipped checks.

Update docs/STATUS.md after milestones. Append reproducible evidence in docs/experiments.md and decisions with reasons and tradeoffs in docs/decisions.md. Update docs/architecture.md when boundaries change. Keep commits focused, review staged files, and explain why the behavior changed.

The active usb --fan-pulse probe requires an attending operator, vendor apps closed, idle USB and clear vents. See docs/camera.md B1. Keep it separate from imaging.

Use scripts/Test-Camera.ps1 for the supervised stream15, stream30 and stream60 ambient profiles. Read docs/camera.md B1.4b before use. Monitor stock cooling and confirm idle and quiet after each trial.

The usb --optics-test command and Test-MonitoredOptics.ps1 activate illumination. Follow docs/camera.md B1.5, require explicit scope, operator present, usual cooling, clear matte scene and separate shutdown verification for each pulse.

Treat Test-CameraSteps.ps1 and usb --camera-steps as active ambient camera tests. See docs/camera.md B2 for profiles, intentional timing changes and split-reset recovery.

Treat usb --chart as supervised ambient acquisition with private raw output in local. See docs/camera.md. Re-decode pre-E45 mono frames before pixel-coordinate comparisons.

Treat usb --white-pulse-chart as active illumination. Follow camera.md B1.5 and the white chart procedure. Private captures only.

The wb-trial and wb-restart plans write temporary live RGB gains and attempt restoration. Use only with the E49 setup and explicit authorization, see docs/camera.md B2.7. The saved-white-balance query is read-only. Follow docs/calibration.md for any recalibration.

Read docs/sdk-test-plan.md and docs/sdk-verification.md for E52–60. The --audible-cue command plays a real scanner sound. Coordinate listening tests. Use --calibration-info only on idle USB and store fields under local. The texture-gain and auto-exposure plans activate ambient cameras with fixed reference settings. Retain stock cooling and verify shutdown. Do not treat single-command AE reset as reliable.

Read docs/physical-tests.md for E61–75. Check channel before health after wireless use. Owner removed endurance, battery studies and combined-button repeats. Do not reschedule. Test-Endurance.ps1 requires an interactive console. Cancellation is a nonzero exit. Confirm idle and independent quiet inputs.

Read docs/sdk-review.md and docs/wireless-plan.md first for E76–78 scope. Use sdk::Controls and Acquisition for reusable paths. Treat --record-ambient as active, private imaging with the same ownership, link, cooling and shutdown checks as Test-Camera. Keep DLFR files under local/. No separate motion trial. Plan synchronized IMU and visual odometry during calibration.

For Track A see docs/wireless-results.md. Require EXStar and USB absent, saved direct AP and scripts/Test-Wireless.ps1 guards. Ambient is an active three-second trial with stock cooling. Confirm stop ACK and quiet data before another trial. If unconfirmed request power off. Reconnect only from idle. Return to USB via docs/initialization.md after AP disconnect. Never equate JPEG mode with raw USB.

## E80 • Wireless sensor operations

Read docs/wireless-sensors.md before using Test-Wireless.ps1. White and infrared are real optical trials requiring explicit supervision and clear target. Combined is a monitored ambient camera and IMU trial. Keep the IMU on through camera stop. Do not repeat button or battery trials.

## E81 • Unified sessions

Read docs/sessions.md before record-sensors. Follow the USB or direct AP guard and idle checks. Use sensor-replay or sensor-export offline for DLFR0002. Keep recordings and CSVs private.

## E82 • Camera geometry

Read docs/board.md for C1/C2. The Rust board command runs offline on stationary raw USB images. Preserve marker ID conventions, native coordinates and profile generations. Use existing fixtures before asking for a board. No writes to vendor files or calibration.

## E143–144 · Reference planes and HDR

Read docs/d32.md before the supervised usb --ir-pulse-plane --monitor-fan trial. It uses the fixed Studio IR burst. Guard with Assert-DepthLabLink, obtain operator readiness for a clear matte target, use a fresh private directory and verify shutdown. The E144 schedule predictions in docs/d33.md do not command hardware.

## E145 · Supervised D33 experiments

Read docs/d33-physical.md first. The optional 650, 2000 or 4000 argument to --ir-pulse-plane changes camera exposure only. The separate --ir-timing trial emits IR for four seconds at 40 Hz and requests eight exposure changes. It requires explicit operator readiness, vendor guard, SuperSpeed, cooling monitoring, shutdown and idle verification. Do not batch active tests. Treat the logged exposure as a request until image evidence verifies it.
