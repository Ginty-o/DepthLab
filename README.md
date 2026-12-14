# Depthlab · EINSTAR 2 research prototype

The goal is a Rust host application that starts, records and stops an IR Rapid scan on a Windows PC with no SHINING 3D desktop applications, libraries or background services installed. Keep factory firmware, onboard controls and factory calibration intact. Prove independence on a separate clean Windows installation before removing anything on the working machine.

## Run in PowerShell from this directory

The included Windows x64 executable is built locally. Rebuild with Rust and Cargo if desired.

~~~powershell
cargo test --locked --release
cargo build --locked --release
$project = Join-Path $env:USERPROFILE 'Documents\EXStar Hub\Group_1\Project_1'
.\depthlab.exe audit $project
.\depthlab.exe frame $project 240 .\frame240.png
.\depthlab.exe usb
~~~

The audit and frame commands read a finalized single frame0 IR Rapid project in the observed EXStar Hub 2.1.0-14 layout. Indexing starts at zero. Choose a new PNG filename outside the project. Near samples are pale, far samples blue and missing samples nearly black. Each frame uses its own first and 99th percentiles. Colors are relative. No physical units or camera geometry are assumed.

The USB command lists a 2207:2001 candidate and checks for vendor interface 2. It reads active configuration descriptors without claiming endpoints, issuing scanner commands or changing drivers. A matching numeric ID alone does not uniquely identify a scanner. Close capture software for the test. Live USB access is unverified.

## Evidence and milestones

1. **Replay verified.** The keyboard recording has 1,626 little-endian 640 × 512 float32 frames in four numbered files with 500 frames per full file. An independent audit counted 179,910,244 positive finite values, equal to the project count. No scan data is bundled except the sample rendering.
2. **Direct acquisition is the gate.** Compare USB descriptors to the stored Windows device record. Determine whether a documented device protocol or standalone interface provides calibration and depth. A vendor runtime would be useful for comparison but would not meet the final goal. Record a new frame with all vendor host processes stopped and verify that its content changes with the target. Until this works the application is offline only.
3. **Validate repeatability.** Test start, stop, disconnect, reconnect and repeated captures. Log timing and dropped frames. Record locally in a versioned format with calibration and timestamps. Introduce a shared frame source for USB and replay, then evaluate Wi-Fi independently.
4. **Validate geometry.** Confirm projection model, crop, distortion and units against a known flat target and multiple measured offsets. Do not apply full sensor intrinsics directly to the smaller depth grid. Compare independent reconstructions to physical measurements.
5. **Map larger spaces.** Add keyframe registration, loop closure, control points and point cloud export. Track residual errors against measurements withheld from fitting. Add wireless capture and remote preview once the data path is understood.

Useful references include [SHINING 3D's SDK list](https://support.einscan.com/en/support/solutions/articles/60001009796-einscan-scanners-sdk) and [its connection guide](https://docs.shining3d.com/exstar-hub/latest/einstar2/en-us/pc-match/). The original EINSTAR listing does not establish EINSTAR 2 support.
