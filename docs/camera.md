# Track B · Camera controls and cooling

Supervised Windows CLI, stock firmware, camera-only ambient bursts. End EXStar and its helpers, confirm SuperSpeed, idle channel 0, clear vents, and a stable matte printed target under steady room light. Keep the operator present. Stop if cooling is in doubt or the scanner reports a fault. No laser, IR projector, flash or fan override is part of this test.

~~~powershell
cargo build --release --locked --offline
.\target\release\depthlab.exe usb --fan
.\scripts\Test-Camera.ps1 -Scenario bench01 -Profiles reference,mono650,gain0,color1000,reference
~~~

Use a new label. The wrapper checks processes, services and SuperSpeed before each command and stores text in local. Direct usb --camera-test PROFILE --monitor-fan omits process checks. The last reference requests the DepthLab baseline again. Earlier firmware settings are unknown. An interruption can leave a test setting selected.

## What is measured

| Profile | Mono exposure | Mono gain | Texture exposure |
|---|---:|---:|---:|
| reference | 2000 | 400 | 3000 |
| mono650 | 650 | 400 | 3000 |
| mono4000 | 4000 | 400 | 3000 |
| gain0 | 2000 | 0 | 3000 |
| gain1200 | 2000 | 1200 | 3000 |
| color1000 | 2000 | 400 | 1000 |

Raw values only. Selector 08 drives the mono pair in this mode. Selector 10 hex addresses the texture camera. The 16 in mono16 is a packet field and does not mean selector 10. Each profile uses the same period request of 50000. Measure average pixel value in the final four complete planes per stream. The luma channel is texture Y. Avoid comparing absolute brightness between different targets or treating a darker response as radiometric calibration. Mono pairs require matching IDs and counters. Nearest texture counter minus mono counter is a timing observation, not proof that physical exposures coincide.

## Fan observations

The installed TX2 plugin identifies two one-byte queries, 0x50 for fan speed and 0x51 for actual speed. Both use fixed reads with checksum validation. The health message separately reports a blockage byte and raw temperature fields. Firmware controls the fan throughout. No numerical RPM conversion is established. A constant 255 can represent unavailable data. Do not use it as proof of airflow or treat zero color temperature as physical.

Camera tests sample before setup, about 100 ms into acquisition, every 250 ms thereafter while receiving, and again after shutdown verification. The CLI rejects zero target or actual field, blockage or MIPI flags and invalid replies. These are diagnostic checks, not thermal protection. Status queries can extend busy time and influence measurements. Use [initialization criteria](initialization.md) to interpret the frame checks.

## B1 · Supervised idle fan pulse

With EXStar closed, scanner idle, clear vents and operator listening, run once from the repository root.

~~~powershell
. ./scripts/Assert-DepthLabLink.ps1
Assert-DepthLabLink
./target/release/depthlab.exe usb --fan-pulse
Start-Sleep -Seconds 10
./target/release/depthlab.exe usb --status
~~~

This is an active test on the E35 unit. Keep cameras and lights off. The CLI checks channel and state 0 and two baseline samples at target 102. It requests 127 once after three seconds and samples approximately every 106 ms until baseline returns or six seconds elapse. It checks the target again on command or sampling errors and at normal exit. If still 127 it requests 102. It leaves other targets alone. Two final reads check baseline. USB loss, a hang or forced termination can prevent cleanup. If uncertain, stop testing, power cycle and verify baseline. Health cutoffs are conservative bench conditions chosen for this test, not manufacturer limits.

The TX2 plugin fan setter uses report ID 48, body 03 10 50 06 VV and additive checksum modulo 256. The expected reply body is 03 10 50 06 00 69 in hex. 0x50 is a transient target. 0x51 stayed 255 even during audible changes. Neither measures verified RPM. A successful command requires observed raised target and return, with physical observations recorded separately. See E35.
