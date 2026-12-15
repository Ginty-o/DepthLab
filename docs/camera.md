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

## B1.3–4 · Timing and ambient loads

The idle pulse emits host epoch milliseconds on stderr. Add the elapsed sample times to compare separate runs on one host. Sample timestamps are approximate and include USB latency. Use separate supervised runs after idle recovery. Never fight a spontaneous return by reasserting a target.

For ambient acquisition with the operator present and clear vents, use a fresh scenario label and the same preparation as above.

~~~powershell
./scripts/Test-Camera.ps1 -Scenario thermalExample -Profiles load1,load3,load8
~~~

The reference settings run for 1, 3 and 8 seconds with stock cooling. No fan setter is used. Budget about 1.5 GiB of free memory for the largest capture. No images are saved. Poll both fan fields and health about every 250 ms during transfer. The stopped sample follows the drain, the after sample follows idle and quiet checks. Keep battery fields raw. Camera tests now also reject CPU above 45, girder above 40 or either mono above 45 in raw units. These are bench limits, not validated device ratings. USB, frame and diagnostic failures stop progression. Inspect results before any repeat.

For offline EXStar checks, run scripts/Measure-ExstarFan.ps1 -LogDirectory with a syncservice log folder. It counts TX2 HID, ordinary TCP and extended TCP sends throughout each file and within start/stop windows. The Frames column counts packet log entries. CameraWrites covers 0x11–13 throughout the file. Only the known 0x50/51 fan operations are counted. A zero count cannot exclude indirect control, other transports or unlogged activity.

## B1.4b · Fixed-memory ambient streaming

Use stock cooling and the same supervised setup as above. Leave EXStar closed, the scanner stationary and the vents clear. Allow the wrapper to finish shutdown. Keep an operator nearby and stop testing on unexpected sound, cooling concerns or diagnostic failures. Each fresh label creates a new text log in local. Run one profile at a time and review before progressing.

~~~powershell
./scripts/Test-Camera.ps1 -Scenario streamBench01 -Profiles stream15
./scripts/Test-Camera.ps1 -Scenario streamBench02 -Profiles stream30
./scripts/Test-Camera.ps1 -Scenario streamBench03 -Profiles stream60
~~~

These profiles select 15, 30 or 60 seconds of camera input. Include extra time for idle checks and drainage. The reference exposure and gain settings apply. No fan target writes, active illumination or image files. Progress reports show elapsed host milliseconds, cumulative bytes, matched mono pairs, complete texture frames, the latest three plane means and allocated decoder capacity in bytes. Capacity excludes the USB transfer queues and process overhead. The final stream line precedes the idle and quiet verdict. Require both lines and a successful process exit.

Checks run during transfer. Require known packet sizes and a following header, sequential IDs per channel, 499–501 ticks, stereo ID and counter equality, nonflat changing images after each first plane and continued progress. Texture comparisons use luma only. Final counts allow one texture difference and ±2 left frames around 20 per second over the entire trial. A partial last packet is ignored. Only the observed full-frame mode is supported. A stalled driver, forced exit or loss of USB can interrupt diagnostics and cleanup. Retain device protections.

## B1.5 · Supervised texture and IR pulses

Only with explicit authorization, operator beside or behind the scanner, usual fan sound, clear vents and a stationary matte target. Keep people, pets and reflective objects out of the path. Avoid looking into the device. Use the operator as a physical check. Stop on cooling uncertainty, abnormal noise or an unexpected continuing light. Power off if shutdown cannot be confirmed. Keep the blue laser out of this procedure.

Run a single supervised test with EXStar closed after a release build. Use a fresh label for each invocation. Review shutdown and recovery before any subsequent pulse.

~~~powershell
./scripts/Test-MonitoredOptics.ps1 -Scenario benchWhite01 -Mode texture
~~~

For a separate IR trial use -Mode ir. The wrapper guards vendor processes and USB speed. The CLI checks idle and health, then uses a three-second reference camera session with a single nominal 400 ms command window after 850 ms of ambient input. Timing is best effort. A blocked host or transport can delay shutdown. An off acknowledgment is a control measurement. Compare with the observed image sequence separately. Cooling samples are taken about every 250 ms. Firmware fan management remains active. The cameras continue for an ambient comparison before shutdown. No image files are written.

Mean brightness uses 8-bit mono or texture luma. Ignore startup and compare the seven reference frames at zero-based indices 5–11 with the final seven. Require three or more frames above 1.5 times reference plus one during indices 14–30 in the selected channels and a return within 20 percent plus one. These are scene-dependent bench checks. IR neighbor difference is mean absolute horizontal adjacent pixel difference at indices 9, 20 and fourth from last. It provides supporting contrast evidence. It cannot identify or calibrate a pattern by itself.

## B2 · Ambient camera settings and timing

With the same supervised ambient setup, stock cooling and clear vents, run one named plan per new label. Commands affect device state. No optical enable, no raw recordings. Reserve about 1 GiB RAM. Examples from the repository root follow.

~~~powershell
./scripts/Test-CameraSteps.ps1 -Scenario benchA -Plan split
./scripts/Measure-CameraSteps.ps1 ./local/steps-benchA-split.txt
./scripts/Test-CameraSteps.ps1 -Scenario benchB -Plan split-reset
~~~

The wrapper checks vendor processes and SuperSpeed. Each capture verifies idle, monitors cooling, then drains and verifies idle and quiet before analyzing the frames. A failed strict verdict still leaves frame statistics. Review failures and status before any other hardware action. Explicitly finish with split-reset to reapply the DepthLab reference. It cannot recover unknown settings from before testing.

| Plan | Behavior |
|---|---|
| pre | Mono 650, gain 400, texture 1000 before trigger |
| short | Same settings after trigger |
| inherit | Standard mode, period and trigger with exposure and gain writes omitted |
| reset | Mono 2000, gain 400, texture 3000 after trigger |
| split / split-reset | Short / reference with mono exposure and gain before trigger and texture exposure afterward |
| color | Reference then texture exposure 1000, 2000, 3000, 1000, 3000 |
| gain | Reference then mono gain 0, 1200, 0, 1200, 400 |
| mono | Reference then mono exposure 650, 4000, 2000, 650 |
| fast | Two seconds with vendor period request 25000, then request 50000 again after drain on normal stop |

All except fast run five seconds at period request 50000. Mid-run changes start around 775 ms then every 700 ms. Byte offset is received payload length at command submission. The offline report attaches the most recent write at or before each packet start. This is a host observation. Queued transfers, exposure time and device latency prevent using that as a physical trigger timestamp. Spatial SD includes scene structure. No calibrated radiometric or noise interpretation. Counter deltas wrap at 32 bits. Tests retain strict timing and stream count checks, including across deliberate changes. The mono and fast plans can return errors when timing or texture cadence changes. Do not silently accept these as ordinary full-frame streams.

## Chart evidence

The explicit usb --chart PLAN --monitor-fan NEW_DIR variant saves a private ep83.bin after shutdown and before frame validation. Use a fresh gitignored local path, guard with Assert-DepthLabLink first and review cooling, exit status and idle. Reserve about 0.8 GB per trial. Never enable optics with this command. Ordinary camera-steps remains statistics only. Added bracket (mono exposures 650/2000/4000/8000/2000 at gain 400) and bright-gain (mono exposure 8000, gain 0/400/1200/2000/400). Both use the same step schedule. Finish with split-reset. See E45 for decoder coordinate changes.

## White chart comparison

The explicit white-pulse-chart command activates the texture light once. Require all B1.5 conditions including operator authorization and cooling confirmation. Follow the same shutdown checks. This reuses the monitored pulse and saves private data after shutdown. Reserve 0.5 GB. Use a fresh label. The ordinary optics-test still writes no images.

~~~powershell
$ErrorActionPreference = 'Stop'
. ./scripts/Assert-DepthLabLink.ps1
Assert-DepthLabLink
./target/release/depthlab.exe usb --white-pulse-chart --monitor-fan local/chart-example | Tee-Object -FilePath local/chart-example.txt
if ($LASTEXITCODE) { throw 'Review shutdown and health before proceeding' }
./target/release/depthlab.exe usb --status
~~~

The frame index lists packet byte offset, channel, ID and counter. Determine the illuminated interval from actual brightness for each trial. Do not assume the same frame numbers across sessions.

## B2.4–5 · Exposure comparison and offline color

Under the white chart procedure above, an optional raw texture exposure of 1000, 2000 or 3000 goes immediately after --white-pulse-chart and before --monitor-fan. Default 3000. Only the exposure request changes. Keep the same supervision, one pulse per command and review each shutdown. End with ambient split-reset because settings can persist.

Offline example using E48 trial 16 and the trial 14 white square RGB means rounded to bytes. No USB access. Use fresh paths.

~~~powershell
./target/release/depthlab.exe color-frame local/chart-16/ep83.bin 21 local/original.png
./target/release/depthlab.exe color-frame local/chart-16/ep83.bin 21 local/preview.png '212,223,226'
~~~

Use zero-based texture frame index, excluding mono packets and the unverified final packet. Native orientation. Optional positive RGB reference bytes map each channel of the reference to 210 for display headroom, after provisional UV decoding and clamping. This adjustment can clip and cannot recover lost highlights. Measure original planes. Re-estimate reference when illumination changes.

## B2.6 · Live texture white balance

The fixed Windows HID query usb --white-balance requests live RGB bytes with no trigger. An idle scanner returned status 252 in E50 and could temporarily report connection state 1. Treat errors as unavailable data. Never substitute the host calibration file. Wait for state 0 before the next test.

With the camera.md ambient setup, operator present, clear vents and EXStar closed, use a fresh label for each independent session.

~~~powershell
./scripts/Test-CameraSteps.ps1 -Scenario benchWB -Plan white-balance
~~~

This is a five-second camera acquisition. The shared initialization sets wired mode, camera mode, period and trigger. The white-balance plan omits exposure and gain writes, leaves illumination off and monitors stock cooling. Five fixed reads on the same HID handle are scheduled from 750 ms at 800 ms intervals. Reported times include reply latency. Confirm the frame verdict, idle and quiet. No raw images saved by the wrapper. No calibration reload, RGB writes or split-reset needed for this observation-only plan. See calibration.md for E49 live versus stored representations.

## B2.7 · E51 white balance

The read-only Windows command depthlab usb --saved-white-balance reads the fixed device calibration field with cameras stopped. No EXStar process, vendor files or active preview required. Calibration.md describes the difference from live RGB readback.

Use the same operator, fan, SuperSpeed, ambient-only and shutdown precautions as B2.6. Use a fresh scenario and one command at a time with Test-CameraSteps.ps1. The chart variant also stores private raw frames. Keep the device connected through verified restoration and shutdown.

- wb-stages samples the live registers at wired, mode, dark, pipe open, pretrigger, streaming, stopped and closed checkpoints. Only the nonstream checkpoints tolerate status 252.
- wb-trial actively changes the live registers on the E49 unit. Require a starting read of 107/128/100. Apply the observed E49 triplet 113/128/105, verify, restore 107/128/100 and verify again. No arbitrary gains or persistent writes. These fixed values are specific to this test.
- wb-restart also stops and restarts the trigger with the temporary gains applied. Measure the first read after restart before explicitly restoring. The five-second sample budget excludes the two intermediate command latencies. Check both frame segments independently. HID cooling reads pause during blocking commands and resume at acknowledgment.

The drop guard attempts restoration on errors before final stop. USB loss, forced termination or a stopped sensor can prevent restoration. On failure review the log, idle status, quiet USB, cooling and saved gains before further action. If state is uncertain, power cycle and recheck with the read-only plans. No new calibration is part of this procedure.
