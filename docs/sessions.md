# DepthLab • E81 unified sensor recording

December 14, 2026 · EINSTAR 2 · firmware 1.71 · Windows · Rust CLI

DepthLab captured stereo, texture, six raw motion axes and cooling telemetry together, using one selected transport per session. EXStar and vendor services were absent. No built-in illumination, calibration changes, reconstruction or deliberate motion.

| Session | Active window | Stereo pairs | Texture | IMU samples | Cooling reads | File bytes | Partial USB tail |
|---|---:|---:|---:|---:|---:|---:|---:|
| e81u1 USB | 3 s | 59 | 59 | 5,380 | 15 | 434,244,842 | 1,048,576 |
| e81u2 USB | 5 s | 99 | 99 | 7,070 | 23 | 727,624,350 | 786,432 |
| e81w1 direct Wi-Fi | 3 s | 61 | 61 | 5,040 | 16 | 14,315,077 | 0 |
| e81w2 direct Wi-Fi | 5 s | 100 | 100 | 6,980 | 25 | 23,491,752 | 0 |

## What the measurements establish

- All 957 complete views had an exact or bracketing IMU timestamp. No internal missing frame IDs, timing outliers or motion discontinuities. Texture followed stereo by 20 native ticks in all 319 groups. Compare clocks within each recording. A stationary scene cannot resolve physical exposure delay, axis alignment, bias or extrinsics.
- USB preserves full native packets. A time cutoff can split the last packet. Replay retains the original bytes and reports that fragment separately. A complete unmatched final left view is flagged separately. No unmatched left views occurred here. Stop and startup buffering explain why a requested window need not contain exactly 20 pairs per second. IMU spans camera startup and shutdown, so dividing sample count by the requested window would overestimate rate.
- Direct Wi-Fi preserves stacked stereo JPEGs and lower-resolution texture JPEGs. Independent OpenCV validation decoded 161 stacked 1536 × 2528 and 161 color 1280 × 800 images. All channels varied. Mono means near 3/255 indicate a very dark scene. These trials establish transport, not calibration image quality.
- Automatic cooling remained enabled. Fan target 102, raw feedback 255 (RPM unknown), CPU 37–38 °C, support 30–31 °C, mono 36/35 °C. No blockage or MIPI flags. Wi-Fi STOP acknowledged in 1,835 and 2,321 ms, IMU off confirmed, zero late bytes. PC left scanner Wi-Fi. SuperSpeed USB restored to channel 0 idle, both endpoints quiet for one second.
- Operator confirmed visible LED changes during two USB cycles and the standalone Wi-Fi test with seven acknowledged indicator requests. The earlier E80 observation differed. Wireless color and precise timing remain unspecified.
- Format, strict Clippy, 64 tests and release passed. Replayed all four files and compared exported frame CSVs byte for byte. The legacy README EXStar example still fails the finalized IR Rapid format check documented in sdk-verification.md. The synthetic import, rendering and negative tests passed.

## Run from the project root

Build with cargo build --release --locked. Use a new output name under local. Keep vendor software closed, one owner, a stable scene, clear vents, normal fan and an operator nearby. Ensure free disk space. The USB runs used about 145 MB per active second. These are ambient camera commands. Do not interrupt active commands. Power off the scanner if shutdown cannot be confirmed.

~~~powershell
$d = './target/release/depthlab.exe'
. ./scripts/Assert-DepthLabLink.ps1
Assert-DepthLabLink
& $d usb --status
# Only proceed on channel 0 idle
& $d record-sensors usb 3 --monitor-fan local/demo-usb.dlfr
& $d usb --status
& $d usb --listen 1
~~~

For direct Wi-Fi follow wireless-results.md. Disconnect USB, join only the saved scanner AP and allow the scanner to settle between sessions. The wrapper checks ownership, USB absence and network state. Use the wired handoff procedure after disconnecting from the scanner AP.

~~~powershell
./scripts/Test-Wireless.ps1 sensors demo-wifi -Seconds 3
~~~

Offline commands work with either session type. Use fresh destinations. The first command can omit the output CSV. The second creates frames.csv, motion.csv and cooling.csv. The private e81 files use the session names in the table under local.

~~~powershell
& $d sensor-replay local/e81u1.dlfr local/new-index.csv
& $d sensor-export local/e81w1.dlfr local/new-tables
~~~

## SDK and format

session::record accepts Link, seconds and path. Use Report::verify after record, replay or indexed. The CLI does this automatically. The supported argument range is 2–30 seconds. Only 3 and 5 seconds were exercised here. No long runs, routed LAN or simultaneous dual-link use.

DLFR0002 starts with those eight ASCII bytes. Each block has link u8 (1 USB, 2 Wi-Fi), kind u8, zero-based sequence u64, host microseconds u64, length u32, payload and FNV-1a 64 over metadata plus payload. Container integers are little endian. Native payloads keep their original byte order. The checksum detects accidental damage. A 256-block disk queue accepts up to 256 KiB per block. Overflow fails acquisition. Incomplete files lack a valid terminal block. Existing DLFR0001 uses the original play command.

- Kind 1 carries USB image fragments or the mixed Wi-Fi stream. Kind 2 carries USB IMU data. Kind 3 carries ten bytes in cooling.csv column order after host_us, with temperatures interpreted as signed bytes. Kind 0 terminates the file with requested seconds as u64.
- Event callbacks preserve native USB packets or JPEG bodies, individual motion samples and cooling. Only consume results after successful completion and verification. Host time marks processing of the final fragment and includes buffering and command stalls. Use native ticks for association. Frame channels 0 and 1 are stereo views, 2 is texture. Stacked Wi-Fi images yield two index rows with the same tick. IMU axis columns retain native order and units.
- Brackets use wrapping 32-bit native ticks, equal endpoints for exact matches, and no interpolation over gaps beyond the observed 12 or 13 ticks. Timing deviations from 500 ± 1 ticks on consecutive frames are reported. They remain available for analysis. Test moving calibrated targets before using these associations for visual odometry.


## E96-97 - [Tracked mesh](tracked-mesh.md)

Rapid adds DLFR0002 transport/profile identifiers 3 and 4 for native USB 40 Hz with sparse texture. Original identifiers and validation remain available.


## E98-E100

RapidFill uses discriminator 5. Pause block 4 stores the complete stereo pair count as little-endian u64. Project recipes reference local recordings. See [volume projects](volume.md).


## E101

RapidFill uses 6, 14 or 32 seconds of total budget. The marker and measured post-pause dark tail determine actual duration when paused. Older Rapid profiles still require six seconds. See [scan sessions](volume.md).

## E103 � Preview boundary

RapidFill DLFR0002 event kind 5 carries one little-endian u64 count of complete stereo pairs before mapping. After verified optical response, Scan or the UI sets this boundary without restarting transport. Ordinary rebuild honors [start, pause or nominal end). Older recordings default to start 35. Preview-only files without a start event also use that fallback when opened explicitly. Older readers can reject kind 5. Pose CSV adds texture_id and texture_dt_ticks for a texture timestamp strictly within 125 ticks of stereo. Signed difference is texture minus stereo, with wrap handling. Empty fields indicate no close sample.

## E186 / Studio wireless scanning

DLFR0002 link 6 retains wireless scan bytes. Kind 5 records the end of baseline, kind 6 records exposure requests and kind 4 marks the end of mapping. Only full replay adapts wireless scan JPEGs into Studio frame events. Ambient link 2 keeps JPEG events. See [E186](e186.md).

## E187 / Wi-Fi camera profiles

An optional kind 7 on DLFR0002 link 6 precedes image data. The two payload bytes are version 1 and the nominal rate in Hz (20 full view, 25 centered crop). A missing block means 20 Hz. Unknown, duplicate and late profiles fail. Counts are wire counts. The live color sampler does not alter identifiers or the saved JPEG stream. See [E187](e187.md).
