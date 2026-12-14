# Track A · Independent acquisition

Success requires fresh, target-dependent IR Rapid frames with stock firmware on Windows without SHINING 3D host software. Verify repeatable start/stop, timestamps, calibration access and reconnect. A USB claim, an HID report or a project import cannot satisfy this test.

## Current evidence

The [official SDK table](https://support.einscan.com/en/support/solutions/articles/60001009796-einscan-scanners-sdk) lists the original EINSTAR alongside EXStar v1.0.6.0 and directs developers to request SDK access through an account manager. The [EINSTAR 2 download center](https://www.einstar.com/pages/download-center-einstar-2) does not confirm a standalone SDK for this model. The [button instructions](https://docs.shining3d.com/exstar-hub/1.2.0/einstar2/en-us/device/) document preview in a scanning workflow. They do not establish that a button press starts autonomous streaming.

The observed active configuration contains USB networking (0 and 1), a vendor-specific bulk interface (2) and HID (3). No USB Video Class interface was advertised. See E14 below for partial framing of endpoint 0x83.

## Repeatable checks

Close EXStar normally. Confirm that the scanner is idle and vendor host processes are absent before the explicit checks. Keep personal recordings outside Git.

~~~powershell
cargo build --release --locked
.\target\release\depthlab.exe usb
.\target\release\depthlab.exe usb --listen 5
~~~

For the button experiment, run the following in separate terminals. Once both checks are running, briefly press the scan button once. Record indicator changes and elapsed times.

~~~powershell
.\target\release\depthlab.exe usb --check-button
.\target\release\depthlab.exe usb --listen 30
~~~

The bulk reader claims interface 2, submits concurrent IN reads and counts bytes for 1 to 30 seconds or 32 completions per input. The Windows HID diagnostic selects only the scanner collection and counts up to 64 reports over 60 seconds. Both consume any input they receive. Neither writes a vendor payload or saves data. A silent interval only establishes that the host received no data under those conditions.

## Manufacturer inquiry draft · unsent

Subject — EINSTAR 2 standalone USB acquisition for a Rust application

I own an EINSTAR 2 and am building a Windows x64 Rust application for mapping rooms with IR Rapid. Can you confirm whether the EINSTAR 2 specifically supports host-controlled USB acquisition without EXStar Hub, SnSyncService, scanservice or proprietary host libraries?

Is there a documented startup and shutdown sequence, device protocol or SDK for obtaining timestamped depth or stereo frames, camera calibration and optional RGB? Can acquisition continue while tracking is lost? If an SDK is required, which runtime components, accounts, licenses and redistribution conditions apply? I would appreciate a minimal standalone capture example and the supported firmware versions.

## Decision

A documented firmware interface with no host runtime would meet the dependency goal if fresh capture passes. An SDK requiring proprietary host components could be a comparison tool only. If the manufacturer has no such interface, keep standalone status unresolved and assess further research separately.

## E12 · Rust host interface

The TX2 hardware plugin records HID messages and labels in the syncservice log. E12 initially implemented two query types. See [hardware](hardware.md) for subsequent work. Run with EXStar closed, one idle scanner and its normal USB driver.

~~~powershell
.\target\release\depthlab.exe usb --status
.\target\release\depthlab.exe usb --camera-limits
.\target\release\depthlab.exe usb --status
Start-Sleep -Seconds 5
.\target\release\depthlab.exe usb --status
~~~

The status client owns a HID handle. Requests use Windows HID report ID 0x30. Replies are checked for operation, declared length, wrapping byte sum, result, shape and sensor selector. The observed device returned connection status before channel. The two sensor dimensions are big-endian. A query can affect session bookkeeping even without sending a setter. Let state settle before opening EXStar. No arbitrary command interface.

Observed startup order in vendor logs was HID connect-status query, channel open, device properties, state machine and connected callback. The service created a heartbeat thread and a separate device-online thread. Disconnect logs show failed heartbeat reads about 200 ms apart. That may be retry timing. ScanIndication was sent once per second during idle and preview. Its necessity for maintaining a session remains unknown. Preview has its own capture thread and trigger sequence.

## E13 · Offline header audit

Use `depthlab trace LOG` on a saved SnSyncService text log containing wired preview records. Only summary counts are printed. The parser cross-checks the 64-byte header against the plugin labels. One camera maximum is 1536 × 1264, or 1,941,504 positions. Logged type 0 declares 1,941,441, a difference of 63. Do not assume a byte per pixel or add 63 without a captured payload to verify the framing. Type 7 has an unknown purpose. No direct depth interpretation follows from header size.

## E14 · Ambient USB burst

Windows only. Close EXStar and check for vendor processes before the active command. Use one idle scanner aimed at a stationary object. The CLI checks the device and connection state but cannot detect another app reliably. Choose a new folder and new output filenames.

~~~powershell
New-Item -ItemType Directory -Force local | Out-Null
$cli = '.\target\release\depthlab.exe'
& $cli usb --ambient local\trial
Start-Sleep -Seconds 5
& $cli usb --status
& $cli usb --listen 2
& $cli texture local\trial\ep83.bin local\one.png
& $cli stack local\trial\ep83.bin local\mean.png
~~~

This changes the camera mode, period and exposures, requests illumination off and triggers cameras. No prior settings are saved. The read loop ends by 2.6 seconds or 96 MiB per input, plus separate setup, HID reply and shutdown time. The program attempts stop and pipe close on ordinary errors. Forced termination or disconnect can interrupt cleanup. If stop is unconfirmed, power off the scanner. Confirm state 0 and quiet inputs before switching applications. Raw data stays private under local/. Only the first ten headers print. A successful control exchange alone does not imply usable images.

The texture and stack commands are offline. Search for validated type 7 headers followed by another header exactly 3,456,065 bytes later. Interpret the 2,304,000 bytes after the 64-byte header as 1920 × 1200 brightness. The remaining 1,152,001 bytes are unresolved. The final incomplete or unconfirmed packet is skipped. Stack requires six consecutive nonblack frames at the end. Both previews stretch contrast to the 99.9th percentile. Type 0 sensor 0 and 16 often pair by frame ID. Their observed strides are 1,941,504 and 1,941,505 bytes. Do not assume the declared length is the payload length.
