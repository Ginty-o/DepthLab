# DepthLab • SDK review and working scope

December 14, 2026 • E76–78 • EINSTAR 2 firmware 1.71

## Current decisions

Use individual gestures and preserve the three native fields. Combined gestures have ambiguous ordering and are outside scope. Do not schedule another button or room-light trial. E67 validated a repeatable response to light changes. It could not identify the exact exposure curve, flicker handling or how Hub coordinates illumination. Use manual reference settings and the E56 second application on AE recovery where appropriate. No requirement for perfect Hub brightness parity at this stage.

The owner removed endurance, battery characterization and extra power tests. Firmware manages the battery. Keep fan and temperature checks for all imaging. Hold additional hardware compatibility until needed. No GUI or scene reconstruction yet. Move motion estimation to the calibration workflow. See the separate wireless plan for direct and indirect transport.

## E76 • Rust control and recording

The depthlab_usb::sdk module exposes Controls for link, health, buttons, fan, modes, camera ranges and limits, saved/live white balance, calibration reads and stock cues. Acquisition supplies borrowed whole frames via a short callback. The Usb adapter retains the existing guarded ambient setup, cooling and shutdown checks. Higher-risk experimental routines remain explicit. No cross-process lock or implemented network transport. Keep EXStar closed. Check ownership separately before opening USB. Static unit Usb does not hold exclusive ownership.

From the repository root with a fresh release build and new output names, in PowerShell

~~~powershell
$d = '.\target\release\depthlab.exe'
# Offline
& $d import-raw local/e70a/ep83.bin local/board.dlfr
& $d play local/board.dlfr
& $d play local/board.dlfr local/board-complete.bin

# Active, stationary target and operator ready, clear vents, normal cooling
. ./scripts/Assert-DepthLabLink.ps1
Assert-DepthLabLink
& $d usb --status
# Continue only from idle channel zero with storage available.
& $d usb --record-ambient 3 --monitor-fan local/ambient.dlfr
& $d usb --status
& $d usb --listen 1
~~~

Record requests 1–300 seconds. Only the three-second recording was hardware-tested in this revision. Allow about 150 MB/s of storage. A DEPTHLAB_STOP_FILE cancellation exits with error and no valid footer. Output creation is exclusive. Treat files from errors as incomplete, including raw exports if replay fails. Replay is unpaced and delivers each packet via callback. DLFR0001 has a bounded 24-packet writer queue, little-endian length, FNV-1a 64 payload checksum for accidental corruption and full TX2 bytes. A zero length marks the footer with five little-endian u64 values for payload bytes, discarded partial tail and three queue loss counts. Footer and ordering are not authenticated. No wall clock, IMU or calibration embedded yet.

Channel order is left mono candidate, right mono candidate, texture. Missing IDs are gaps observed among stored packets. Queue loss is independently counted and may explain those gaps. Do not sum them. Full queues reject the incoming whole packet. Raw imports use blocking writes. The live USB path retains strict source ID, stereo, flat-frame, stall and cooling checks. A source ID gap aborts capture with an error. Imported files can report gaps through to completion. Only texture tick jitter with intact IDs is advisory in the recording path. Existing diagnostics remain strict.

- Live e76a saved 59/59/59 packets, 433,005,366 payload bytes and excluded 1,310,720 bytes of partial tail. All first deltas 500, zero queue losses, gaps, repeats or timing anomalies. CPU 37–38°C, support 30–31°C, target 102, actual raw 255. No blockage or MIPI error. Replay matched. The older burst verifier counts 58 texture packets on raw export because it requires a following header to prove each boundary. DLFR has explicit lengths and checksums.
- E70a import and playback gave 100/100/99 packets. Independently compared all 730,451,335 output bytes with the original prefix. Remaining 1,048,576 input bytes were partial. Format, strict lint, 52 Rust tests and release passed. CLI queries for link, fan, modes, keys and saved balance succeeded. Temporary busy after queries cleared to idle. Both USB inputs quiet.

## E77 • Startup and Hub laser settings

Run python scripts/startup-audit.py. Five logged texture sequences from the available December 14 sync logs gave first intervals of 500 ticks. Group boundaries use a host gap over one second or a nonincreasing ID. The two earlier sessions had one later delta each of 486 and 487. The two calibration sequences had no consecutive-ID outliers. The laser session had one 516 delta and four nonconsecutive ID boundaries. Log omissions cannot establish device loss. All 31 comparable local raw captures started at 500. The E69a 440-tick observation was in a diagnostic log with IDs 2586 and 2587. The exact event was not reproduced in the Hub sample. Its cause remains open. Preserve timing and black startup frames for subsequent filtering.

Computer-use inspection of the existing Hub 2.1.0-14 Laser Scan project while stopped showed Markers selected, Global Markers available, 0.10 mm resolution, Normal selected and Reflective available, Brightness, Acquire Texture enabled, Data Quality Indicator, Outdoor Mode, Local Enlarged View and View Lock off. No line selector visible on that panel. No new preview or setting changes. E72 log mode 3 is still the only correlated mode in the two earlier trials. Neither the file names left25, right25 and parallel7 nor the target choices prove a physical line configuration. Independent laser capture and laser plane calibration remain open.

## E78 • Offline calibration rehearsal

Run python scripts/calibration-replay.py with NumPy, OpenCV and the private E49/E70/E71 fixtures. The E49 SyncService log shows IMU reception disabled, switch set to 0 at 19:14:54 and no observed enable afterward. No corroborating IMU calibration entry was found in the matching app logs. This does not exclude internal firmware activity.

The offline workflow fits the board pose in the left camera and projects through the saved E49 FAST geometry into the other views. Both poses returned 40 rings on all three cameras. Fixed pitch 32 gave worst RMS 0.993 pixels. Relative board rotation only 3.57 degrees. These are regression fixtures used in detector development. They cannot independently determine all intrinsics or certify accuracy. E71 had up to two clipped channel samples out of 172,800 per frame, rounded away previously. Reject clipped pixels and flag above 0.1% clipped samples. Central preview RGB normalization fitted on A yielded B means 91.766/91.662/91.761, maximum relative difference 0.1132%. This is a consistency test under one lamp, not device white-balance registers.

Next calibration session should keep the matching board fixed, move the scanner through several tilts around different axes and distances, and include still intervals before and after. First prove simultaneous image and IMU delivery. Preserve both native clocks and host monotonic timestamps. Use board-based visual odometry to estimate rotation, gyro bias, scale, clock offset and sensor alignment with independent held-out poses. Record uncertainty and decline poorly conditioned fits. Then perform the separate white-reference step on the factory reverse face under controlled lighting. Store candidates on the host, compare with unchanged factory results, and avoid calibration writes. No motion parameters can be fitted from the existing unrelated IMU runs and two repositioned board views.
