# Hardware trials · firmware 1.71 · Windows USB

All tests were CLI-only on the DepthLab side. User operated EXStar for the reference preview. No reconstruction. Test the firmware, target and link combination at hand before generalizing. For prerequisites and field definitions see [hardware](hardware.md).

## Repeatability protocol

Use one idle, supervised scanner with EXStar and its services closed. Run the release build from the repository root in PowerShell. Use fresh paths under local. Run one command at a time. For active tests keep a stationary matte target in view and the optical path clear. Verify that identification, mode and link are correct before every burst. Preserve stock protections. Do not use device acknowledgements as optical proof. The host can attempt cleanup on ordinary errors but cannot guarantee it after forced termination, disconnection or a stalled HID call. Power down if stop is uncertain.

| CLI or script | Procedure and criteria |
| --- | --- |
| usb --health | Record before EXStar startup, allow seven seconds for idle, compare UI and scanservice callback, close EXStar normally and repeat. Check for level transitions separately |
| scripts/Test-Session.ps1 | Two trials of each query. Print host elapsed ms/state until idle. Poll cadence limits timing resolution |
| usb --indicator-test | Two groups of eight logged green indication requests at 1 Hz. Observe LED, compare state after requests and after eight quiet seconds. No camera activation |
| usb --imu-test local/test.bin | Check quiet 0x84, enable IMU for two seconds, disable, drain and read switch. Use --imu-motion instead for 75 seconds. Keep still at beginning and end, perform distinct tilts in the middle |
| imu-csv local/test.bin | Raw axes and packet timestamps. scripts/Measure-Motion.ps1 local/test.bin reports vector magnitude and tick gaps |
| scripts/Test-ScannerWifi.ps1 | One saved EINSTAR profile on a disconnected Wi-Fi adapter. Connect twice and release the scanner connection after each check. Compare USB telemetry separately. Requires English netsh output |
| scripts/Test-Optics.ps1 trial01 | Explicit active experiment. Ambient, texture strobe, infrared, ambient. Stop at any error. Check state and quiet inputs after each. Compare the last four means across like channels and inspect actual images. Repeat using a fresh name |
| inspect local/trial01/ambient/ep83.bin local/images | Print per-plane CSV and optionally render last complete frame per stream. Grayscale contrast scales independently. UV and VU files use the same provisional color matrix. The known orange pencil supports UV. Compare raw statistics before comparing visual brightness |
| scripts/Compare-Optics.ps1 local/trial01 | Offline counts, last four means, peaks, black frames, ID breaks and counter anomalies. Compare against ambient before and after. Flat channels are inconclusive even if the run completed. |
| trace LOG | Offline TX2 header validation. Check begin/end, active mode and vendor error timestamps separately |

Each illumination test uses the existing camera stop guard, a paired off request on exit and a nominal 450 ms read window. Timings refer to host reads, not measured emission durations. The texture and IR tests are separate. There is no standalone blue laser control in this build. The laser mode has a distinct transport, exposure and timing configuration. A guessed camera mode cannot serve as a control test.
