# E90 · Stationary stereo in DepthLab Studio

## Use

Build the release workspace from the repository root. Run target/release/depthlab-studio.exe and open IR-case-06 in the local library. Choose Build 3D from stereo pair. The display counts pairs from one. The CLI counts from zero. IR-prefixed takes open at the highest horizontal contrast in the downsampled left view. Check the displayed pair before reconstruction. The selection heuristic can prefer a high-contrast ambient frame.

Drag to orbit, right drag to pan, wheel to zoom. Switch color modes for original left depth, local match correlation or left intensity. The fit-to-view scale uses robust coordinate percentiles. Zoom out to inspect outliers. Select two visible points to measure their straight-line distance in native units. Reset clears selections. Far clip acts on the original left camera Z, independent of orbit. Export full PLY includes every accepted point, even when clipped. Existing exports are never overwritten.

## Algorithm

Use the three post-E49 FAST files. Stereo uses left and right only. Decode native USB frames, require equal frame ID and ticks, skip damaged mono header row but restore its coordinate offset. Rectify onto a shared 768 × 632 grid with focal length 660 and X parallel to the optical center baseline. Inverse sample through the calibrated distortion model with a separable low-pass filter before decimation. Stereo geometry never uses preview pixels.

Scan 65 through 396 disparity pixels. Compute 11 × 11 zero-mean normalized cross-correlation using sliding sums in parallel row blocks. Reject search limits, flat or invalid windows, scores below 0.72, competing peaks within 0.065 beyond two pixels, reverse disagreement above one pixel and weak neighborhood support. Refine disparity by fitting a brightness-adjusted blend of adjacent patches with a parabolic fallback. Reproject to original left camera axes in native units. Correlation is a similarity score, not a probability. No filling of missing areas. Single-view occlusions, highlights, repetition and correlation near edges can cause holes or false surfaces.

## Offline reproduction

~~~powershell
$d='./target/release/depthlab-studio.exe'
$files=(Get-ChildItem local/e86a/pose*.csv).FullName
& $d --board-check @files
& $d --cloud local/IR-case-06.dlfr 3 local/new-case.ply
& $d --preview local/IR-case-06.dlfr 3 local/new-case.png
~~~

Use fresh destinations. Private IR-case-06 was imported from local/optics06/ir-test/ep83.bin with the existing CLI import-raw. The CLI also accepts ep83.bin for offline diagnosis. Wi-Fi geometry remains disabled pending orientation and scaling checks.

## Results

- Synthetic point projections round-trip through 15 poses. Tests check integer disparity, a 14.35 pixel interpolated shift, blank rejection and wrong-size input.
- E86 original board observations across 15 poses gave vertical RMS 0.029–0.241 rectified pixels per view. Worst individual discrepancy 1.317 px. Triangulated outer marker span 192.256–192.614 against six assumed 32-unit pitches. This validates identified correspondences separately from dense matching. It is not an independent metric accuracy certificate.
- Saved optics05 and optics06 IR bursts, zero-based pair 3, yielded 173,225 and 172,701 points with median left Z 351.881 and 351.906. First dark optics06 pair rejected. The initial 149,296-point optics06 result had visible disparity banding. Pre-filtering and subpixel blend refinement reduced the artifact.
- Studio opened the imported recording and built the cloud. Offline PLY and PNG exports use the same geometry. No scanner calibration or firmware writes.

## Acquisition and next steps

The optional USB IR snapshot reuses the existing three-second optics trial with a nominal 400 ms IR window, automatic firmware cooling and host diagnostics. It requires explicit operator readiness, EXStar closed, SuperSpeed, normal fan and unobstructed vents. Use a stationary matte subject, clear optical path and stay behind the device. No blue laser, IMU or continuous illumination. It stores raw data and a DLFR0001 import. Keep space for both. Check idle and quiet after any error. The ambient take remains DLFR0002. Next work is multi-pair registration, tracking loss detection, fusion, multi-view texture and meshing. Preserve measured clouds separately.

## E91 - First supervised Studio IR scan

One three-second SuperSpeed USB take. IR start at 850 ms, off acknowledged at 1258 ms. Both mono streams returned to baseline. All 12 active cooling checks had target 102, raw actual 255 (RPM unknown), no blockage or MIPI flag, CPU 34-36 C. Idle and quiet verified. 59 complete pairs, 59 texture frames including the initial black frame. Zero timing outliers in Studio. Exclude the incomplete 786432-byte tail.

Rebuild from the saved IR take using --cloud with zero-based indices 18 through 24. Accepted counts in order were 193159, 192978, 193113, 193303, 193532, 193100 and 193029. Median correlation ranged from 0.9336 to 0.9339. Studio pair 23 (CLI 22, sensor ID 55) had the most points and median Z 257.8368 in native units. The central face and portions of the background are visible. Most of the lower foreground seen in the camera is absent in depth. Check stereo overlap and disparity bounds on the saved data before assuming a cause. No registration, fusion, metric reference or surface completion.

## E92-93 - [Stationary and live depth](live-depth.md)

The current search range, fallback patch, seven-frame command and real-time GPU implementation supersede the E90 search parameters above.
