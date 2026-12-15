# DepthLab • SDK verification record
14 December 2026 • E52–E60 • EINSTAR 2 V1.71 • Windows SuperSpeed USB

## What changed

Rust can request two built-in scanner sounds, switch automatic exposure, vary texture gain, read three saved calibration fields and firmware, validate offline camera records, and check IMU continuity. These are experimental CLI operations. They do not establish complete SDK coverage. No new illumination, calibration, firmware, driver or network changes were made in this pass.

## E52 • Ambient endurance and cooling

The 300.000 s stream processed 44,027,104,926 bytes, 5,999 complete matched stereo pairs and 5,998 texture frames. The decoder waits for a following header and does not count an unconfirmed tail. The count difference is within the bounded test allowance. The strict stream decoder did not report a break. Retained decoder capacity stayed at 9,902,209 bytes for all 300 progress/final reports. That figure excludes transfer queues and other process memory.

All 1,203 cooling samples reported blockage and MIPI zero and raw feedback 255. CPU readings spanned 36–41 °C and support 30–31 °C. The target was 102 on 581 samples, 127 on 606 and 153 on 16. The first 127 appeared 38.1 s into the run. All 16 samples at 41 °C had target 153. Four near-transition samples crossed the typical 39/40 boundary. This supports temperature-linked stock control. It does not establish RPM, airflow, exact thresholds or a general thermal limit. After stop the target returned to 102. Both endpoints were quiet.

## E53 • Calibration files and camera identity

The new ccf command checked four 184-byte camera files in each of CalibFile, FAST, laser and mix, before and after E49. All 32 parsed as 23 little-endian doubles with finite fields, positive focal values, nonnegative error, orthogonal row-major rotation and determinant near +1. Center separation using −RᵀT changed from 96.72182911 to 96.71636585 in native units. Same-name files in the four directories had one distinct hash per snapshot. The 256-byte ROI text decoded to 192 bytes. The three 8,896-byte laser files remain opaque. Matching cached files do not prove which profile the scanner uses.

Using the printed 9 × 6 grid at 11 mm spacing, fit one pose per recording from the left image only. Compare held-out cameras under both assignments and both orientation conventions. Trials 07, 10, 11, 14, 18 and 19 gave the same winner for both snapshots. Use mono0 as left, mono16 as right, and native sensor orientation with the omitted first mono row accounted for. For upright preview coordinates this means x′ = 1535 − x and y′ = 1263 − y for mono, x′ = 1919 − x and y′ = 1199 − y for texture.

| Chart | Left RMS px | Right RMS px | Texture RMS px |
|---|---:|---:|---:|
| 07 | 0.208 | 0.673 | 0.688 |
| 10 | 0.197 | 0.627 | 0.634 |
| 11 | 0.214 | 0.855 | 0.852 |
| 14 | 0.210 | 0.945 | 0.959 |
| 18 | 0.242 | 0.963 | 0.997 |
| 19 | 0.232 | 0.971 | 1.003 |

Table uses post-calibration FAST parameters and a five-coefficient OpenCV distortion model ignoring tiny skew. Other assignment/orientation combinations missed texture by at least 80.86 px RMS. The earlier snapshot scored slightly better on these images. These are repeated observations near one range and include pre-calibration captures. A fitted grid corner and a hand-measured 326 mm housing distance have different origins. No absolute range or 3D accuracy conclusion follows.

## E54 • Saved calibration reads

A health query briefly changed session state. Two immediate attempts refused busy USB. After settling, two fresh sessions read the same firmware and three fields twice per session with matching checksums, lengths and bytes. Stored time decoded as eight little-endian bytes after Base64, consistent with Unix seconds. Local time 19:18:17 matched the E49 vendor success and write within the same second. The 140-byte calibration record decoded to 105 bytes, the 32-byte board field to 23. These do not reproduce the full host CCF files. Keep all three private. No generic address reader or persistent writer was added.

## E55–56 • Texture gain and automatic exposure

Means below are medians of the last seven full texture-frame means per interval. The command position uses the host receive offset. Buffering limits latency conclusions. Chart and overhead light stayed as found.

| Trial | First manual | Automatic | First reset | Delayed repeat |
|---|---:|---:|---:|---:|
| Exposure only 1 | 12.165 | 81.387 | 27.262 | — |
| Exposure only 2 | 12.176 | 82.399 | 27.612 | — |
| Gain and exposure 1 | 13.570 | 81.768 | 27.397 | — |
| Gain and exposure 2 | 13.471 | 80.879 | 27.115 | — |
| Delayed 1 | 13.443 | 81.666 | 25.993 | 13.099 |
| Delayed 2 | 13.252 | 81.228 | 25.531 | 12.952 |

Gain 200 → 650 → 200 → 650 → 200 produced 30.615 → 42.494 → 29.950 → 42.656 → 30.129 and 30.876 → 42.709 → 29.923 → 42.490 → 29.875. Each mono channel varied by less than 0.02 mean codes within each trial. The mono signal was very dark, limiting sensitivity to small effects.

On six starts, enabling texture AE at ~900 ms produced peaks 87.25–88.62, then a plateau near 81–82. Disable at ~3500 ms plus one manual request failed the 10% restoration check on all six trials. Reissuing disable, gain 200 and exposure 1000 at ~4200 ms passed twice, within 3%. The CLI finishes with AE disabled and the experiment reference gain 200 and exposure 3000. These are fixed reference settings, not readback of arbitrary incoming state. The delay is one working example. The cause, minimum delay and readback remain open. All 184 cooling samples from the eight short trials had target 102, CPU 37–39, feedback 255 and zero blockage/MIPI. All stopped cleanly.

## E57 • Historical evidence and sound

- Across the available sync logs, 77 wired sound requests in 13 files passed checksum validation. Mode 2 selected ca.pcm 61 times during calibration. Mode 1 selected fail.pcm 16 times. Eight other PlayAudio calls lacked that wired pairing, including two mode 3 calls. No mapping assigned to those. Rust requested ca, fail, fail, ca eight seconds apart. All four were acknowledged. The owner described a select sound and two familiar connection boops, then clarified one sound was omitted and the order seemed consistent. This supports the mapping. The filename alone does not signal connection failure. Duration, pitch, volume, acoustic source isolation and normal triggers still need independent checks.
- Four recordings passed both Rust and independent NumPy motion checks. 91,710 samples, 18 low-word rollovers and no steps outside 12 or 13 after combining the two words high first. Effective rates were 804.471, 804.429, 804.361 and 804.355 samples/s using host arrivals. Units and physical axes remain provisional.
- Strict replay passed 33 of 51 historical bursts. Ten had flat planes, five lacked enough complete images, three had timing or ID discontinuities. Chart 04 had a 486-tick texture interval and wall05 and wall06 had stereo ID jumps. These include deliberately different old conditions. Keep failures visible. Do not use this as a production failure rate.
- Five archived optical sequences had no within-channel ID gaps. In 05 and 06, white changed texture from 6.10 and 5.61 to 78.56 and 78.20. IR changed mono means from under 0.9 to 11.93–12.69 and both returned below 0.9. Runs 02–04 did not show equivalent IR response. No light was fired to obtain these comparisons.

## E58 • Indexed replay

Python sidecars covered 5,045 complete records and 12,328,749,917 bytes in 19 chart captures. All offsets, channels, IDs and ticks matched independent Rust exports. SHA-256 matched on reverse-order seeks. Synthetic truncation excluded an unconfirmed tail, a flipped pixel failed integrity and a damaged boundary was rejected. Hashes detect changes after indexing. They cannot establish that original sensor data were correct. A production Rust recording format remains open.

## E59 • Session and regression checks

Keys, modes, health, limits and ranges each entered state 1 twice. The first observed return to state 0 took 3.943–5.858 s with polling overhead. All ten passed the 10 s timeout. A status check alone can still report idle. Query the state before starting a new operation.

The README keyboard project now reports near mode with zero frames. A second near project and two different-sized far projects also failed the original strict import contract. No files were altered or guessed into the old format. A replacement temporary synthetic fixture passed valid audit and PNG export and rejected out-of-bounds, wrong-mode and one-byte-short inputs. The original real keyboard audit cannot be reconfirmed from those files.

## E60 • Reference restart and release

One fresh 60 s ambient stream after all gain and automatic trials processed 8,799,549,726 bytes with 1,199 pairs and 1,198 texture frames. Last texture mean 27.92 versus 28.44 at the end of E52. Retained decoder capacity 9,902,209. Stock cooling target 102 or 127. The final status was channel 0 state 0 with no bytes on 83 or 84 in a one-second check. No ongoing acquisition.

All 45 Rust tests passed with offline locked dependencies. Formatting, Clippy with warnings denied and release build passed. A simulated 72,000-frame counter sequence exercised both wraps and strict timing boundaries. This simulates one hour of counters only. Longer physical endurance and concurrent acquisition remain open.

## Reproduction notes

Use the repository root. Offline scripts use the private local recordings from this machine. Python is for verification only. NumPy and OpenCV are needed for the geometry check, NumPy for evidence.py. Keep serials, calibration records and captures private. New destinations must be unused. Run Python with assertions enabled.

~~~powershell
$d = './target/release/depthlab.exe'
& $d ccf local/e49/after/FAST
& $d verify-imu local/motion02.bin
python scripts/chart-projection.py
python scripts/evidence.py "$env:ProgramFiles/Shining3d/EXStar Hub/syncservice/log"
python scripts/stream-evidence.py
python scripts/index-evidence.py local/new-index
python scripts/test-import.py
./scripts/Replay-Bursts.ps1
~~~

Hardware operations are separate. Close vendor applications, verify the idle link and keep firmware cooling enabled. Use scripts/Test-Camera.ps1 with profile stream300 or stream60 for ambient endurance. Use scripts/Test-CameraSteps.ps1 with plan texture-gain or auto-exposure and a fresh scenario for the final sequences. Earlier failed reset sequences are historical controls. E55 and E56 statistics use the original private log names. The two fixed sound requests are usb --audible-cue calibration and usb --audible-cue failure. Both produce sound and require idle USB. The fixed metadata command usb --calibration-info NEW_DIR creates a private directory and can transiently change connection status. Wait for idle before another operation. Check status and a quiet listen after hardware work.
