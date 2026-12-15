# E84 · Guided three-camera calibration

Read [calibration feedback](calibration-feedback.md) for E85 startup, automatic retakes, sound, quality.md and the supervised white-light option.

DepthLab has an ambient USB capture guide and an offline candidate solver. The approximate distances and slopes are our own choices based on the owner's workflow description. EXStar's earlier calibration logs contain optical activity and a separate white-reference phase. Ambient mode keeps the emitters off. It never uploads calibration or changes a vendor file.

## Use the guide

From the repository root on Windows, build with `cargo build --workspace --release --locked`. For an authorized run, close EXStar, connect SuperSpeed USB and place the matching factory board dot side toward the scanner. Use steady overhead light, clear vents and check for normal fan sound. Stay present. Choose a fresh label.

~~~powershell
./scripts/Start-Calibration.ps1 -Scenario board01 -UntilDone
~~~

- Keep the entire pattern in frame. Slide slowly toward or away from the scanner. The growing yellow ring means you are getting closer. The three teal bands correspond to approximately 325, 375 and 430 mm from the left camera along its optical axis. The range is provisional and differs from a tape measurement to the housing.
- Start roughly square and sweep from about 13 to 17 inches. Each completed ring disappears. Once flat is complete, tilt toward any teal arm. Every quadrant has independent near, middle and far rings. Switch arms anytime. Alternate sweep direction to save travel. A faded yellow marker indicates an estimate or brief tracking gap. Slow down briefly if dots blur.
- Pause capture suspends saving while cameras continue. Esc or Stop USB requests shutdown. Stay until USB idle. Use -Resume for a compatible incomplete session. The timer measures the current capture segment only. Close the window for the launcher's final status and quiet check. Preserve private CSVs under local/. Investigate any stop error before reuse.
- After a clean stop with all 15 views, the guide automatically fits a limited profile into candidate.json inside the session directory. It cannot overwrite a file or apply a profile. A failure leaves observations intact. Use a fresh session for this policy. Older sessions may fail resume validation.

## How acceptance works

Three parallel detectors average the latest two frames per camera. A rendezvous channel skips stale work. A partial fit with at least 24 observed marker IDs and under 3 px pooled error can drive the overlay. A faded dot may persist for up to 450 ms. E88 requires all 40 measured IDs in each of three cameras. See the [scan app UX handoff](calibration-ux.md). Skip results over 800 ms or above 1.8 px RMS in any camera.

Flat accepts up to 14° on either axis relative to the approximate optical bisector. Its ranges are 285–347, 347–408 and 408–500, with at least 12 depth units between accepted views. The median flat orientation sets zero. The largest absolute pitch or yaw component selects a quadrant at 6–28°. In each quadrant accept 285–365, 333–423 and 390–500 with at least 20 depth units between observations. Overlap goes to the nearest eligible unused nominal ring. No countdown. Preserve the final solver coverage checks.

## E84 · Distance rings in every quadrant

A full 15-view sweep took **20.799 seconds** from the first displayed camera frame to the final CSV save. The stream stopped at 20.886 seconds. This is one measured run, excluding initial connection, camera shutdown checks and profile fitting. A separate limited fit on those files took about 74 ms. USB returned to channel 0 idle with zero bytes on both inputs in one second. No light commands or profile writes to the scanner.

| Group completed | Cumulative time | Sites saved |
|---|---:|---:|
| Flat | 2.911 s | 360 |
| Right | 7.377 s | 720 |
| Bottom | 12.618 s | 1,080 |
| Top | 18.049 s | 1,440 |
| Left | 20.799 s | 1,800 |

E84 A took 31.611 seconds with distance rings on flat only. E84 B restored all rings at the owner's request and added partial pose feedback. Order, practice and movement differed. The earlier E83 collection used 60 s plus 299.412 s, including time with the board removed. The new timings do not establish a controlled speedup factor.

The E84 B log sampled 22 fits. Eleven had all three marker sets and ten additional samples supplied a partial pose for display. Mean sampled latency from frame handoff to UI processing was 103 ms. These sparse samples are not a per-frame tracking rate. The 417 stereo pairs and 416 textures streamed with 84 active cooling checks, CPU 38–40 °C, target 102–127, raw fan 255, no blockage or MIPI flags. Raw 255 cannot confirm RPM.

Five-fold image RMS for the limited candidate was 0.835 px against 0.838 for the cached seed. Across the five separate older views it was 0.798 against 0.776. Keep the existing profile active. The small regression warrants new physical tests before deployment. The post-stop automatic fit was added after the timed run. Offline fit-session produced a byte-identical candidate to the CLI and rejected a second write.

Reproduce the comparison with `python scripts/calibration-compare.py local/e84b`. The previous script default still compares E83 D. Standalone limited fit uses `depthlab-guide fit-session FAST SESSION` with the real seed and session directories. It requires 15 CSVs and creates a new candidate.json.

## Offline verification

~~~powershell
$cal = './target/release/depthlab-calibration'
$guide = './target/release/depthlab-guide'
$seed = 'local/e49/after/FAST'
& $guide simulate
& $cal synthetic
& $guide check $seed local/e83b/ep83.bin
& $guide review $seed local/e83b/ep83.bin
python scripts/calibration-synthetic.py
~~~

The Python comparison requires OpenCV, NumPy and a private cached FAST seed. Use separate calibration and unseen evaluation sets from the same hardware and camera configuration.

~~~powershell
$poses = @(Get-ChildItem local/board01/pose-*.csv | ForEach-Object FullName)
& $cal inspect $seed @poses
& $cal solve $seed local/candidate01.json @poses
& $cal evaluate local/candidate01.json local/unseen/pose-01.csv
~~~

For a closed window, use `& $guide validate-session $seed local/board01` offline. For a supervised continuation on the same physical hardware use `./scripts/Start-Calibration.ps1 -Scenario board01 -Resume -Seconds 60`. The loader requires consecutive private CSVs, recomputes each observation using the supplied seed and replays the fit and ring checks before opening cameras. It cannot confirm hardware identity. Use -UntilDone in place of -Seconds 60 to continue until all rings clear, manual stop or a diagnostic fault. Steady white requires explicit supervised use. Cooling checks run every 250 ms and the stream checks for stalls. A nonzero raw fan value of 255 cannot confirm RPM. Resume uses a separate log and leaves previous observations intact.

## Model and limits

C3 fits board poses with the left camera fixed. The model uses centered, flipped E82 grid coordinates at provisional pitch 32. XYZ Euler rotations use radians. Extrinsics map left points via R X + t. Camera parameters are fx, fy, cx, cy, k1, k2, p1, p2, k3 with zero skew. The cached E49 FAST files supply initialization. Inspect fits all cameras jointly, so residuals differ from an E82 left-only pose check.

C4 jointly fits 39 shared parameters plus six per view by damped least squares. Require 12–40 distinct validated views. Check approximate spread on initialization and final coverage of at least 60 depth units and 0.18 radians about each tilt axis. Check convergence, plausible parameters, RMS at most 2 pixels per image and maximum absolute component 6 pixels. Candidate JSON uses a fresh path. Keep separate unseen board poses and an independently measured reference for comparison before considering any use. Low image error alone cannot establish physical scale. Laser planes, white balance, IMU alignment, optical synchronization and reconstruction are outside this fit.

## E83 evidence

- Raster simulation recovered 15 poses through the native detector with joint RMS 0.044, 0.047 and 0.032 px. A separate Rust test shuffled distance order and displaced targets by up to 21 units at 6.4° tilt. A biased seed underestimated the tilt span, so the full coverage requirement now applies after optimization.
- OpenCV independently projected 15 noisy poses with Gaussian sigma 0.1 px. The held-out noiseless view yielded 0.015, 0.011 and 0.016 px RMS after refitting pose. Largest intrinsic discrepancy among focal lengths and principal points was 1.412 px. Baseline error was −0.028 native units. These are simulations.
- E70 A/B, E82 C and E83 B passed four disjoint stationary windows each. Maximum change was 0.242 px or less. The dim retry rescued the third E83 B left window. Eight non-board or clipped controls rejected. E82 D/E still supply approximate range without saving.
- Earlier live trials saved zero and one view respectively. E83 D accepted all three flat bands within about 17 seconds at 332.12, 353.62 and 418.20 units. Per-camera RMS ranged from 0.641 to 1.023 px. The owner removed the board during the transition to the top pass. Offline reload confirmed the next pass. The resumed supervised run completed all 12 remaining views.

## Historical E83 physical results · 15 of 15

The supervised -UntilDone run resumed E83 D at Top closer and stopped automatically after 299.412 seconds. It received 5,987 stereo pairs and 5,986 texture frames. The 1,198 active diagnostic samples showed CPU 38–43 °C, girder 31 °C, fan target 102–204, raw feedback 255 and zero blockage or MIPI flags. The target returned to 102. The final status was channel 0 idle and the one-second listen found zero bytes on both inputs. No built-in lighting was used.

Run `python scripts/calibration-compare.py` with the private fixtures. Each of five folds holds out three poses by index modulo five. With equal site counts, pooled RMS is the square root of the mean squared per-image RMS. Pose is refitted for each evaluation. The five older views are E70 A/B, E82 C, E83 B and E83 C, excluded from the E83 D fit. These fixtures informed detector development and the limited model choice. Collect independent data before making accuracy claims.

| Camera model | Five folds, px | Five older views, px | Worst older image, px |
|---|---:|---:|---:|
| Cached FAST seed | 0.8444 | 0.7763 | 0.906 |
| Joint fit, 39 shared | 0.8346 | 1.1255 | 1.860 |
| Limited fit, 33 shared | 0.8354 | 0.7747 | 0.942 |

The unrestricted fit moved k3 below −3 on right and texture. Its performance deteriorated on older poses. Use `solve-limited` in place of `solve` to keep the seed k2 and k3 per lens. The limited candidate is competitive on these tests, with a slightly worse maximum on older images. Keep the existing profile active. Neither candidate was applied. The JSON files use the same candidate schema, so preserve their distinct filenames. Keep the 15 completed views for offline work. The next useful comparison is on new center and edge views with independently known lengths.

## E86 · [Steady white](steady-white.md)

For uninterrupted supervised white fill use -SteadyWhite -UntilDone. Pausing capture leaves the light on. Esc stops USB.
