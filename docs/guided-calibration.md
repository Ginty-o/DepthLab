# E83 · Guided three-camera calibration

DepthLab has an ambient USB capture guide and an offline candidate solver. The approximate distances and slopes are our own choices based on the owner's workflow description. EXStar's earlier calibration logs contain optical activity and a separate white-reference phase. The guide keeps the emitters off. It never uploads calibration or changes a vendor file.

## Use the guide

From the repository root on Windows, build with `cargo build --workspace --release --locked`. For an authorized run, close EXStar, connect SuperSpeed USB and place the matching factory board dot side toward the scanner. Use steady overhead light, clear vents and check for normal fan sound. Stay present. Choose a fresh label.

~~~powershell
./scripts/Start-Calibration.ps1 -Scenario board01 -Seconds 60
~~~

- Keep the entire pattern in frame. Slide slowly toward or away from the scanner. The growing yellow ring means you are getting closer. The three teal bands correspond to approximately 325, 375 and 430 mm from the left camera along its optical axis. The range is provisional and differs from a tape measurement to the housing.
- Any remaining band works. A band disappears after a complete fit is written to disk. The larger outer circle is the near position. The small tilt box at upper left shows the acceptable region and the measured yellow dot. Follow the prompts from behind the scanner.
- Begin roughly square, then bring the top, bottom, left and right edges closer in successive passes. Each pass gets three distances. No need to match the ring center or hold for a countdown. Briefly steady the board if detection drops out.
- Pause capture suspends saving while cameras continue. Esc or Stop USB requests shutdown. Watch for USB idle. Start USB in the same window continues with the saved rings after a timeout. Closing ends the session. Preserve private CSVs under local/. Verify idle and quiet reads after closing. Investigate any stop error before reuse.

## How acceptance works

Eight consecutive assembled groups are averaged per fit. A partial grid with at least 24 matched sites in one camera can estimate a yellow ring from apparent pitch. Only measured 40-site grids in all three cameras qualify for saving. Dim mono retries preserve two extra fractional bits before thresholding. Never synthesize absent observations. The guide skips old fits over 800 ms and fits above 1.8 px RMS in any camera. The band half-width is 22 native units. A single passing window is sufficient.

The flat group accepts up to 12° on either axis relative to the approximate optical bisector. Its median sets the reference for subsequent directed tilts of 6–16° with up to 8° cross tilt. Repeated positions within 5 depth units and 0.05 radians are rejected. Each accepted window writes a fresh CSV in acquisition order. The guide does not retain raw images.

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

For a closed window, use `& $guide validate-session $seed local/board01` offline. For a supervised continuation on the same physical hardware use `./scripts/Start-Calibration.ps1 -Scenario board01 -Resume -Seconds 60`. The loader requires consecutive private CSVs, recomputes each observation using the supplied seed and replays the fit and ring checks before opening cameras. It cannot confirm hardware identity. Use -UntilDone in place of -Seconds 60 to continue until all rings clear, manual stop or a diagnostic fault. This option applies only to ambient guide mode. Cooling checks run every 250 ms and the stream checks for stalls. A nonzero raw fan value of 255 cannot confirm RPM. Resume uses a separate log and leaves previous observations intact.

## Model and limits

C3 fits board poses with the left camera fixed. The model uses centered, flipped E82 grid coordinates at provisional pitch 32. XYZ Euler rotations use radians. Extrinsics map left points via R X + t. Camera parameters are fx, fy, cx, cy, k1, k2, p1, p2, k3 with zero skew. The cached E49 FAST files supply initialization. Inspect fits all cameras jointly, so residuals differ from an E82 left-only pose check.

C4 jointly fits 39 shared parameters plus six per view by damped least squares. Require 12–40 complete distinct views. Check approximate spread on initialization and final coverage of at least 60 depth units and 0.18 radians about each tilt axis. Check convergence, plausible parameters, RMS at most 2 pixels per image and maximum absolute component 6 pixels. Candidate JSON uses a fresh path. Keep separate unseen board poses and an independently measured reference for comparison before considering any use. Low image error alone cannot establish physical scale. Laser planes, white balance, IMU alignment, optical synchronization and reconstruction are outside this fit.

## E83 evidence

- Raster simulation recovered 15 poses through the native detector with joint RMS 0.044, 0.047 and 0.032 px. A separate Rust test shuffled distance order and displaced targets by up to 21 units at 6.4° tilt. A biased seed underestimated the tilt span, so the full coverage requirement now applies after optimization.
- OpenCV independently projected 15 noisy poses with Gaussian sigma 0.1 px. The held-out noiseless view yielded 0.015, 0.011 and 0.016 px RMS after refitting pose. Largest intrinsic discrepancy among focal lengths and principal points was 1.412 px. Baseline error was −0.028 native units. These are simulations.
- E70 A/B, E82 C and E83 B passed four disjoint stationary windows each. Maximum change was 0.242 px or less. The dim retry rescued the third E83 B left window. Eight non-board or clipped controls rejected. E82 D/E still supply approximate range without saving.
- Earlier live trials saved zero and one view respectively. E83 D accepted all three flat bands within about 17 seconds at 332.12, 353.62 and 418.20 units. Per-camera RMS ranged from 0.641 to 1.023 px. The owner removed the board during the transition to the top pass. Offline reload confirmed the next pass. The resumed supervised run completed all 12 remaining views.

## Physical results · 15 of 15

The supervised -UntilDone run resumed E83 D at Top closer and stopped automatically after 299.412 seconds. It received 5,987 stereo pairs and 5,986 texture frames. The 1,198 active diagnostic samples showed CPU 38–43 °C, girder 31 °C, fan target 102–204, raw feedback 255 and zero blockage or MIPI flags. The target returned to 102. The final status was channel 0 idle and the one-second listen found zero bytes on both inputs. No built-in lighting was used.

Run `python scripts/calibration-compare.py` with the private fixtures. Each of five folds holds out three poses by index modulo five. With equal site counts, pooled RMS is the square root of the mean squared per-image RMS. Pose is refitted for each evaluation. The five older views are E70 A/B, E82 C, E83 B and E83 C, excluded from the E83 D fit. These fixtures informed detector development and the limited model choice. Collect independent data before making accuracy claims.

| Camera model | Five folds, px | Five older views, px | Worst older image, px |
|---|---:|---:|---:|
| Cached FAST seed | 0.8444 | 0.7763 | 0.906 |
| Joint fit, 39 shared | 0.8346 | 1.1255 | 1.860 |
| Limited fit, 33 shared | 0.8354 | 0.7747 | 0.942 |

The unrestricted fit moved k3 below −3 on right and texture. Its performance deteriorated on older poses. Use `solve-limited` in place of `solve` to keep the seed k2 and k3 per lens. The limited candidate is competitive on these tests, with a slightly worse maximum on older images. Keep the existing profile active. Neither candidate was applied. The JSON files use the same candidate schema, so preserve their distinct filenames. Keep the 15 completed views for offline work. The next useful comparison is on new center and edge views with independently known lengths.
