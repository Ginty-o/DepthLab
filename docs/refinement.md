# D11 · Offline trajectory and fine reconstruction

Use a single finished USB Rapid recording and the matching pose CSV. Keep the original take, pose file, and FAST profile. No USB connection is needed. The two optional controls in Fine crop run on the rebuild worker. Neither changes acquisition, real-time tracking or calibration. Keep both off for the E108 baseline.

1. Select two points on the finished single-take mesh. Open Fine crop. Keep a margin for pose correction, which can move the surface relative to the selection.
2. Enable **Optimize trajectory and check loops** for a new pose table and graph report. The CSV keeps original tracking diagnostics. Only accepted transforms change. The first camera stays fixed. Stop if the trajectory or mesh gets worse.
3. Enable **Subpixel fusion** for a 16-byte voxel instead of eight. The memory estimate excludes stereo, CPU extraction and staging. The E105 patch at 0.05 needs a 1024 MiB setting. The full crop at this pitch is too large. Use 0.2 or 0.25 for the can.
4. Select Rebuild and save PLY. The summary gives geometric constraints, graph acceptance and aggregate depth scatter. Check coverage as well as error.

## Reproduce from the project root

Use fresh output names throughout. Paths below are examples. The first crop is specific to Test A.

~~~powershell
cargo build --release --locked -p depthlab-studio
$studio = 'target/release/depthlab-studio.exe'
& $studio --optimize local/take.dlfr local/take.poses.csv local/better.poses.csv
& $studio --refine local/take.dlfr local/better.poses.csv local/can.ply 0.2 1024 1 -30 48 -50 70 252 296
& $studio --refine local/take.dlfr local/better.poses.csv local/patch.ply 0.05 1024 1 -4 24 -46 -26 257 271
& $studio --marker-track local/stickers.dlfr 10 local/markers.poses.csv
& $studio --board-motion local/guide
& $studio --detail-bench
cargo test --release --locked -p depthlab-stereo -- --ignored --nocapture
~~~

Use --fine with the optimized poses to isolate graph effects, or --refine with original poses to isolate fusion. See [native reconstruction](native.md) for coordinate conventions. New pose tables require unique destinations. Graph reports replace the final csv extension with graph.txt.

## D11.1 and D11.2

Sample up to 47 keyframes from accepted poses, including both endpoints. Each stores detailed stereo points and a depth/normal reference. Try two temporal neighbors and up to three earlier viewpoints following a departure and return. Rotation contributes to distance at a 300-unit lever arm. Reciprocal point-to-plane ICP must agree in both directions. Check a separate ray sample and reject large corrections and visibility loss. Fit a damped robust graph in six degrees of freedom around the current trajectory using left increments and an anchored first node. Include the original relative motions as soft constraints. Interpolate the world corrections across intervening accepted poses.

The selection score uses both directions on a different ray subsample, absolute depth error capped at two with a cost of one for missing depth. Compare full, half and quarter corrections. Retain the original trajectory unless at least three geometric edges survive, score improves by at least 0.01%, projected visibility retains 99% and corrections remain bounded. Zero usable edges fails the job. A passing loop is a local geometric hypothesis. Repeated shapes can still align incorrectly. Large drift outside the search radius, lost-frame recovery and cross-take global registration are outside this implementation.

## D11.3

--marker-track reads raw stereo pairs, detects annuli on each eye independently, triangulates unambiguous matches by epipolar agreement and relative diameter, then estimates rigid motion with mutual neighbors, sampled triplets, inlier refitting and a rank check. It assumes a static scene with small motion (under six native units at the markers between sampled positions). Use stride one on a moving take. At least five noncollinear inliers and low residuals are required. Rejected or skipped rows stay weak. The output uses the pose-table schema. Only a Rapid input can subsequently be fused. An ambient capture is useful for pose diagnostics alone. This CLI path is independent of the ordinary graph, has no absolute IDs and can slip a whole period on repetitive grids.

--board-motion takes a directory of pose-01.csv through pose-15.csv. It requires 40 measured markers in every camera per accepted view. It fits 32 known sites and scores the other eight in 3D relative to the first view. A rejected view is reported and excluded. This checks geometry independently of the loose matcher. No factory calibration values are changed.

## D11.4 and D11.5

--refine uses fractional projection into each native disparity field to weight the observation footprint by distance from the sensor pixel center. A 4 by 4 phase mask records sampling diversity. A kernel floor preserves support for stationary observations. Weighted first and second moments of clipped depth residuals reduce influence of inconsistent observations and increase required support for noisy or repeated phases. The GPU phase test uses exact synthetic disparity fields to isolate fusion. Real stereo correspondence, motion blur and pose errors can dominate. This is shift-and-add depth reconstruction, not a deconvolution of raw images. Scatter measures internal dispersion near the surface and is not a calibrated accuracy bound.

## Next physical evidence

Use a fixed matte object with visible depth changes. Place at least eight loosely spaced, irregularly arranged circular markers on a rigid support around it and keep them fixed. Start with one supervised short ambient out-and-back sweep with several markers visible throughout. Compare return to origin, known direction and dropout behavior before using markers during a normal Rapid sweep. Repeat a second independent sweep to separate shared trajectory bias. For absolute accuracy use an independently measured dimensional or step reference. Do not use a regular grid alone as proof of identity through a tracking loss.

## E110 - Ambient marker movement and recovery

Use scripts/Test-MarkerMotion.ps1 -Label NEW in a visible PowerShell window for an attended 26-second ambient run. Start stationary, then follow the right slide, roll and pan prompts. Keep the scene fixed. No firmware, illumination or calibration changes. The owner prefers no routine fan confirmations. Keep automatic cooling, monitoring and shutdown checks.

Use --marker-windows TAKE.dlfr 1 NEW.csv for this specific sparse, light-backed sticker scene. It proposes dark disks using radial contrast at four radii and checks native 80-pixel windows for annuli. It keeps the original marker reference to limit drift. Use --marker-track for exhaustive detection and a rolling reference. Both can recover local lock by matching triangle lengths in sets of 5–16 candidates and verifying at least five rigid inliers. Reject competing equally supported transforms. Rejected frames are lost and remain empty. The fast path is experimental and expects visible bright backing. It will miss other sizes and polarities.

Export IMU samples with depthlab sensor-export TAKE.dlfr NEW_DIR and run python scripts/marker-motion.py NEW.csv NEW_DIR/motion.csv NEW.html. Uses NumPy and local HTML only. Start with a still first second, unwrapped ticks and small rotations. Componentwise integration checks timing and sign, not absolute attitude or translation. Red bands show frames without a marker pose.
