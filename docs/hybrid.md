# Marker assist in Studio · E111

See [the current D12 workflow](adaptive.md). The following E111 notes describe the original sampling and conflict policy.

Enable **Marker assist · experimental** in the project before starting a new scan. Existing projects load with assist disabled. DLPROJECT2 saves the selection. Keep the scanner still at first so depth and at least five irregularly spaced markers can establish a common reference. Use a light backing with dark rings and bright centers. Keep the same constellation fixed relative to the subject. Aim for eight or more visible dots. Symmetric patterns can alias during motion.

## During acquisition

The depth inset samples every fourth processed pair with assist enabled. Yellow circles locate triangulated candidates in the upright rectified left view. Red means the constellation disagrees with geometry. The readout shows candidate count, accepted marker count and fit RMS when available, or the fallback state. Depth fill is the fraction of populated pixels in the sampled, decimated depth thumbnail before drawing circles. It measures current image coverage only. Follow the trajectory and fused surface for accumulated coverage. Sampling shares the rectification worker and can increase peak latency. Raw recording is separate.

D11.6 uses frame-matched stereo detections. The first geometry-supported constellation fixes the landmark identities for that take. D11.7 uses bracketed gyro intervals of 12 or 13 ticks between samples with a 150 ms maximum prediction age. The provisional camera rotation axes are −Y, X, Z. There is no translation extrapolation in this marker prior. A prediction can seed correspondence but cannot produce a mesh update. After losing the prior, unseeded recovery needs a unique triangle-based fit of 5–16 candidates. The existing depth tracker has its own motion seeds and acceptance gates.

D11.8 combines at least five unique measured matches with a geometry pose represented by virtual points at ±65 mm around the observed centroid on each axis. Geometry below 0.3 RMS has double weight. A marker disagreement above 2 mm RMS or 0.035 rad keeps geometry only. The combined marker fit must stay within 0.85 mm RMS. Require a depth cloud of at least 4000 points for marker recovery in a Rapid rebuild. The live tracker refreshes its reference on measured marker recovery.

D11.9 optimizes the fixed constellation and supported poses for a single Rapid take on Finish. It alternates robust landmark centroids with rigid fits for eight rounds, holds the first supported pose fixed, and rejects the batch if marker RMS fails to improve, a pose shifts over 4 mm or 0.02 rad, or an individual marker fit exceeds 0.9 mm RMS. The original geometry table remains available. Changed tables trigger a second depth integration from the raw recording. Independent takes do not share landmark IDs. Multi-take Finish uses geometry tracking. This is a local map of the seed constellation, without landmark expansion or full image-space bundle adjustment.

D11.10 samples the inset and counts synchronously. Live pose corrections affect subsequent tracking. Finish starts again from independent geometry poses and checks every eligible frame, so live and offline counts can differ.

## Offline commands from the repository root

    target/release/depthlab-studio.exe --hybrid TAKE.dlfr - NEW.csv
    target/release/depthlab-studio.exe --hybrid RAPID.dlfr ORIGINAL.poses.csv NEW.csv
    target/release/depthlab-studio.exe --replay-hybrid RAPID.dlfr
    target/release/depthlab-studio.exe --mesh PROJECT.dlproj NEW.ply

Use the dash only for ambient USB marker diagnostics. Rapid requires a matching single-take geometry table with the same frame IDs and ticks. Use a fresh stem. The CSV's support and RMS retain geometry diagnostics on existing poses. Recovered rows use marker support and RMS. The .tracking.csv companion omits control rows and records pre-adjustment evidence per tick. Its px, py and pz fields are scaled-axis radians for prediction-only rows. The .landmarks.csv companion contains final XYZ landmark coordinates. Nominal units are millimeters. No calibration is written.

## Next physical check

A single attended 12-second RapidFill recording should compare the unchanged geometry table against the assisted solution on the same raw data. Use a matte textured corner, irregular fixed stickers on light backing, and a clear optical path. Start still, slide slightly, let one or two dots leave the frame and return. Check live and full-rate detection under real IR, motion continuity, unmatched frames, shutdown, and agreement on held-out features. Do not infer external accuracy from fit RMS.

## E112 · Test B

The ambient window gain clipped the dark band on illuminated rings. Bright high-contrast cores now receive priority and native gain. Use the following read-only commands after single-take Finish, each with a fresh output stem.

    target/release/depthlab-studio.exe --marker-mesh TAKE.dlfr ORIGINAL.geometry.csv NEW.ply
    target/release/depthlab-studio.exe --mesh-poses TAKE.dlfr MATCHED.csv CONTROL.ply

The first reads the geometry table for frame identity, point counts and exclusions, clears all prior pose estimates, then fits and optimizes the fixed constellation on valid Rapid frames. No marker pose means no integration. It writes pose and diagnostic CSV files. The second integrates a trusted matching single-take pose CSV as supplied, including any retained preview rows. Both use detailed stereo, a 1 mm grid and 550 mm camera depth cutoff. Neither changes the Studio default or calibrates the device. To isolate pose differences, match IDs and ticks and mark unsupported rows lost in both copies before running the second command. Do not judge vertical motion using ICP acceptance alone.
