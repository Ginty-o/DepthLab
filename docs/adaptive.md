# D12 adaptive tracking and tabletop export

## Using Studio

Start a fresh **single Rapid take**, enable **Marker assist · experimental**, leave gyro hints enabled, and use an irregular constellation on rigid surfaces. Acquire at least five stereo matches before moving. Eight or more visible markers with varying heights and depths give margin. Marker assist stays opt-in. The previous supervised optical procedure and shutdown checks still apply.

Yellow dots show candidates in the upright inset. Red rings indicate disagreeing poses. The status line displays the number of matches and nominal RMS or a conflict. Weak X, Y or Z means the reference geometry provides limited support for translation near that camera axis. A weak direction can coexist with a valid marker pose. During uncertainty fusion pauses, raw recording continues, and the view retains its last accepted camera transform. Return toward the last well-marked view. The tracker does not know the true motion, and a moving marker constellation can mislead it.

After Finish, **Export tabletop object** writes a separate .object.ply alongside the full single-take mesh. It assumes the first view is upright with native +Y up, a broad support plane below the camera and a foreground object that nearly touches it. It estimates the plane with deterministic sampled triples and least squares, discards a 2.5 mm band and everything below, groups surface cells at 5 mm and favors a nearby central cluster with vertical extent. The depth range is 90–550 mm. Touching objects may merge, fragments can be lost, and ambiguous scenes may select the wrong cluster. This is a tabletop heuristic. Keep the complete source.

## Decision rules

- D12.1 samples reference surface normals and estimates translation observability using the minimum to maximum eigenvalue ratio of the normal matrix. A ratio under 0.035 is weak. This is a reference-frame diagnostic, not a full six-axis covariance. The extra constraint column in assisted geometry CSVs supplies it to Finish. Legacy CSVs default to 0.05.
- D12.2–3 keep geometry registration independent. Once a constellation has locked, reliable geometry can bridge missing markers for up to 75 ms if there is no divergence. Weak geometry or a divergent baseline cannot bridge. The marker branch uses bracketed rotation, consistency checks and measured correspondences. Near agreement under 0.55 mm permits geometry anchors weighted by the fitted residual. Above 0.85 mm or 0.02 rad, flag a conflict. Require consecutive coherent views when recovering or in conflict. Withhold inconsistent motion even when raw ICP still reports success. Predictions alone never fuse. Repeated internally consistent false matches remain possible. Marker-free scenes retain ordinary geometry behavior.
- D12.4 locates bright apertures on a 4-pixel grid, iterates weighted second moments in a local window, fits oriented ellipse axes, and checks dark-band and backing contrast along 24 directions. The inertial hint supports correspondence. Stereo still uses epipolar, scale and ambiguity checks. Live Rapid uses this bounded path every pair. Offline detection can fall back to the older window detector for dim scenes.
- D12.5 adds an unmatched ID after four distinct supporting ticks within the candidate tolerance on stable measured poses. IDs stay fixed within a take. The map is capped at 256 landmarks. With more than 16 landmarks, geometric relocation searches 16 recent IDs and checks the result against the full map. This is local mapping. Revisiting an arbitrary old area and sharing a marker map between separate takes remain open.
- D12.6 adds an optional low-contrast stereo layer in offline shadow mode. It limits reference intensity and variance, checks opposite-eye disparity, requires at least seven neighboring agreements and correlation of 0.90. Stronger matches always have priority. It does not fill unseen pixels. Standard Finish keeps the five original passes.
- D12.7–9 use the tabletop exporter, color-coded confidence and each processed stereo pair. Sampling includes the lit mapping window. A first all-inlier rigid hypothesis shortens the registration search. A paced replay checks the live pipeline but cannot establish USB behavior under the new load.

## Reproduction

Use fresh output stems. All following commands are offline. The project should contain the private Test B recording and DLPROJECT2 settings 1 550 true true.

    target/release/depthlab-studio.exe --mesh PROJECT.dlproj local/check.ply
    python scripts/test-b-regression.py local/check
    target/release/depthlab-studio.exe --replay-hybrid TAKE.dlfr
    target/release/depthlab-studio.exe --shadow-mesh TAKE.dlfr local/check.poses.csv local/shadow.ply

The Python script requires NumPy. Its bounds are specific to the Test B recording. It checks pair alignment, exclusions, missing runs, landmark growth, reconstructed extent and vertical travel. The .poses.tracking.csv trace omits control pairs and records blocked and map_size. Check status in the pose table for actual acceptance. Ordinary --mesh-poses, --shadow-mesh and --marker-mesh emit additional object files when a support plane and cluster are found. Shadow and explicit-pose replay use 1 mm and 550 mm. See experiments.md for evidence. D12.10 physical results are in E114. Offline extraction was verified separately from the UI button.
