# D13 · Recovering a sweep

## Studio

Enable marker assist and gyro hints on a single Rapid take. The live worker can try bright oblique ellipses after lock when fewer than five ordinary candidates survive. The secondary detector tests different rim offsets and changes the aperture threshold for saturated centers. It cannot start an independent constellation. A short recovery uses the last reliable fix, local geometry displacement, bracketed IMU rotation and at least three distinct mapped points. It does not extend its own lifetime. The 150 ms limit prevents a chain of tentative poses. No future images are available in preview.

Finish retains the original geometry, marker tracking trace, landmarks and pose files. On eligible takes with losses, it also writes .recovered.csv and .recovered.audit.csv and integrates the recovered table. Recovery requires the original geometry, matching frame IDs and ticks, a map and short gaps bounded on both sides. A skipped ID cannot be bridged by assuming a normal interval. The audit lists the original decision, standard and secondary counts on attempted frames, outcome, matches, additional candidates before residual rejection and marker fit. Fit is meaningful for measured points. Keep .poses.tracking.csv to diagnose the original decision.

Offline fits use consecutive geometry measurements, gyro agreement, endpoint correction, robust median translation and a joint rigid fit. A very short gap with no ordinary markers may use tightly bracketed odometry. No prediction alone enters fusion. The original accepted poses stay unchanged. Global landmark adjustment precedes this step. The optional anchored graph verifies geometric revisits and limits corrections on three example scene points at keyframes. It cannot prove the operator returned to the exact starting position. Fine-panel optimization uses this constrained path for recovered files.

## Offline reproduction

Use fresh destinations under local. Replace TAKE with a complete RapidFill file and BASE with a matching Finish stem. Keep the sibling geometry and landmark tables. Never mix experiments with the same frame sequence. Build depthlab-studio in release mode first.

    depthlab-studio --replay-hybrid TAKE.dlfr
    depthlab-studio --mesh PROJECT.dlproj local/new.ply
    depthlab-studio --recover TAKE.dlfr BASE.poses.csv local/check.csv
    depthlab-studio --optimize-anchored TAKE.dlfr local/check.csv local/adjusted.csv
    depthlab-studio --consistent-mesh TAKE.dlfr local/check.csv local/filtered.ply
    depthlab-studio --refine TAKE.dlfr local/check.csv local/board.ply 0.1 980 10 -43 43 -45 45 -4 4 -90 -25 300.2 0.226 -1.07 1
    python scripts/pcb-check.py --poses BASE.poses.csv local/check.csv local/new.ply local/filtered.ply local/board.ply

The multi-view option uses 1 mm and 550 mm like --mesh-poses. A voxel must receive at least six views including one camera center at least 12 nominal mm from its first. Stationary or short passes can lose substantial coverage. Keep the ordinary mesh. The last six optional refinement arguments set center and normal in exported coordinates. Bounds then refer to that local frame, with local Y near camera up. Coordinates are transformed back on export. Use a new plane for a different scene. The 0.1 grid covers an 86 by 90 by 8 slab at a stride of ten and does not certify 0.1 mm accuracy. The Python check uses the fixed E114 region and NumPy. Its synthetic rotated rectangle and missing-corner cases run on every call. It refuses an apparent size when edge bins or corners are missing. A crop boundary can masquerade as an edge. Use independent reference dimensions.

## Missing pairs

Only RapidFill can accept one absent complete stereo pair. Both channels must advance by two IDs and 500 ± 1 ticks. DLFR reports both missing counts and the zero-based skipped pair. Full-duration mapping shortens by one if the gap precedes the end. Pause indices count received pairs. Other gaps, wrong cadence, repeats, mismatched sides, corruption and loss of timing or motion coverage remain errors. No replacement pixels are generated. Stock optical deadlines, tail checks, cooling, emergency stop and transport settings stay in force.

    $env:DEPTHLAB_GAP_FIXTURE = (Resolve-Path TAKE.dlfr).Path
    cargo test -p depthlab-usb --release --locked omit_one_pair -- --ignored --nocapture

The test reads a complete recording, omits pair 58 in memory and feeds the remaining packets to the stream and timeline checks. It does not modify the source, emulate a disconnect or prove that the historical abort had this exact cause.
