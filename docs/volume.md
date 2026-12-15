# D7.2 and D8 · Volume projects

## E101 current workflow

The following changes supersede the E98-E100 timing and preview details below.

- The Scan panel offers 4, 12 and 30 seconds of continuous active mapping at 40 Hz. Four seconds remains the default for checking dual illumination. The full acquisition budget includes two additional seconds for the ambient baseline and shutdown checks. A 30-second take is roughly 5.1 GB. Allow extra room for mesh exports. The link guard scales its disk check with duration.
- Prepare scanner overlaps GPU startup with the link guard. Wait for Ready, then tap Scan. Report preparation separately from trigger-to-first-pair, both illumination acknowledgements and first tracked pose. Preparation excludes the time spent waiting for the operator. Trigger time starts when software recognizes the tap.
- Pause with Scan or Space after the brightness response appears and at least a second of mapping. This shuts off both lights, records a type 4 marker, collects about 1.1 seconds of dark frames, checks shutdown and verifies the file before publication. Very early pauses can fail validation. Esc cancels. Normal expiry builds the mesh automatically. Paused takes skip the mesh build. Back to resume or finish returns to the Scan panel. Prepare to resume starts a new verified acquisition. Start near the last view. Finish rebuilds all takes directly without waiting through real-time playback of the last take.
- Live reference frames and decimated coverage persist in RAM across successful takes within the same Studio project. Changing the far limit clears the cached preview points. No velocity or IMU extrapolation crosses the pause. Reopening a recipe restores raw take references only. Finish always rebuilds from those recordings.
- DLFR0002 tag 5 retains the maximum budget in its trailer. The actual paused length comes from verified pair counts. A paused dual-light file needs 32 to 56 pairs after its marker. Unpaused mapping ends at budget times 40 minus 45 pairs. Older IR-only recordings retain their original six-second budget. The Studio reader and mesh builder share the same end calculation.
- Two active-light checks apply. The first requires camera response within 1050 ms. Extended capture also requires a fresh responsive color frame and recent stereo brightness within each 1.5-second interval. Target reflectance or occlusion can cause a conservative stop. This is indirect optical evidence. The stock cooling, stop guards, frame watchdog and supervised operation remain in effect.
- Physical verification pending. Start with 4 seconds on a stationary target. Check trigger timing, brightness, thermal telemetry and shutdown. Then try 12 seconds with a pause and resume. Verify overlap and shutdown before trying 30 seconds. These bounded takes are not unlimited acquisition.

## E98-E100 workflow

Start the release Studio application. Scan is the default tab. Diagnostics preserves the earlier ambient and snapshot controls. The E100 Scan workspace requires the IR dot projector and visible white fill together during active mapping. This combination awaits supervised verification. No laser mode is requested. Confirm the conditions in [Rapid](rapid.md) before each supervised run. Keep the operator behind the scanner with vents clear, fan audible, EXStar closed and a supported matte target, people, pets and reflective objects clear of the optical path. Power off if shutdown is uncertain.

Choose New for an unrelated scene. Choose voxel pitch in native camera units and the far cutoff. The cutoff controls accumulated preview and fusion, while tracking sees the full cloud. Larger pitches reduce memory use. Live tracking uses gyro hints. The checkbox controls their use on rebuild. The tracking alert option requests Windows system sounds on live loss and reacquisition. System mute and settings apply.

- Prepare scanner runs GPU and guarded USB preparation before Ready, then waits up to 30 seconds for release followed by an isolated physical Scan tap sampled every 40 ms. Uncheck Prepare before Scan tap to start from Studio directly.
- Both lights are requested during the four-second mapping window within the six-second recording. Dark control frames before and after are necessary to check response and shutoff. Keep the same hardware limits, 600 ms progress watchdog and stock cooling. During live capture only, Space, the pause button or a fresh Scan tap requests early shutdown of both lights. Scan is sampled at 50 ms intervals and a short tap can be missed. A pause still drains dark frames until the end of the session. Fewer than 64 complete pairs before pause cannot substantiate a lit segment. Esc cancels, leaving an incomplete recording unpublished.
- Wait for USB idle and reconstruction. Back to project retains the take list. Resume scan starts another bounded sweep near the previous view. Hold the scene still between sweeps. Preview covers the current take. After capture, the project is reconstructed across all takes in order. Finish rebuilds without scanner I/O. Track + mesh from a single recording creates its own project.
- Open project restores the last raw take and recipe. Finish regenerates geometry. Keep the local DLFR files and FAST profile. Recipes reference immutable local filenames and capture pitch, clipping and gyro preference. New revisions are saved to fresh filenames. Limit 16 takes. Use earlier revisions if a later alignment fails. No automatic overwrite or deletion.

~~~powershell
cargo build --workspace --release --locked
./target/release/depthlab-studio.exe --mesh local/e98near.dlproj local/new-mesh.ply
~~~

Outputs include two indexed PLY surfaces, full and largest component, two PNGs and pose CSV with 1-based take column. Control rows have no computed depth. Rapid replay conservatively uses the 35..195 pair window or ends earlier at the recorded pause marker. The marker is a checksummed type 4 block carrying a little-endian u64 complete-pair count. The native stream parser can lag the session parser by one packet while checking the next header. Older readers reject recordings containing this new marker.

## Mapping

Live preview uses a bounded decimated point map in the first camera frame, refreshed every third tracked frame. Rebuild uses complete native stereo pairs. Robust projective ICP adds horizontal depth silhouettes to reduce sliding on planar faces. Conditioning is checked using geometric normals alone. A bank of six older references can recover nearby views with enough overlap. Recovery remains local. At keyframe changes the tracker predicts depths from the signed distance field along observed rays. It accepts only small model corrections. E100 uses negative channel 4 for X and positive channel 3 for Y as initial camera rotations, leaving Z unconstrained, at 0.00013335648 radians per second per count. Require a 250 ± 1 tick interval and 19–21 samples. No accelerometer integration or absolute scale claim.

Sparse 8-cubed blocks store truncated signed distance and observation count. One vote per voxel per frame, band of three grid steps on either side of the measurement. Surface nets join neighboring sign crossings where cell corners have support. Unknown regions remain open. The cap is 60000 blocks. This is short-range object mapping. There is no global loop closure, automatic arbitrary-pose registration, watertight repair or texture atlas. Near-planar objects can still slide even when every frame passes. Results may change with the chosen crop and pitch because model corrections use the fused surface.

## E98 verification

A synthetic pair of opposite-facing planes at 100.25 and 129.75 survived in one map with correct winding and empty space between. A previous-keyframe recovery test restored an earlier surface despite a displaced active reference. Project recipes round-trip and refuse overwrites. Old E97 Rapid replay accepted 159/159 usable frames with seven model corrections and 158 gyro seeds at pitch 1 and cutoff 400. Studio displayed accumulated geometry and 116604 triangles. Splitting the same motion into two consecutive legacy fixtures of 80 and 79 lit pairs, then replaying both without IMU, retained all 159 and produced 116804 triangles. Those legacy fixtures report 250 ticks against their old 500 tick expectation. This test covers segmentation of one trajectory only.

## E99 physical trial

The operator armed release Studio on USB and started from the physical Scan button. 239 matched pairs, nine texture frames, 7390 motion samples, 25 cooling reports. No gaps, uncovered timestamps, drops, unmatched frames or partial bytes. Peak CPU 38 C, last recorded CPU 37 C, fan target 102 and feedback raw 255. Optical shutdown acknowledgement 4006 ms, USB idle. The operator attempted a second tap but the full four seconds elapsed without a pause marker. All 159 useful pairs tracked. Default mesh 155154 triangles. At 0.75 pitch and 440 cutoff the same capture yielded 372620 triangles, largest component 166616. A 650 cutoff includes a large background surface. Do not identify the largest component as the intended object without inspection.


## E100 offline revision

Studio uses Rust, eframe and wgpu. Automatic loading of the previous large recording was removed. Device checks and GPU preparation overlap. Retain the checked USB client through setup. The old E99 writer-to-first-pair interval was 13.012 s and cannot isolate physical tap latency. Release replay initialized GPU and model in 273 ms. Measure Ready to first tracked cloud separately on hardware using the new trigger timer. Keep the 850 ms dark baseline.

To reproduce illumination evidence run ./target/release/depthlab-studio.exe --illumination local/preview-1797351388263.dlfr local/new-evidence.png. Left mono means at frames 15, 90 and 218 were 1.829, 15.623 and 1.764. Right means were 1.795, 15.441 and 1.673. E99 used IR alone. For E100, RapidFill requires white and IR acknowledgements and a brightness increase on both mono cameras and texture within 1050 ms of onset. Missing response stops the attempt. This checks scene brightness and cannot independently identify each source. Verify both lights, pause, shutdown, fan and idle on a future supervised run. No additional physical test after E99.

The earlier 400 cutoff clipped the main surface around 418 to 426. Default now 550. Intentional dark controls and acquisition are distinct from tracking failures. Live status tolerates three missed frames before signaling loss. Invalid poses do not update the map. Gyro signs are empirical from 39 four-pair intervals of E99 with correlations against visual rotations of -0.998 and 0.969 for raw channels 4 and 3 respectively. Validate on independent motion before treating these as calibrated.

Rebuild local/e98near.dlproj with pitch 0.75 and cutoff 440. Updated E99 replay has 79 control, one weak and 159 accepted rows, 158 gyro seeds, 11 model corrections and no lost poses. Full surface 179513 vertices and 347116 triangles. Largest component 73289 vertices and 145206 triangles. Both exports passed finite vertex and distinct in-range index checks. Workspace tests passed 101 cases. A continuous trajectory split into two files still needs a real pause and resume trial with independent starts.


## E101 offline tracking evidence

Run the following from the repository root with a release build and private recordings present. Choose fresh output names for mesh runs.

~~~powershell
./target/release/depthlab-studio.exe --stress-scan local/preview-1797351388263.dlfr
./target/release/depthlab-studio.exe --mesh local/e98near.dlproj local/recheck.ply
./target/release/depthlab-studio.exe --mesh local/split98/split.dlproj local/split98/recheck.ply
~~~

Stress uses the live GPU worker with 128 saved lit pairs played forward and backward at 40 Hz. It blanks frames 200-202, 600-602 and 1000-1002. It does not use IMU, device I/O, the recorder or the GUI. First frame settles. Initial run lost 75 frames, including 66 additional misses through frame 668. Full velocity extrapolation also failed. Using 75 percent of the last pose step to seed ICP over one to five missing frames recovered at 203, 603 and 1003 on both repeat runs. Each processed 1200 pairs, dropped zero and tracked 1190, with only the nine blanks lost. Worker p95 was 21.19 and 21.59 ms. This uses the development scene. Acceptance is not ground truth for drift.

When local reference fitting fails, a bounded center shift can initialize ICP. Require support, low error and broad depth agreement on rays withheld from fitting. Synthetic checks cover changed translation, interrupted motion, a rejected unrelated surface and reset at take boundaries. The original E99 mesh still had 159 accepted poses and 347116 triangles with the same SHA-256 as E100. Split legacy replay had 159 accepted and 116804 triangles. These results do not verify a real restart or independent scene matching.


## E102

One supervised session with several takes. The operator had already armed the default 4 s when the combined test began. 4 s and 12 s in one project, then an independent 30 s after failure to align. No scanner operation after that. No second taps or pause markers.

- First take prepared 1956 ms, trigger to pair 1373 ms, lights 2212 ms, pose 2289 ms. 239 pairs, 156 accepted, 3 lost, off acknowledged at 4008 ms.
- Second prepared 1933 ms, trigger to pair 1473 ms, lights 2316 ms, off at 12008 ms. 559 pairs. Unable to register to the first view. Rebuilding the individual recording with --mesh yielded 338 tracked and 141 lost. Fixed blank screen on failure by showing raw depth separately from mapped geometry.
- New 30 s project. Off acknowledged at 30011 ms. 1279 pairs, 46 texture frames, 28300 IMU samples, 129 cooling reports. CPU 36 to 38 C, target 102, actual field 255 unknown. No blockage reported. Operator confirmed white light went out. Live worker p95 26.122 ms. Project replay accepted 1199 poses, 79 control and one weak. Full mesh 368909 vertices, 704614 triangles. Largest component is background. Independent foreground crop used -180 < X < 120 and Z < 370 in exported native coordinates.
- Operator saw intermittent white flashes. The cameras show much brighter readings during acquisition but cannot prove continuous white light. Texture intervals usually 675 or 700 ms, with 1175 and 1400 ms exceptions. Earlier calibration used 20 Hz color. No assumption of continuous visible illumination.
- The live point display stopped at 160000 cells while tracking continued. It now doubles display cell spacing at capacity and merges prior samples. The map and raw recording are independent. Replayed the original 30 s file at 40 Hz with one compaction, 1199 tracked, zero dropped, unmatched or lost and 78246 final preview points. Reproduce with depthlab-studio --replay-depth on the saved DLFR. The --illumination command now uses the real final frame and variable light window.
- A pause previously failed a second elapsed-time check after validation. Accept the completed short drain deadline as well as the normal deadline. Unit tested only. Added a local timing sidecar for subsequent sessions.

## E103 � D9 and D10 can inspection

One new supervised 12 s RapidFill take. Prepared in 2004 ms. First pair at 1373 ms from trigger, lights at 2215 ms. Start mapping clicked at the end of preview. Mapping marker at pair 455. First live pose 20 ms later. 58 live accepted, 60 accepted in normal rebuild. Sensor capture included 559 complete pairs at 40 Hz, 21 texture frames, 13420 IMU samples, one extra left and zero missing, queue drops or timing gaps. Operator noted odd orientation. Upright texture frame 2 matches the layout of scanner projection (near pair 55, delta 6 ticks). New camera view tested offline only.

Explicit preview-inclusive replay from pair 35 to 514. One weak initialization pair. Baseline 432 accepted, last 47 lost. Revised 479 accepted, none lost, 42 model corrections. 334592 vertices and 639598 triangles. 17 accepted poses have immediate texture neighbors. No RGB feature odometry yet. Sparse white flashes remain. Revisit search uses bounded rotation hypotheses on retained references with held-out depth checks. A previous two-take project still failed to relock in the earlier trial. Arbitrary cross-session relocalization remains open.

Use --cloud FILE 60 NEW.ply for CPU single pair and --mesh-including-preview for GPU fusion. Run python scripts/fit-cylinder.py NEW.ply -15 64 -47 -10 210 250 on each in the same native first-view coordinates. Manual lower-body bounds, not automatic detection. NumPy fit gave single 65.60 over about 76 degrees, baseline fused 78.47, revised 67.81 over about 138 degrees with 3630 of 3653 points within two units. Lower and upper sub-bands (-47 to -25 and -25 to 0) gave 67.87 and 67.60. Reference only [Ball standard 12 oz](https://www.cansource.com/assets/Uploads/Products/Documents/Ball-12oz-std-can-specs.pdf) nominal 66.04 mm. Actual can not measured. Do not certify scale. Front and top incomplete. Inspection crop retains complete faces within (-16,-49,205) to (66,68,279) and leaves holes open.

## E104 - Can benchmark

Using E103 --mesh-including-preview on the original DLFR with default parameters, 479 accepted, 0 lost, 80 excluded, 400091 vertices and 763470 triangles. Manual foreground crop as E103 gives 16335 vertices and 28877 triangles. Same lower-body cylinder bounds as E103, 66.47 native units vs 67.81 prior, 3694/3745 supported, median radial residual 0.09 and approximate arc 140 degrees. Bands -47..-25, -25..0 and 0..23 measured 66.45, 66.46 and 66.78. Earlier detailed variant without phase correction measured 66.44 with lower coverage.

Run python scripts/can-coverage.py BEFORE.ply AFTER.ply on uncropped E103 and E104 meshes. This fixture-specific diagnostic uses 30 four-degree bins across the front 120 degrees and 42 two-unit height bands. Count cells with at least one vertex within three units of the independent pair-60 fitted shell. 1067 to 1151 out of 1260, upper 550 to 630 of 720, lower 517 to 521 of 540. This proxy can include noise and excludes the top, back and base. The physical can was not measured. Missing front regions and rough shoulder remain. Nominal dimensions are not solver inputs.

## E107 - D10.6 through D10.8 native detail

[Fine crop](native.md) is separate from the live sparse map. It accumulates dense GPU slabs inside a user box and imports supported samples into a bounded CPU grid. The fine importer is private to stereo. Live size checks remain unchanged.

## E108 - Experimental 50 µm grid

For sub-0.1 pitches, decouple the truncation band and confidence scale from grid spacing. See [fine fusion](native.md) and E108 in experiments.md for measured tradeoffs.

## E109 - Offline pose and subpixel refinement

The optional adaptive volume adds a second moment and 16-bit phase mask stored as a float for 16 bytes total per voxel. The slab planner and UI account for both. See [D11 fusion](refinement.md).
