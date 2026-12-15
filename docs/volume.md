# D7.2 and D8 · Volume projects

## Workflow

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
