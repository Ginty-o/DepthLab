# DepthLab Studio · Acquisition and review

## E156 / Home

Click the logo to return to [Home and multi-scan projects](home.md). This is the default start page. The USB and calibration actions, saved-surface alignment, import restrictions and storage tradeoffs are covered there.

## E155 / Scan, process and compare

Read the [workspace guide](ui.md) for navigation, orbit, editing, measurement, exports, project history and cancellation.

Build with `cargo build --release --locked -p depthlab-studio`. Use the regular depthlab-studio.exe. Offline detail requires Python and the local dependencies in [D39 and D40](d39-40.md). This workflow supersedes the E153 opt-in setting.

- **Prepare.** In Scan, choose a duration or Continuous, select Markerless and leave Full detail / 0.38 mm checked for a new single take. Close vendor apps, use a clear path and stock cooling, confirm readiness and click Prepare scanner. The center key is armed for 30 seconds.
- **Capture.** Tap center once to start. While mapping, tap again or press Space to stop and save. With a lit preview selected, center first enters mapping. Esc cancels a take. Keep monitoring the scanner until lights are off.
- **Exposure.** Tap + or minus to step through 650, 2000 and 4000 raw stereo settings. Use the same controls on screen. Requests while armed wait until the stream settles. Release between actions. A held or double gesture changes one level. Mixed keys are ignored. Manual steps override experimental Auto. The per-take exposure.csv records commands against completed pair counts. It does not label individual images.
- **Processing.** Live preview uses 2.5 mm voxels or 1.5 mm with Detailed live mesh. The standard mesh uses the selected pitch, 1 mm by default. Full detail starts after standard for one eligible markerless take, including on physical stop. The progress bar uses take counts for standard and weighted stages for detail. Time estimates can change. The standard mesh stays available during processing and on detail failure. Detail requires color, IMU, sufficient verified overlap and motion, up to 7,200 pose rows and several GB of scratch space. A static view or short test may fail the checks. Longer recording still works. For multiple takes choose Pause for another take, return to the project, resume and select Finish and rebuild. This uses standard reconstruction. A disk-reserve stop prioritizes saving.
- **Review.** Switch Standard and Full detail at matching zoom and orientation. Copy the shown mesh path. Open Meshes to revisit results without replaying. Select a file, drop a PLY, paste a path or use `depthlab-studio.exe --view PATH.ply`. Saved pairs use NAME.ply and NAME.detail/scene.ply. The viewer accepts native DepthLab ASCII triangle meshes and D38 local mm meshes, up to 4 million vertices and 8 million triangles. Use Ice, Clay, Metal, Depth or Normals on GPU. The wheel zooms at the cursor. Saved surfaces keep their triangles during orbit. Use Front or F to restore upright orientation. Fine crop requires standard coordinates. Voxel pitch describes the reconstruction grid. See [D41](d41.md) for measurement results.

For long USB IR Rapid takes see [Continuous](continuous.md). The 4, 12 and 30 second presets remain available. Use --library with an absolute directory to store new recordings and derivatives on a suitable volume.

See [stationary 3D](stereo.md) for the E90 IR snapshot, geometry and exports. The ambient control remains separate.

## Running the development build

From the DepthLab root on Windows, run the following commands.

~~~powershell
cargo build --workspace --release --locked --offline
./target/release/depthlab-studio.exe --audit
./target/release/depthlab-studio.exe
~~~

Studio expects the source checkout at its build location. Its library lists private local/*.dlfr files. Startup lists recordings in descending filename order without talking to the scanner. Choose another take, switch between the two mono views and texture luma, play using cached timestamp intervals or scrub. The display uses quarter-size grayscale images with optional contrast adjustment. Playback by frame number is for inspection. Use native ticks for alignment. The stacked wireless views use provisional top/bottom ordering. Never feed the preview cache into geometry.

Ambient USB recording is available for a supervised 3 or 5 seconds, with the scanner at SuperSpeed and EXStar closed. It uses Windows PowerShell, the existing link guard and the release CLI. Confirm airflow, unobstructed vents and a stable target first. A fresh take is written to local/ with native packets and telemetry. The SDK checks idle, cooling, stop and quiet USB. Remain present until verification ends. The recording opens after completion. No optical commands, automatic reconnection or calibration writes. If shutdown is uncertain check the scanner before another take. The Studio capture button has not been exercised on hardware.

## E89 decision

Move to app development with the post-E49 FAST seed. For the E86 full-board limited candidate the largest relative difference across six focal components is 0.328 percent. Principal point distances are 9.13, 13.14 and 10.83 pixels. Stereo center separation is 96.69663 versus 96.71637 native units. Older-view pooled reprojection error is 0.7943 versus 0.7763 pixels. These compare optical models initialized with FAST. They do not demonstrate independent factory calibration, laser calibration, firmware interchangeability or physical scale accuracy. See steady-white.md, board.md and calibration-ux.md. Further calibration UI testing is parked.

## Roadmap

1. Use full-resolution native USB frames with the FAST intrinsics, distortion and extrinsics. Rectify stereo, establish valid disparities, reject inconsistent matches, triangulate one scene, inspect and export PLY. Start with saved pairs. Distinguish measured geometry from interpolated output.
2. Add a live bounded preview, responsive stop and per-stream statistics. Integrate the verified IR path with cooling and stop handling. Expose Wi-Fi capture after the ownership and disconnect paths are integrated.
3. Add frame registration, tracking loss and recovery, then fusion, mesh cleanup and color. Align motion axes and timing against camera motion before using the IMU for pose.
4. Treat independent laser geometry, routed networking, and removal of vendor calibration file dependencies as separate work. Preserve firmware controls. No repeat button, battery or endurance trials are scheduled.

## E92-93 - [Stationary and live depth](live-depth.md)

See the linked controls and verification results. The app now prefers the first IR-prefixed recording in descending filename order. The supervised live depth controls are separate from the original record buttons.

## E94-95 - [IR Rapid](rapid.md)

Use the live rapid checkbox for 40 Hz stereo. A separate short exposure and optional motion guide are available. Preview saves CSV measurements only.


## E96-97 - [Tracked mesh](tracked-mesh.md)

Use Track + mesh for native IR and Rapid. Rapid now records native images and IMU automatically with the four-second supervised IR mode.


## E98-E100

Scan opens without auto-loading a recording. Prepare scanner waits for a physical tap after setup. Rebuild and inspect the full surface and largest component offline. See [volume projects](volume.md).


## E101

Select 4, 12 or 30 seconds in Scan. A valid pause saves without rebuilding. Back to resume or finish returns to the project. The live preview checkpoint lasts only in this process. See [scan sessions](volume.md).


## E102

E102 resolves preview saturation by coarsening display samples, shows unregistered depth on loss and saves timing alongside subsequent recordings. See [extended scan](volume.md).

## E103 � Scanner view

Live preview before mapping is optional. It starts lights and records raw data immediately. Preview and mapping share the same timer. Use Scan, Space or Start mapping when depth appears. A subsequent press requests pause. Default prepared mode skips this extra start. The overhead path shows accepted camera positions, breaks on loss and marks heading in gold. The inset shows current depth. Scanner view follows the pose. Drag to orbit and Reset to restore scanner view. Final rebuild opens from the first registered viewpoint. Controls do not alter saved geometry.

Offline commands accept fresh outputs. Use depthlab-studio --mesh-including-preview FILE.dlfr NEW.ply to explicitly include the lit lead-in. Ordinary --mesh honors the marker. Use --texture-view FILE.dlfr INDEX NEW.png for a zero-based upright, subsampled grayscale texture preview and nearest stereo timing. This is a diagnostic, not a calibrated RGB export.

## E104 - D10.1 through D10.4

Finish and --mesh use extra low-contrast and horizontal scale hypotheses. Live registration keeps the faster two-pass matcher. Both paths use the same pose validation and fusion rule. Preview generates a surface every second integration and reports the cumulative update count. The UI can skip revisions when busy. --replay-depth also times 30 CPU renders of the last preview mesh at 960 x 540, excluding texture uploads and display. Use a fresh Studio process after upgrading.

## E107 - D10.6 through D10.8 native detail

After single-take Finish, pick two corners on the displayed surface and use Fine crop. See [offline workflow and CLI](native.md) for bounds, pitch, cost and limitations. Refresh the Studio executable before testing.

## E108 - Experimental 50 µm grid

Fine crop now offers experimental 0.05 sampling. See [limits and benchmark](native.md). Use a small, repeatedly observed crop.

## E109 - Offline pose and subpixel refinement

Fine crop offers independent trajectory and subpixel options for single-take rebuilds. CLI supports --optimize, --marker-track, --board-motion and --refine. See [D11 workflow](refinement.md).

## E111 - Marker assist

Enable **Marker assist · experimental** before scanning. See [the workflow and readouts](hybrid.md) for the sampled marker inset, single-take rebuild and offline commands.

## E112 · Test B

See [Test B](hybrid.md#e112--test-b) for offline marker-only and matched-pose mesh commands. Strong disagreement can still leave the ordinary display tracking a sliding surface.

## E113 · Adaptive tracking and tabletop replay

[D12 adaptive tracking](adaptive.md) supersedes the original marker sampling policy. Enable Marker assist on a new single take. The tabletop button becomes available after Finish.

## E115 · D13 replay and recovery

[Recovery and optional mesh commands](recovery.md) describe the live fallback, single-take automatic Finish and offline alternatives. New hardware validation is pending.

## D14 · Replay and Finish

With Marker assist enabled on one USB RapidFill take, Finish now produces a measured trajectory, landmarks, a decision trace and an optional .consistent.ply and .consistent.png beside the full output. Use the filtered mesh for inspection of floating foreground, and compare the original for thin parts. The live surface remains a preview. Run --score TAKE.dlfr NEW.csv for a paced replay with a new trace. See d14.md for the regression commands. Existing --hybrid remains a separate offline experiment.

## E118 · D14.11 physical validation

For a 30-second direct RapidFill take, Guide 30 s validation sweep shows motion cues timed from light start. The physical trace scorer accepts --physical for unpaused full sweeps. Check the raw timing summary and mapping window independently.

## E119 - PCB inspection

Choose Shallow relief in the offline crop panel for a surface facing the first view. Use 0.10 mm for the board, 0.05 for a small region. Stride 1 uses all accepted views. The oriented --relief CLI adds optional --photo ID for a separate colored PLY. See [D15](d15.md) for usage, viewer and validation limits.

## E120 - D16 PCB and STEP comparison

--photo-stack TAKE POSES NEW_DIR CX CY CZ NX NY NZ exports calibrated plane lookups and raw color frames for an offline comparison. Limit 128 texture IDs. [D16](d16.md) covers tiled rebuilding, Python analysis and the local STEP viewer. This is a CLI workflow.

## E121 - Markerless IR tracking

Select Markerless for ordinary Rapid IR scans. New projects already default to it. Existing recipes remember Marker assist. Switching clears cached preview alignment, so choose before the first take. For a clean comparison use a fresh project. Keep the scanner still during startup, then keep overlapping corners, ridges or objects at several depths in view. A blank plane cannot constrain sideways motion. Adding irregular markers and selecting Marker assist remains useful in repetitive scenes. Calibration-board rules are unchanged.

For a local comparison use the following with fresh outputs. Passing a raw Rapid recording to --mesh uses default markerless settings. --score alone is the marker-assisted benchmark. Check the scheduled count against the expected duration because the markerless report can detect interior holes only.

```
depthlab-studio-markerless.exe --score-markerless TAKE.dlfr trial.csv
depthlab-studio-markerless.exe --mesh TAKE.dlfr trial.ply
python scripts/markerless-report.py trial.csv --reference trial.poses.csv
python scripts/regress-tracking.py 1200 trial.csv --finish trial.poses.csv
```

## E123 - D17.7 through D17.15

Markerless remains the default. Choose Auto to detect stickers opportunistically or Marker assist for a prepared scene. An established marker map can block fusion if measurements conflict. Use a single take in Auto. In offline detail inspection enable trajectory optimization and Refine against earlier surfaces for a markerless project. See [D17](d17.md) for CLI, coverage and recovery limitations.

## E124 - D17.16 A and optional smooth mesh

After a completed mesh use Export smooth copy for a separate .smooth.ply and PNG. The viewport and picks retain the original. CLI --smooth-mesh INPUT.ply NEW.ply PITCH accepts native DepthLab XYZ ASCII triangle meshes. Specify the actual voxel pitch in mm. Check with python scripts/surface-check.py INPUT.ply NEW.ply PITCH. Use the original when measuring.

## E125 - D18 mesh quality and CAD verification

Check Detailed live mesh before starting a fresh session for 1.5 mm preview with slower mesh refresh. It resets on project load. Offline --quality-mesh TAKE POSES NEW.ply and --stress-detail TAKE are separate from Finish. See [D18](d18.md) for limitations and commands.

## E126 - D19 sensor and view evidence

Offline --evidence TAKE POSES SOURCE.ply NEW.ply produces a per-source-vertex CSV and separate cut test copy. Use scripts/evidence-view.py on original uncut meshes with their own reports. See [D19](d19.md) for --repeatability, --samples, --local-bench and --plane-mesh. GUI defaults unchanged.

## E127 - D20 tracking and dimensions

See [D20](d20.md) for the map agreement bar, --score-complete, --score-recovery, --score-recovery-paced, --rgbd and --adaptive-mesh. Recovery is offline only. Unpaced output is throughput, not sensor FPS. A gray agreement bar means insufficient overlap. The preview gate cannot establish global accuracy.

## E128 - D21 revisit and dimensional checks

See [D21](d21.md). Watch for advisory drift warnings on Rapid revisits. Select two broad parallel patches for the step and optional signed error. --landmarks, --score-detail-paced and --score-detail-recovery are offline. Studio still uses the conservative tracker for live mapping.

## E129 - D22 drift and accuracy

Markerless offers Experimental sparse recovery. Enabling it saves DLPROJECT4 and clears the prior preview. With Live fused mesh selected, Experimental · last corrected snapshot appears after a successful rebuild. Uncheck to return to the raw fused view. Snapshots lag and may cover only a subset of the scene. Finish uses the project tracking mode. Offline --close-loops and --close-inertial create separate pose files. See [D22](d22.md).

## E132 - [D23 performance and observations](d23.md)

Rapid sidecars and headless pressure, recorded timing, burst and oriented PLY commands are documented in the linked guide. The observation archive is an offline CLI export.

## D24 offline HQ

[HQ workflow and benchmarks](d24.md). From single-take Finish pick two corners, then Fine crop and Experimental HQ. Leave shallow relief off for depth layers. The measured PLY stays separate from smoothing and optional projected color.

## E136 · Sparse dual contouring

For a saved single take choose Fine crop, Experimental HQ and Sparse dual contouring. Use native axes and a small region. Start at 0.20 mm and stride 12 for a quick check, then stride 2. The budget estimates sparse field storage only. Rebuild with a fresh file name. Review Surface support and Open edges before using the mesh. The smooth and photo files are separate derivatives. Leave sparse mode unchecked for the previous HQ method. See [E136](d25-27.md).

## [E138 · D29.1](d29.md)

With 30 s selected and preview off choose Shift for small translations or Arc for a circle and lateral arcs. Both start and end with five seconds still. Standard retains the prior optional prompts.

## E152 - [Point display and postprocessing](d37-38.md)

In the new build the first three point updates show provisional points. Confirmed points replace them as observations accumulate. Sparse views can temporarily look thinner. The 200,000-point display budget does not limit a saved reconstruction. To test a corrected surface use scripts/pipeline38.py with the saved Rapid recording and matching pose table. This separate offline workflow writes new files. The live viewport and regular Finish do not run the global correction or local patch solver.

## E153 - [Optional detail after Finish](d39-40.md)

In Scan select Markerless. On a project containing one take, check Detail pass after Finish, then Finish. The regular mesh is saved first. A successful second pass displays and writes scene.ply in a separate .detail directory. On a failed check the regular result remains available. Check build.log for subprocess diagnostics. A Rapid recording needs matching color, stereo, motion and enough verified revisits. This experimental pass handles up to 7,200 pairs, requires Python with the E152 packages and can use several GB of private scratch space. It runs offline for minutes. The project, original pose CSV and DLFR remain intact.

For an existing pose table use --finish-detail TAKE POSES NEW_DIR 0.38. To rerun only fusion use --detail-volume DEPTH.vol NEW.ply 0.38. Use --motion-csv TAKE NEW.csv for motion alone or --rgbd-motion TAKE POSES NEW_DIR for combined extraction. This job does not change capture settings, live pose estimation or standard Finish.
