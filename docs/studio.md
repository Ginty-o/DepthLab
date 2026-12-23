# DepthLab Studio · Acquisition and review

## E193 to E195 / Room survey

For the widest field, choose **Full view** on Wi-Fi. Keep some furniture or a doorway visible while turning past flat surfaces. Slowly translate between viewpoints. Include the wall base and floor together, then revisit the start. Check the IR exposure hint during the walk. The hint does not change camera or emitter settings.

Open **Room layers** on an untrimmed Room scan. **Measured points** includes repeated near returns, including gaps in the triangulated mesh. **Include distant** adds approximate long-range observations when present. The **20 m trial** must be enabled for new long-range capture. **Stationary view** shows one camera position when available.

**Confirmed surface** shows faces with at least two supporting samples at every corner. Toggle **RGB** there for camera color. **Inferred planes** shows an approximate layout where gravity and repeated measurements support it. Orbit and compare the two from the same camera position. Missing walls or floor mean insufficient evidence. The inferred patches are display only. Use **Back to 3D** to return to the original geometry for export or measurement. Reprocess from the recording to obtain new alignment and moving range data. See [evidence and limits](e195.md).

## Wi-Fi scanning

Use Home > Scanner connection > Direct Wi-Fi > Join scanner Wi-Fi, or specify a private router endpoint. On a new wireless connection, both Room and Object default to Full view (20 fps). Center crop (25 fps, 10 fps live color) is optional. You can change either independently during setup. A changed camera choice clears the ready check. Keep a corner or furniture centered in the narrower Room view. Both retain every delivered color image. USB Rapid stays at 40 fps. See [profile performance and limitations](e187.md). Keep the operator within reach to power off if shutdown is unconfirmed. See [wireless setup, warnings and validation](e186.md).

Room keeps the last measured surface on screen while alignment is uncertain. The inset shows incoming depth. Slow down and return to a familiar corner. See [the walk and replay comparison](e188.md).

## E185 / Room views and illumination

After verified startup, a weak light return warns during a Room scan. Move closer or include a nearby edge. Both lights stay requested until stop or a fault. Stop manually for abnormal behavior and power off if lights stay on afterward. Hold briefly at the start to establish Gravity. Disable Gravity to see the original scanner orientation. In saved Room review use Front for the upright starting view. Auto brightness applies to the camera, RGB depth and RGB review without changing recording or export. See [Room results](e185.md).

## E184 / White fill during a Room sweep (superseded by E185)

Room starts with IR and white fill. If Studio can no longer verify white fill but both depth cameras have strong evidence, it turns off white fill and shows an ambient color message. Keep scanning normally. RGB can be darker until the next scan. Stop if the light stays on after its off message. Check both lights at stop and power off the scanner if needed. For a continuation, start on a previously scanned textured corner. Only views that align to the earlier pass can be merged. See [Room sweep tests](e184.md).

## E183 / Moving through a room

When turning, keep a textured edge or corner in view and overlap consecutive views. During a pan, Room can check the brightness of surfaces that stayed visible as darker areas entered the image. A sustained loss of camera evidence still stops capture. Check that both lights went out. If either stays lit, power off the scanner. The interruption message now distinguishes a weak start from a loss during motion. See [Room sweep checks](e183.md).

## E182 / Starting Room scans

Start about 1 m from a textured corner or door frame. Hold still until tracking starts, then aim farther. If the light response is too weak, verify that both lights have gone out before retrying. A **Recovered** scan contains only the usable part of an interrupted recording. See [Room startup checks](e182.md).

## E180 / Room distance trial

Choose **New scan > Room > 20 m trial** and hold still for a second at each useful view. **RGB depth** samples a wider stereo search. Open **Room layers** after processing. Click once in **Stationary view** for approximate camera distance or twice to estimate a span. Enable **Include distant** under **Measured points** when repeated distant points are available. The mesh and tracking still use nearby surfaces up to 3.4 m. See [20 m trial and limits](e180.md).

## E179 / Room review

After a Room scan or rebuild, try **Coverage** beside Front. Orange areas have little repeat support. **Floor plan** opens a level section if enough quiet motion samples were available. Set the slice height, drag the teal handles and use **Export SVG** to keep a millimeter-scale draft. Furniture may appear as a wall. Keep the original PLY and its .room and .rgb files together. See [Room review, limits and verification](e179.md).

## E178 / Object, Room and RGB

Choose **New scan > Room** for a markerless 15 mm grid. Keep a corner or nearby furniture in view, move slowly and pause at useful angles. **Map** shows coverage. **RGB depth** shows a current camera-colored point cloud during scanning. In review click **RGB** beside Front on the standard or detail mesh. Try **Lift shadows** in dim rooms. Gray indicates a missing camera match. First use needs the recording and writes an optional RGB companion. See [Room and RGB](e178.md) for coverage, recovery limits and import formats.

## E177 / Examine the hallway in color

Open the [stationary color burst](e177.md) with --view NEW_DIR/all.ply. Switch between All estimates, Checked, Original and Unchecked only. Use Match status to see weak returns in orange, Camera RGB to see brightened texture and 3D overview to see depth spread. Disable Gaussian splats for individual points. A click inspects one depth estimate.

## E176 / Map a room

In a project, start a new scan and select **Room**. Begin around 1 m from a corner with the floor visible. Sweep slowly, pause for a second at useful angles and keep a nearby feature in view. Tracking can pause on featureless walls. This mode uses 15 mm voxels, a 3.4 m forward cutoff and automatic room reconstruction on Stop. Expect gaps beyond 1.4 m. See [room tests and PLY review](e176.md).

## E175 / Choose recording and mesh quality

**RAM first** compresses the continuous USB recording in memory and saves it automatically on Stop. It switches to disk if memory runs low. A crash can lose unsaved data. Choose **Disk** to write as you scan. Keep free space for the full original and the build. Wait for the save and verification to finish.

Choose **Fast** for the base mesh or **Standard** for automatic stereo detail. For a single complete markerless pass choose **Adaptive** or **High** during setup or beside **Reprocess** for a 0.20 mm grid. Adaptive uses fewer measurements on flat regions. High samples the full grid. Check final pitch and confidence before measuring. See [E175](e175.md) for fallback behavior and comparison.

## E174 / Optional high density rebuild

For a single markerless take, --finish-detail TAKE POSES NEW_DIR 0.20 0.48 uses a 0.20 mm grid and a 0.48 mm depth scale. Use --view NEW_DIR/scene.ply for inspection. Large surfaces can take several minutes and multiple GB. The original automatic settings remain in use for Finish and Reprocess. See [E174](e174.md) for comparisons and limitations.

## E173 / Native surface matching

Finish or Reprocess a single markerless take to use [native detail processing](e173.md). Studio saves the standard mesh first. Stereo, color feature matching, infrared verification and gyro refinement run in Rust without Python packages. If joint alignment cannot be verified, Studio tries stereo detail and retains the standard mesh. Check build.log for coverage, retries and spacing. The 7,200-pair limit applies to joint refinement. Larger or recovered takes can still use bounded stereo.

## E172 / New markerless scans

Select **Markerless** in **New IR scan** for guarded tracking. If Studio says **Fusion paused**, slow down and show a distinctive part of the scene already scanned. Include an edge or corner with visible texture. You can return to an earlier area. Wait for tracking to resume, then sweep across any gap again. The recording continues while the surface waits for a verified position. An independent red alignment warning still warrants inspecting the result.

The setting is saved with the scan. Continuing or rebuilding an older scan retains its original tracking recipe. Marker-assisted and fixed layouts are unchanged. See [E172](e172.md) for offline comparison and limits.

## E171 / Alignment warning

During a markerless scan, a red alignment warning means matching features repeatedly landed in different places. The displayed distance is the largest confirmed discrepancy. Stop and check for duplicated surfaces before measuring or adding a pass. Studio continues recording until you stop. If scanner alerts are enabled, Studio requests the usual loss sound. Local tracking can still be active. The warning stays visible and the scan list flags new takes with this warning in their timing log. Recording verification only checks the saved data. A blank or repeating scene can still defeat the check.

See [E171](e171.md) for the replay, warning criteria and limits.

## E170 / Watch a surface fill in

During a Rapid scan, leave **Show live surface** on. **Gray** shows initial coverage. **Teal** appears where repeated stereo measurements support a finer surface. Keep small features near the center and make a slow overlapping pass. The camera can move faster than the surface updates. Scroll to zoom, drag to orbit and select **Follow scanner** to return. The triangle count refers to the fine layer, including parts outside the current view. Low memory or a busy GPU can leave some or all of the view at initial coverage. A gray area alone does not mean the recording is missing.

For a new single markerless scan, **depth maps prepared** counts candidates for reuse. Finish checks the recording and trajectory before using them. The final detail pass can correct drift and reject points. Use the finished surface to measure. The 0.38 mm preview grid describes sampling and carries no 0.05 mm guarantee. [Results and limitations](e170.md).

## E169 / Resume an interrupted build and inspect support

Open the unfinished scan's standard mesh. Choose **Resume build** when available. Studio checks stored stages and creates a new version, rebuilding stale stages. Before the first checkpoint, use **Reprocess**. Under memory pressure Studio can increase the standard spacing and report it in the scan health record. A completed build always keeps Reprocess available while the recording exists.

On new detail meshes choose **Confidence** next to **Front**. Orange highlights less consistent or weakly supported areas. Teal indicates stronger evidence. The colors do not establish a dimensional tolerance. Click Confidence again to restore the previous material. Keep scene.support alongside scene.ply for review. [Validation and limits](e169.md).

## E166 / Recovering a scan and finishing detail

If capture stops unexpectedly, check that illumination is off. Power off the scanner if illumination persists. Studio keeps the recording and attempts to build from complete stereo pairs. After a crash, open the project marked **Recovery available** and choose **Recover scan**. Wait for the standard mesh. For a new pass, choose **Continue scan**, verify the connection and start on an overlapping part of the same scene. The new pass previews independently. After Stop, Studio replays both passes, aligns the new views against the earlier map and saves a combined version. If alignment fails, use **Actions → Build last pass separately**. Always keep the source files with their project.

The live counters separate incoming stereo gaps, skipped preview work and tracking losses. A missing display update does not imply missing stored data. Recovery can end at an earlier clean block and does not certify a normal hardware shutdown.

**Stereo detail** uses calibrated infrared depth at the accepted camera poses when color-assisted correction is unavailable. Compare it with **Standard** in the same view. The spacing label describes reconstruction sampling. It makes no accuracy guarantee. Combined passes build a standard mesh. E167 adds an independent detail stage for an interrupted single markerless recording. See [recovery, detail checks and test results](e166.md).

## E165 / Interruptions during scanning

A frame discontinuity means the camera counter or timestamp jumped. During a continuous USB scan, Studio can continue past an occasional missing stereo pair. It resumes with the next matched left and right images. No action is needed. The timing report counts these gaps separately from display queue drops and tracking failures.

If the two eyes disagree, timing is inconsistent, or another gap arrives before a second of clean frames, Studio can still stop. Keep the partial recording and accompanying logs together for diagnosis. An interrupted file does not have the guarantees of a saved take. See [continuous scanning](continuous.md).

## E164 / Recovering a lost scan

Choose **New IR scan** and **Markerless** to use [scan-wide recovery](e164.md). If tracking is lost, slow down and show any distinctive area you already scanned. A corner with two or three surfaces is easier to locate than a broad flat face. Keep the scanner steady briefly when tracking resumes. There is no need to find the last camera position. Keep the subject fixed relative to its surroundings.

Existing scans continue and reprocess with their original settings. Start a new scan in the same project for this version. Marker assist and fixed markers are unchanged.

## E163 / Markerless scanning

The earlier DLPROJECT6 scans use [adaptive recovery](e163.md) during acquisition and reconstruction. Existing scans keep their saved tracking settings when reopened, continued or rebuilt. If final checks fail, keep the reported recording and its diagnostics together. An unverified partial cannot be opened as a completed scan.

## E158 / From project to mesh

Build from the repository with `cargo build --release --workspace --locked`. Launch `target/release/depthlab-studio.exe`. Only one Studio instance can use the scanner. The CLI remains the default Cargo target.

1. **Choose a project.** Create one or open an existing one. The header follows the current project and scan. Select the project name to return to that project, or the logo for all projects. The separate **Earlier scans** list holds older standalone recordings. [Home](home.md) covers storage, calibration, USB checks, imported meshes and alignment.
2. **New IR scan.** Enter a name or keep the next suggested one. Use **Markerless** for a textured, shaped scene. Use **Marker assist** for extra dots without a surveyed layout. An imported [fixed marker setup](home.md#fixed-marker-setup) becomes the project default. Choosing a different mode gives the scan its own origin.
3. **Prepare scanner.** Close EXStar and other Studio instances. Use SuperSpeed USB. Stay behind the scanner with the target steady, the light path and reflections clear and vents open. Confirm readiness. Wait for **Ready** and tap the center Scan button within 30 seconds. This is a start window. Capture has no duration limit. Cancel while waiting if the scene changes.
4. **Scan.** Move slowly with overlapping views. The time shown is elapsed. The scanner chirp signals stable tracking or recovery. A lower sound signals sustained loss. Bring the last tracked view back into sight. Keep five or more fixed markers in view when using that mode. Scanner sound alerts default on. Tap the physical or on-screen + and minus buttons to step stereo exposure through Low, Medium and High. Release between presses.
5. **Finish.** Tap Scan again, click **Stop and build mesh** or press Space. Esc during capture also requests a stop and save. Monitor until both lights are off. Power off the scanner if illumination remains on. Storage and device checks can stop acquisition early. A disk-reserve stop prioritizes saving. Let processing finish or use the available cancellation control before leaving.
6. **Review.** The live 1.5 mm coverage layer is for positioning. Where available, the 0.38 mm detail preview appears over it. Studio builds a standard mesh first (1 mm for a new scan). Eligible single markerless takes then run the [GPU detail pass](dense-stereo.md) automatically. This requires a hardware compute adapter, the local [detail dependencies](d39-40.md), color, IMU, verified motion and overlap, at most 7,200 pose rows and scratch space. Recording can run longer. If detail fails, the saved standard mesh remains available. Marker modes currently build standard only. Voxel spacing describes the grid. See [D41](d41.md) for accuracy evidence.
7. **Manage storage.** Use [Actions → Delete scan](home.md#continue-or-remove-a-scan) in a project to review and permanently remove the selected scan and its exclusive recordings. **Review storage** keeps the scan and its meshes while removing an eligible recording.

### Continue a scan

1. Choose **Continue scan** on a project row or while reviewing a recorded scan. Save or undo edits first. Check the source, pass number and suggested combined name. The previous tracking mode and fixed marker coordinates carry over. The project must still contain each source recording. A recipe supports up to 16 passes.
2. Leave the object fixed. Begin with overlap at the last tracked view. For marker tracking, keep at least five recognizable markers in view. Follow normal scanner preparation and start with the physical Scan button.
3. The live preview shows this pass. Stop as usual. Studio replays the recordings in order and builds a new combined standard mesh. Earlier detail layers, recordings and edits stay intact. Continue from the newest combined version to add more. The single-pass detail builder does not process a combined layer.
4. If a pass cannot lock, use **Actions → Build last pass separately** on the failed version. This creates a standalone reconstruction from its last recording. You can then try **Align surfaces**. You can also retry from the last good version with more overlap.

### Working with the surface

Open **View mesh** on the matching scan. If both versions exist, compare **Standard** and **Full detail** or **Partial detail** from the same viewpoint. Partial results identify the tracked interval used. Standard includes all accepted poses. The detail pass starts at 0.38 mm and retries at 0.48 or 0.60 mm only when the surface exceeds capacity. Check the displayed pitch. Each keeps its own edits. Large surfaces use an available-memory check. The normal 4 million vertex and 8 million triangle limits can rise to 8 million vertices and 16 million triangles with sufficient RAM.

- **Reprocess** in the scan or saved mesh header rebuilds from the source recording in the selected project. Each run creates another layer that shares the recording. Existing mesh edits stay on their own layer. Save or undo unsaved cuts before reprocessing. The command requires a reconstruction recipe and access to every original recording. Standalone imports and trimmed copies have no source recipe.
- **If processing stops**, open **Details** on the failed layer. Studio records the last rebuild stage and any available panic message in the history beside the project recipe. A failure during offline processing requires no scanner reset. If the standard mesh was saved, you can still review it.
- **View cube** in the upper right of the mesh area works in all tools. Drag to orbit, click a visible face or an arrow for another direction, or click ISO for the isometric view. Face snaps and ISO fit the scene. The cube hides when the view is too small.
- **Orbit** with a drag, pan with right or middle drag, zoom with the wheel. **Front** or F resets the view. **Appearance** controls shading, lighting and wireframe.
- **Trim** by clicking a connected part or left dragging a selection box through the surface. Right drag orbits without changing your selection. Middle drag pans. Shift adds and Ctrl subtracts. Inspect with **Frame selection**, then **Keep only** or **Remove selected**. Undo and redo work in memory.
- **Measure** using surface picks. Follow the prompts for distance, angle, diameter, offset or step. **Section** intersects the retained triangles with an axis-aligned plane. Export section segments to CSV.
- **Save to project** creates a new layer after trimming. **Export** writes PLY, OBJ or STL in mm. Both use retained triangles, regardless of highlight or section clipping. Source geometry stays intact. Save each edited version you want to keep before leaving.
- **Actions** on the scan row gives playback, rebuild and storage review when available. A new scan creates an independent layer. Use **Align surfaces** to combine existing geometry.

### Offline entry points

Use `--library ABSOLUTE_DIRECTORY` to start at another root, `--view MESH.ply` for a single surface, `--playback TAKE.dlfr` for default tracking or `--playback SCAN.dlproj` for a single take with its recorded settings. `--rebuild-project SCAN.dlproj` starts offline processing. Keep the source checkout at the build location. No device is needed for review or replay.

## Historical development notes

The entries below describe earlier experiments. Use the E157 instructions above for current controls.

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

The former Detailed live mesh switch is historical. Studio now starts with coverage and enables progressive refinement automatically when resources permit. Offline --quality-mesh TAKE POSES NEW.ply and --stress-detail TAKE are separate from Finish. See [D18](d18.md) for limitations and commands.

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

## E153 - Original detail workflow

The experimental [E153 workflow](d39-40.md) has been superseded by [native matching](e173.md). For saved poses use --finish-detail TAKE POSES NEW_DIR auto. To rerun fusion on a retained archive use --detail-volume DEPTH.vol NEW.ply 0.38. Use --motion-csv TAKE NEW.csv for motion alone or --rgbd-motion TAKE POSES NEW_DIR for combined extraction.


## E167 / Reprocessing a recovered markerless scan

After **Recover scan** or **Reprocess**, Studio saves the standard mesh first. For a single markerless take it then checks the complete pairs again, compares overlapping infrared views and attempts a separate **Stereo detail** surface. A recovered take starts at 0.48 mm spacing. In the viewer switch between **Standard** and **Stereo detail** at the same viewpoint. Look for doubled edges, especially after a return to an earlier view. Missing surfaces are left open. For small parts, start with a clear near-square view, keep the object fixed and add shallow angles with substantial overlap. See [E167](e167.md) for limits.


## E168 / If detail processing stops

For automatic processing Studio can retry a failed color volume using stereo, regenerate failed stereo cache data from a complete recording, and increase spacing on a memory or viewer limit. The standard mesh stays available. Check the spacing label and the detail folder's build.log for the route and reasons. Cancel stops these attempts. No retry can create missing evidence. See [retry policy](e167.md#e168--automatic-retries).

## E189 / Room tracking and point preview

Room opens in **Points**. Warm colors mean nearer points. New points show the latest aligned view over accumulated coverage. **Mesh** previews the fused surface. **RGB** shows the current colored depth frame. During a loss the room map stays put and the inset shows the live view. After processing Studio opens the finished mesh. See [Room tracking](e189.md).


## E190 / Room alignment

Wi-Fi Room tracking now checks previously seen wall patches and visual landmarks. Auto brightness lifts the live camera and RGB display while retaining recorded values. Reprocess to apply tracking and fragment cleanup to an old recording. A high tracked percentage cannot guarantee alignment on a long walk. See [E190](e190.md).


## E191 / Room tracking and measured surfaces

For new builds, open **Room layers** in the saved scan and select **Measured points**. It shows repeated stereo returns even where there are gaps in the mesh. The stationary view and distant point toggle depend on corresponding range data. **Floor plan** uses the recovered points automatically. A local floor estimate gives a rough slice origin. Spread describes variation between sampled tile heights. Check candidate walls against known distances. Older meshes need a rebuild from the recording to create the additional layer. [Tests and limitations](e191.md).
