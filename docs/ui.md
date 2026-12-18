# Studio workspace / E155

> Historical controls. Follow the [current Studio workflow](studio.md) for project navigation, untimed capture, scanner feedback and mesh editing.

Build with `cargo build --release --locked -p depthlab-studio`. Run `target/release/depthlab-studio.exe`. The CLI remains the default Cargo target. The review and replay steps below work with a disconnected scanner.

## UI1 / Find your work

- **Scan** owns the active take and processing controls. **Hide panel** expands the viewport.
- **Meshes** opens a saved reconstruction directly. Drop a supported PLY, paste its path or select it from the list.
- **Library** finds projects, recordings and completed outputs. **Diagnostics** keeps developer tools separate from acquisition.
- The header follows the current activity. Idle means Studio has no active job. The label alone does not establish a USB connection.

## UI2 / Inspect the actual surface

For an existing pair, select Standard or Full detail. The camera stays in place when switching. Look for the GPU label, triangle count and orientation on the mesh itself. The percentage beside them is zoom. The saved viewer accepts DepthLab and D38 local triangle PLY files in supported ASCII layouts, up to 4 million vertices and 8 million triangles. The loader does not import arbitrary PLY, OBJ or STL files.

| What you see | Grid or geometry |
| --- | --- |
| Live fused mesh | 2.5 mm preview, or 1.5 mm with Detailed live mesh |
| Standard | Selected pitch, 1 mm by default |
| Full detail | 0.38 mm grid for an eligible single take |
| Saved mesh in GPU view | Every retained triangle, including while orbiting |

Grid spacing does not establish dimensional accuracy. A live display budget cannot be used to count saved faces. In Orbit, drag to turn, right-drag to pan and use the wheel to zoom at the cursor. **Fit** keeps the angle. **Front** or **F** restores the upright camera view and fits the bounds. Use F outside text entry. Back, Right and Top are fitted presets. The axis indicator rotates with the model. Native positive X points left in the upright view, positive Y up and positive Z away. This matches the oriented sensor image.

A back view reverses apparent left and right. The badge turns amber. Scans are often open surfaces, so gaps can show geometry behind them. Use Ice, Clay or Metal and move the light to distinguish relief from shadows. Depth and Normals help diagnose surfaces. Turn Wire off to examine occlusion. CPU fallback retains solid triangles during orbit at reduced raster resolution. The new review tools require the GPU viewport.

## UI3 / Monitor capture

The stereo thumbnails sample every eighth pair. The texture thumbnail uses luminance when available. Hover for dark and clipped percentages. These are sampled 128 x 80 views with 32 histogram bins. Check working distance, far limit, tracking, withheld observations and agreement alongside them. Agreement measures overlap with existing data. It cannot tell you how much of the object remains unseen. Missing preview updates under load do not imply missing recorded pairs.

## UI4 / Start, stop and resume

Use the [supervised Scan procedure](studio.md) for any physical run. Keep the vendor app closed, maintain the clear optical path and monitor shutdown. With **Prepare before Scan tap** enabled, click **Prepare scanner** and wait for **Ready**. Tap center within 30 seconds. Optional lit preview adds a separate preview step before mapping. During mapping, tap center again or press Space to stop and save. Watch for Stopping, shutdown acknowledgement and processing or a saved pause. Esc cancels the active take.

- Plus and minus step stereo exposure between 650, 2000 and 4000 raw settings. Manual commands override experimental Auto. The pending indicator distinguishes a request from acknowledgement.
- To make another take, click **Pause for another take** during mapping. Wait until lights are off and the take is saved. Click **Back to resume or finish**, return near the previous view and use **Prepare to resume**. Use **Finish and rebuild** when done. Multiple takes use standard reconstruction.
- Physical center start and manual changes were observed in E154. The new explicit pause workflow, early physical stop and experimental Auto still need supervised hardware verification. No live scan is needed to check a saved mesh.

## UI5 / Trim a copy

Click an island in **Trim**, or drag a rectangle. Rectangles select triangle centers through all layers, including hidden faces. Shift adds, Ctrl subtracts. Orbit to inspect the highlighted area before Delete or Keep only. Invert and Clear change selection. Undo and Redo also cover selections, with Ctrl+Z and Ctrl+Y outside text entry. History is bounded. Large island, section and pick operations can take a moment.

Edits belong to the loaded surface. **Export before closing or replacing it.** The source file stays intact. Standard and detail keep separate edits. Use the review toolbar's Export for trims. Older smoothing and tabletop actions use the original data.

## UI6 / Measure and section

Click visible surfaces in **Measure**. Distance uses two intersections. Diameter fits a circle through three points. Angle uses the middle point as the vertex. Plane offset uses three plane points and a fourth test point. Reset picks to start over. On two suitable parallel flats, Distance also reports step height and fit RMS using 5 mm neighborhoods. Enter a reference for the signed difference. Picks near edges and nearly collinear triples can be unreliable.

**Section** clips the display along native X, Y or Z. Move the plane and export the intersection segments as CSV in mm. The overlay samples very large sections above 60,000 segments. The CSV includes all computed segments. Section clipping never removes triangles.

## UI7 / Reopen and export

Choose an existing absolute folder in Library. Search saved projects, use the available previews and history, open a project, play its last recording or rebuild it. The default export location is beside the source. Optionally supply another output folder. The new-file export writes retained faces in millimeters to a numbered DepthLab PLY, Wavefront OBJ or binary STL. Selection alone does not remove faces. STL is unitless, so import it using millimeters.

## UI8 / Follow a reconstruction

Only one reconstruction runs at a time. While it runs, open Meshes or Library to inspect earlier results. Return to Scan for job status. The standard progress bar reports pair counts and estimates the current take. Detail estimates use stage durations from an earlier test, including the longer fusion phase. The estimates can change significantly with the scene, disk and GPU load.

Cancel is cooperative. Standard checks periodically during integration and before extraction. Saving may still finish. Detail checks between stages and can take time to stop. A completed standard PLY survives detail cancellation or failure. Check the project history, last stage and detail build log before retrying. Partial scratch files may remain. Library reports storage usage and available space. Nothing automatically purges recordings.

Full detail needs a single markerless take, synchronized color and motion, enough verified overlap, no more than 7,200 pose rows, the [D40 dependencies](d39-40.md) and several GB of workspace. Longer recordings remain usable for standard reconstruction.

## Offline regression checks

Use a disposable library with a copy of the project metadata and read-only access to the original take and sidecars. Substitute actual paths. No command below activates USB.

~~~powershell
$studio = ".\target\release\depthlab-studio.exe"
& $studio --view $meshPath --library $absoluteLibrary
& $studio --playback $takePath
& $studio --rebuild-project $projectPath
~~~

1. Inspect an asymmetric mesh. Drag diagonally, then around to Back, then use Front. The triangle count stays fixed. Verify the GPU startup log for four passing depth and orientation probes.
2. Trim a small region, undo and redo. Compare an exported copy with the source. Check a known distance, then section it. Confirm the CSV retains every computed segment.
3. Play the recording and check sensor previews and queue counters. Cancel a rebuild during standard, then another during detail. Check history and preservation of the completed standard surface. Rebuild to completion and compare both output hashes to the control. See [E155](experiments.md) for the measured results.
