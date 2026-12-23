# Studio Home and multi-scan projects

## Scanner connection

Select **Scanner connection** on Home before preparing a scan. Choose USB, Direct Wi-Fi or Router. A scanner chirp and green indicator accompany connection. The saved Wi-Fi profile can be used with USB still attached. Room and Object both default to Full view at 20 fps. The narrower 25 fps mode remains available. [Camera choices](e187.md) are remembered separately until you reconnect. Disconnect before changing transports or using USB calibration. See [connection instructions and warnings](e186.md).

## Interrupted scans

A project with an unclaimed continuous USB or wireless recording shows **Recovery available**. Its interrupted row offers **Recover scan**. This checks the saved data in the background and builds a standard surface. A recovered recipe references the checked section of its original recording. Rebuild and Continue use that section again. Raw playback and retirement are unavailable for partial recordings. Permanent deletion still requires the usual review and preserves recordings needed by other scans or pending continuations.

**Stereo detail** identifies the independent infrared finish. The standard mesh is available alongside it. A surface can be saved even if neither detail route passes. Check the explanation in the result and the local detail log.

## Start a project

Launch `depthlab-studio.exe`. **Projects** shows named projects, their latest status and the amount of raw storage. Use **Change folder** to select another existing library. **Earlier scans** opens older standalone scans separately. Neither choice moves files. Search filters the current list.

1. Click **New project**, enter a unique name and click **Create project**, or use **Open project**. Only its scans, edited copies and assemblies appear inside. Click the logo to return home. Active work must finish first.
2. Choose **New IR scan** for a fresh capture and follow the [scan controls](studio.md). Each scan gets a new recording and recipe. To reuse a surveyed setup, import it before the first scan.
3. Choose **Import scan**, select IR or Laser line and supply a binary STL in mm or supported DepthLab triangle PLY. Use Browse, drop or paste a path. For an existing surface use **View mesh**, then **Export** and **Copy source path**. Import writes a new copy. The source label is operator-supplied. Studio captures IR directly. Laser-line passes require an existing mesh.
4. Choose **Align surfaces** for independently processed layers. Only saved surfaces are needed.

Keep the folder with its `.dlspace` file together on a local filesystem that supports hard links. Older files need no migration.

## Fixed marker setup

Use **Marker setup** inside a project. Supply a UTF-8 CSV file with header `id,x_mm,y_mm,z_mm` followed by one row per measured marker center. For example, `A1,42.1,-8.5,0` describes one center. Use at least five distinct centers at least 6 mm apart. There is no fixed row limit. Large surveys cost more memory and matching time. Each coordinate must be finite and within 10,000 mm of zero. Use unique short IDs made of ASCII letters, numbers, dashes, underscores or dots. Avoid regular grids, symmetry and near-collinear arrangements.

Review the coordinates and choose **Save marker setup**. The saved project copy is `markers.csv`. **Fixed markers** now defaults on for new scans. Use the same survey in another project by importing that file. Start a new project if you move the markers. Historical scans carry their own coordinate snapshot. Importing a setup cannot place old scans retroactively.

These stickers look identical to the cameras. Their IDs are labels for the survey. A single dot cannot determine a unique camera orientation or correspondence. Keep at least five recognizably arranged centers visible. Studio estimates each pose against the fixed coordinates and skips integration when the match fails. Return to a recognizable subset to continue. **Marker assist** uses unsurveyed dots and does not establish an absolute origin.

## Scanner and calibration

- **Scanner connection** opens a separate USB check. **Connect via USB** verifies link speed, other clients, channel, idle state and health. The values are a snapshot. It releases the handle. Opening Home does not poll the scanner. Existing capture checks run again at preparation. The wireless SDK is separate from Studio capture.
- **Calibration** opens setup for the [existing guide](guided-calibration.md). Close other Studio and vendor windows. Use the matching factory board and keep the path clear. Check readiness before launching. Ambient is the default. White fill is explicit and follows [steady white](steady-white.md). The existing script checks USB, starts a fresh session and runs the guide until stopped, complete or faulted. Watch for shutdown, then close the guide to return. A candidate is local only. The scanner calibration is unchanged.
- The guide uses the repository's release CLI, release guide binary, scripts and local factory profile. Build with `cargo build --release --workspace --locked`. The separate [calibration UX notes](calibration-ux.md) explain all 15 views and the 40 measured marks in each camera.

## Export markers

Choose **Marker setup → Export markers** for the saved project survey. Use **Actions → Export markers** on a recorded scan for its original fixed layout or the centers estimated during Marker assist. Inspect the source and coordinates, choose a folder and click **Export CSV**. Studio creates a new time-stamped file using the same header and units as import. It never replaces the setup. Markerless captures contain no sticker table.

Estimated positions are in the original scan frame. The generated IDs are local to that map. Verify them before importing the CSV as a fixed reference. Survey validation still applies. A repeated grid can look identical in two parts of a scene, so use different spacings and avoid straight lines. The matcher can withhold a pose for inadequate support, ambiguous patterns or too many candidate matches.

## Continue or remove a scan

**Continue scan** is available on recorded project rows and in the viewer when the original recordings are available. See [continuing a scan](studio.md#continue-a-scan). For an imported surface, an edited copy or a mesh with retired recording, start a new scan and use Align surfaces.

**Actions → Delete scan** opens a storage review. Check the project, scan name, file count, estimated space and any shared recordings. **Permanently delete** removes the scan immediately and bypasses the Recycle Bin. Cancel leaves the files untouched.

- Studio removes the selected scan, its mesh versions, thumbnails, tracking data, processing caches and every original recording used only by that scan. A continuation or rebuild keeps any recording it still needs. The last scan using a recording releases it.
- Independent edits, aligned copies, exported files and project markers stay in place. For imported surfaces only the project copy and its associated files are removed. Studio can check references only inside the project.
- **Deleted scans** contains entries hidden by older versions. These still count as owners of their recordings. Choose **Restore**, **Delete permanently** on one row or **Empty deleted scans** for this project. Check the names and confirm the group to remove it. The estimate counts each shared file once.
- If a file is locked, close programs using the scan and review it again. Keep other Studio instances closed during deletion. If deletion is interrupted, inspect the remaining files before retrying. The estimate uses file lengths. Actual free space can vary with compression, hard links or open handles.

To keep the finished scan and remove only an eligible original recording, use [Review storage](#reclaim-storage-deliberately).

## Align surfaces without old recordings

Choose the fixed reference and a second scan. For a small detail scan, use the broader scene as reference. Choose one version of each scan. Mark three or more common points in the same order on each side. Spread them over the scene and include depth variation. Drag to orbit, right drag to pan and use the wheel to zoom. Undo pick affects the active side.

The landmark solve allows rotation and translation only. Optional refinement uses trimmed closest-point iterations on sampled vertices. A two-color preview shows the fixed surface in blue and newly placed triangles in orange. Inspect the sides and distinctive features. Symmetry or a flat background can produce misleadingly small errors. Worked example E156 had a second orientation that aligned a portion of the backing while reversing the target. The 2 mm window measures local overlap. It is not an accuracy tolerance.

**Save aligned copy** writes an Assembly PLY, a transform and landmark report, and a preview if rendering succeeds. Use the assembly as the next reference or start from individual layers to revise an earlier fit. Overlapping triangles remain separate. The assembly does not weld seams, fill holes, recover discarded frames or improve sensor resolution. The assembly limit depends on free memory. It can rise from 4 million vertices and 8 million triangles to 8 million vertices and 16 million triangles. Trim and export copies or choose a smaller reference if necessary.

## Reclaim storage deliberately

**Actions** then **Review storage** on an eligible single-take scan reviews its DLFR and all local recipes that reference it. The review lists retained files and raw bytes. Closing it without confirming changes nothing. Back up a take if you may need new calibration, tracking, fusion or detail processing. A scan stored elsewhere or a script outside the folder cannot be checked.

- The original raw file must be a regular Studio capture in this folder with a valid recording header. Studio rejects unreadable recipes, multi-take dependencies, incomplete stages and failed or cancelled jobs. A pre-history capture needs its original recipe, idle timing evidence, poses, preview and readable standard mesh. Detail folders need a final stage and readable scene.
- Every dependent standard and detail surface is parsed and checked for usable faces. Successful parsing does not guarantee a correct or complete reconstruction. Inspect it first.
- Type `REMOVE` and click **Permanently remove recording** only when ready. The review repeats and checks file sizes and write times. There is no automatic removal or recycle bin. Studio removes one raw file and leaves a retirement note, meshes, recipes, reports and detail scratch files.
- **Mesh only** means saved surfaces remain available for viewing, measurement, export and future alignment. Raw replay, re-tracking and rebuilding that take are unavailable unless the original recording is restored. Imported meshes also start in this state.
- This reduces long-term storage. Acquisition and reconstruction still need sufficient temporary disk space. The feature does not compress a live stream or prune detail work files.
