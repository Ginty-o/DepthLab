# Studio Home and multi-scan projects

## Start a project

Launch `depthlab-studio.exe` normally. Click the DepthLab logo or wordmark to return to Home. The active capture keeps its controls visible until it can release the scanner. During reconstruction you can browse and inspect saved results. Click the job status to return to Scan.

**Projects** lists legacy recipes and new project folders in the selected library, most recently updated first. Search filters the list. Each row shows its status, available thumbnail and raw size. A named project's status follows the latest layer. Open it to see each scan. Raw sizes on separate recipe rows may refer to the same recording. Avoid adding those numbers. The Library tab has a per-folder total.

1. Select **New project**, enter a unique name and choose **Create project**. To change the storage root first, use **Library** and switch to an existing absolute folder.
2. Choose **New IR scan** for an independent acquisition. Review the [scan controls](studio.md) before preparing. This starts a new take in a new recipe in the same folder. Existing project surfaces stay available.
3. Alternatively choose **Import scan**, select IR or Laser line, and drop a binary STL in mm or a supported DepthLab triangle PLY. A typed or pasted full path also works. Studio writes a new mesh copy. For a previous project use **View mesh**, **Copy path**, then import that mesh into the named project.
4. Choose **Align surfaces** for independently processed scans. This procedure needs saved meshes only. A pause and resume inside a single raw acquisition still uses the separate multi-take reconstruction path.

The project folder has an empty `.dlspace` marker. Keep all of its contents together. No migration of existing files is required. Imported geometry is labeled by the operator. A label does not validate the scanner mode. Studio acquires IR directly. Independent laser-line acquisition, line identification and triangulation are not implemented. Use an exported surface to bring a laser pass into the same project. Import requires a supported triangle mesh and currently uses a local filesystem supporting hard links.

## Scanner and calibration

- **Scanner connection** opens a separate USB check. **Connect via USB** verifies link speed, other clients, channel, idle state and health. The values are a snapshot. It releases the handle. Opening Home does not poll the scanner. Existing capture checks run again at preparation. The wireless SDK is separate from Studio capture.
- **Calibration** opens setup for the [existing guide](guided-calibration.md). Close other Studio and vendor windows. Use the matching factory board and keep the path clear. Check readiness before launching. Ambient is the default. White fill is explicit and follows [steady white](steady-white.md). The existing script checks USB, starts a fresh session and runs the guide until stopped, complete or faulted. Watch for shutdown, then close the guide to return. A candidate is local only. The scanner calibration is unchanged.
- The guide uses the repository's release CLI, release guide binary, scripts and local factory profile. Build with `cargo build --release --workspace --locked`. The separate [calibration UX notes](calibration-ux.md) explain all 15 views and the 40 measured marks in each camera.

## Align surfaces without old recordings

Choose the fixed reference and a second scan. For a small detail scan, use the broader scene as reference. Choose one version of each scan. Mark three or more common points in the same order on each side. Spread them over the scene and include depth variation. Drag to orbit, right drag to pan and use the wheel to zoom. Undo pick affects the active side.

The landmark solve allows rotation and translation only. Optional refinement uses trimmed closest-point iterations on sampled vertices. A two-color preview shows the fixed surface in blue and newly placed triangles in orange. Inspect the sides and distinctive features. Symmetry or a flat background can produce misleadingly small errors. Worked example E156 had a second orientation that aligned a portion of the backing while reversing the target. The 2 mm window measures local overlap. It is not an accuracy tolerance.

**Save aligned copy** writes an Assembly PLY, a transform and landmark report, and a preview if rendering succeeds. Use the assembly as the next reference or start from individual layers to revise an earlier fit. Overlapping triangles remain separate. The assembly does not weld seams, fill holes, recover discarded frames or improve sensor resolution. The viewer limit per assembly is 4 million vertices and 8 million triangles. Trim and export copies or choose a smaller reference if necessary.

## Reclaim storage deliberately

**Storage** beside an eligible single-take scan reviews its DLFR and all local recipes that reference it. The review lists retained files and raw bytes. Closing it without confirming changes nothing. Back up a take if you may need new calibration, tracking, fusion or detail processing. A scan stored elsewhere or a script outside the folder cannot be checked.

- The original raw file must be a regular Studio capture in this folder with a valid recording header. Studio rejects unreadable recipes, multi-take dependencies, incomplete stages and failed or cancelled jobs. A pre-history capture needs its original recipe, idle timing evidence, poses, preview and readable standard mesh. Detail folders need a final stage and readable scene.
- Every dependent standard and detail surface is parsed and checked for usable faces. Successful parsing does not guarantee a correct or complete reconstruction. Inspect it first.
- Type `REMOVE` and click **Permanently remove recording** only when ready. The review repeats and checks file sizes and write times. There is no automatic removal or recycle bin. Studio removes one raw file and leaves a retirement note, meshes, recipes, reports and detail scratch files.
- **Mesh only** means saved surfaces remain available for viewing, measurement, export and future alignment. Raw replay, re-tracking and rebuilding that take are unavailable unless the original recording is restored. Imported meshes also start in this state.
- This reduces long-term storage. Acquisition and reconstruction still need sufficient temporary disk space. The feature does not compress a live stream or prune detail work files.
