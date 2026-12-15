# D10.6–D10.8 · Inspecting fine detail

Fine crop is an offline pass for one USB Rapid take with a verified pose table. It uses the saved FAST calibration. It cannot correct pose drift or make a partially seen object complete. All lengths are native units, nominally mm. E106 checks scale on the board. No reference can dimensions were measured.

## Studio

1. Finish a single Rapid take or use Track + mesh on the recording. Wait for the final mesh.
2. Click two opposite corners of a patch on the surface. Choose **Fine crop…**. The initial box adds 2 units on each side in X and Y and 15 on each side in Z. Review all bounds in first-view coordinates, especially if the mesh is rotated on screen.
3. Start with a 0.25 pitch. The panel estimates the volume alone. Shrink the box for 0.1 or experimental 0.05. Choose **Rebuild and save PLY**. The worker reports the number of views submitted. Return to the original mesh with **Back to full mesh**.
4. Look for detail across repeat captures. Edges along the crop boundary, holes and non-manifold geometry are expected. Keep the original mesh for coverage. The output is an inspection surface, not a closed printable solid.

## CLI

From the repo root with a fresh output stem and the same calibration used for the original rebuild, run

~~~powershell
cargo build --release --locked -p depthlab-studio
target/release/depthlab-studio.exe --fine local/take.dlfr local/take.poses.csv local/detail.ply 0.20 512 1 -30 48 -50 70 252 296
target/release/depthlab-studio.exe --detail-bench
python scripts/mesh-spacing.py local/detail.ply
~~~

Arguments after the output are pitch, volume MiB, every Nth accepted view, then min/max for X, Y and Z. The sample bounds are for E105 only. The recording and CSV may have different stems after offline tracking. Pair IDs, ticks, row count and single-take membership must agree. Only ok poses with finite translations and near-unit quaternions are integrated. Transport verification precedes export. No automatic calibration fingerprint check. Use a new stem for each PLY, PNG and .fine.txt set. The spacing script needs NumPy.

## Method and limits

- D10.6 rectifies the original mono data onto 1536 × 1264 grids. An existing detailed coarse solve seeds nearby matches for both directions. Each supported pixel searches eleven disparities, using 7 × 7 samples with a wider stride on weak texture or 15 × 3 on strong horizontal contrast. The normalized correlation peak must be isolated and interior. Blend quadratic and triangular peak estimates by curvature. This support is directional. A coarse miss can still leave a hole. The sampled depth noise proxy estimates local peak sharpness and ignores motion and systematic error.
- D10.7 projects each voxel into the current rectified view and checks reverse disparity and local support before accumulating a weighted distance within three voxels for pitch at least 0.1. Below that pitch, use a 0.30 observation band on either side and clip each contribution to three voxels. Weights depend on confidence and the noise proxy. At least three submitted views and accumulated weight two are required. For pitch below 0.1, require the larger of 2.5% of all frames and 45% of the frame count capped at 3.5 weight units, clamped to 2–12. Dimensions use floor(span / pitch) + 1, maximum 4096. Storage uses eight bytes per voxel in Z slabs targeting 64 MiB, at least one XY plane per slab. The budget excludes staging, maps, stereo and extraction. CPU extraction caps sparse storage at 60,000 blocks and uses existing surface nets. No hole filling or smoothing. Pose error, weak matches and thin support become more visible as pitch decreases.
- D10.8 runs eight views per synthetic trial, f = 1320 pixels, baseline 96, reference Z = 264, pitch 0.1. Simulated random texture changes every frame. The right eye uses a linear shift per row. Trial two applies horizontal blur and known axial translation from −0.63 to +0.63. The reported stripe widths are nominal at reference depth. These horizontal bands do not simulate all orientations, real optics, pose estimation or specular reflection. The blank strip must stay empty. Run both explicit GPU tests with cargo test --release -p depthlab-stereo --locked -- --ignored --nocapture.

## Next physical comparison

Use a matte reference with independently measured broad step heights and groove widths. Record the actual dimensions and uncertainty separately. Capture two independent takes of the same object, then rotate the target 90 degrees for an orientation check. Keep the target supported at a similar distance and include a flat region for noise. Compare the same regions at 0.5, 0.25 and 0.1 pitch with frozen poses per take. Report step medians, signed groove contrast, missing area, plane residuals and disagreement between takes. Preserve missing data. A printed ink pattern alone cannot validate relief. No new capture is required to run the saved benchmarks.

## E108 - Experimental 50 µm grid

Use a small, repeatedly observed region. The 28 × 20 × 14 crop from E105 uses about 483 MiB for the volume at 0.05. Example arguments after the output path are 0.05 512 1 -4 24 -46 -26 257 271. Run --detail-bench for the 0.05 staircase in addition to E107. Each broad tread spans 64 rows. The regression checks the median rise between successive treads to within 0.015. It does not establish lateral resolution. See the [manufacturer specifications](https://www.einstar.com/pages/einstar-2-specs) for Laser HD and IR Rapid. Only IR Rapid recordings are accepted here.
