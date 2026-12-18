# E159 / GPU detail reconstruction

See [E159](e159.md) for measured comparisons, experimental switches and regression checks.

## Reviewing a scan

Open the selected scan in Studio. **Standard** uses the accepted poses from the recording. **Full detail** means that the detail job used the whole tracked interval. It still samples tracked stereo frames and rejects uncertain surfaces. **Partial detail** shows the tracked count and range used. Switch to Standard to see coverage from other intervals. The displayed pitch is the fine voxel spacing. It cannot certify physical accuracy.

If detail stops, read the explanation before retrying. An overlap warning can arise from tracking gaps, glare, low texture or views with too few stable image features. Inspect the standard mesh before deciding whether another pass is needed. A longer run alone may add disconnected views. Capture and the first reconstruction remain independent of the optional finish.

## What runs where

* Single markerless Rapid standard replay overlaps pose estimation, detailed GPU stereo and ordered TSDF integration. Two bounded channels each hold two items. Backpressure slows playback. Staged, hybrid, fixed and multi-take paths stay separate.
* The detail reader consumes the recording once. It gathers tracked color views and motion, and sends every twelfth valid stereo pair through a four-item queue for native rectification. Frame IDs, sensor ticks, pose and baseline travel with the two images. An untracked exposure has no usable pose for registration.
* Rust dispatches five WGSL compute passes through wgpu on a high-performance hardware adapter. Build two log-intensity scales, search in both directions by normalized patch correlation at 768 x 632, estimate a local disparity mode and refit, refine with native 1536 x 1264 patches, then test reciprocal disparity, support, exposure and depth consistency. The shader returns zero for invalid pixels. Both maps are reused across registration and fusion. The former OpenCV SGBM matcher remains an offline comparison.
* The overall detail job still needs [the local Python environment](d39-40.md). OpenCV extracts SIFT features. Rust lifts infrared landmarks, normalizes descriptors and drives bidirectional GPU correspondence. Color and infrared linking overlap. Python coordinates the work, verifies links, runs final inertial refinement and packages the depth volume. Rust solves the initial pose graphs with a reference SciPy fallback. Up to twelve CPU workers run feature tasks, bounded by half the logical CPUs. OpenCV and BLAS inner parallelism is limited. Surface integration and extraction run in Rust. GPU utilization will vary as these stages change.
* This implementation expects the current calibrated rectified camera model and its native and half-size focal lengths. On GPU or Python failure the verified standard mesh remains available. Consult the scan's private build.log. The matcher requires hardware compute and has no automatic CPU fallback.

## Coverage and limits

Only a single Rapid recording with at most 7,200 pose rows is eligible. Split at gaps greater than 160 frame IDs (four seconds at 40 Hz) before fitting. Use the largest contiguous group only if it covers at least 60% of the tracked pairs and contains at least 72. The 60% threshold is an initial product policy. Never join unobserved spans just to reach the threshold. Require the existing 68% color training support after withholding test links. Preserve the infrared, inertial and held-out trajectory checks. Partial recovery keeps a separate window.csv with excluded rows marked control. The original recording and pose file are read-only.

Automatic detail tries 0.38 mm, then 0.48 and 0.60 mm for surface capacity errors only. Reuse the verified depth volume. Never retry a failed measurement check at a different pitch. The viewer allows up to eight million vertices and sixteen million faces after checking available memory for meshes beyond the old limits. A numeric CLI pitch remains exact. The job discards matched.bin and any job-owned capture.tmp at worker exit. The rays, volume and other private diagnostics can occupy several GB.

## Offline commands

Run from the project root with a release build. Supply new output paths. The first two commands reproduce the standard build and automatic finish. The next two run the integrated stream or the original two-step reference respectively in separate empty output locations. The last three commands work without Python. Create the parent directories first.

~~~powershell
$studio = 'target/release/depthlab-studio.exe'
& $studio --mesh $recipe $newPly
& $studio --finish-detail $recording $poses $newDetailDir auto
& $studio --detail-stream $recording $poses $colorDir $newCompactRays $newMaps
& $studio --detail-inputs $recording $poses $otherColorDir $newFullRays
& $studio --stereo-depth $newFullRays $newMatchedFile
~~~

DLMATCH1 is little-endian. The header contains eight magic bytes, u32 pair count and f32 baseline. Each record contains u32 frame ID and tick followed by the two row-major f32 depth maps in millimeters, small first. The reader checks length, baseline, IDs and ticks against DLRAYS01 or DLPYRA01. The compact DLPYRA01 format contains only the half-scale rectified left luminance plane after the same 56 bytes of per-pair metadata. Plane sweep and --stereo-depth require both original images from DLRAYS01. Existing DLVOL040 consumers are unchanged.

For the hardware-compute fixture run `cargo test --release --locked -p depthlab-stereo dense:: -- --ignored --nocapture`. This needs a GPU only. For the Python checks set PYTHONPATH to the local dependency directories and scripts, then run `python -m unittest test158 test39 test38 test3611 test151 test159`. See [E158 results](experiments.md) for comparisons and limits.
