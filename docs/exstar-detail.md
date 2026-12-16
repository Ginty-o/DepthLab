# E131 · PCB detail comparison

Offline, 15 December 2026. EXStar Hub 2.1.0-14 Group_1 Project_1 and E130 handheld are different acquisitions. No scanner access or vendor edits. The stored scan.proj has 1721 frames, far object mode, feature and texture alignment, markers off, scanResolutionValue 0.2, ScanPointDistance 1, optimized cloud and HasMesh false. Those fields do not establish physical point spacing or which representation was displayed. The XML lists 425130 points. A read-only interpretation of frame0/cloud.bin yields 407863 XYZ triples followed by unit normals and normalized RGB. Verified size, normal lengths, colors and recognizable PCB. Treat this as a cache snapshot. No decoding of mesh.beb or assertion of equivalence to the screenshot.

Use scripts/detail-comparison.py only for these recordings. Approximate manually located 60 mm square front crops in native mm, no scale adjustment, separate acquisition angles, no pixel registration. Compare cloud points to mesh vertices. Shared 0.125 mm render grid, nearest projected depth within 0.85 mm and normalized Gaussian shading. This display expands samples and hides small holes. Never interpret as measured surface area. Nearest neighbor uses 3D distances within crop. Small distances can simply reflect isosurface tessellation.

| Input | Samples | Median NN mm | Within 0.35 / 0.60 / 1 mm of projected sample (%) |
|---|---:|---:|---|
| EXStar cache | 7284 | .376 | 51.35 / 86.04 / 98.55 |
| E130 quality | 5118 | .645 | 46.27 / 88.88 / 93.92 |
| Adaptive .20 | 120727 | .121 | 84.85 / 87.26 / 90.03 |
| Front consensus | 41620 | .250 | 77.81 / 82.00 / 86.16 |

Adaptive .20 used 599 views and took 40.65 s for 339208 triangles over the larger volume. Additional .16 standard and .32 adaptive trials at different strides also left holes. Pitch and view count vary together. Coarse seeds gate native correspondence, then reciprocity, local support and a pitch-dependent depth band gate fusion. Test these separately next. No change to Studio defaults.

Front consensus uses 150 views, strongest per-view sample per .25 mm cell, four or more observations and majority agreement within .35 mm of median. Reject triangles spanning .45 mm of height. A single-valued front sheet cannot represent occluded sides. Synthetic 1 mm step with one corrupted view of eight and a missing strip retained the step without bridging the strip. In the central 60 mm square of the tilted sample grid, 88.91% of cells had any native depth before this filter and 79.04% had at least four views. Physical holes, viewpoint, ROI clipping and upstream stereo rejection all contribute. These figures are distinct from projected support above. No CAD or EXStar samples enter DepthLab reconstruction.

## Reproduction with fresh output names

~~~powershell
$env:PYTHONPATH='local/d16lib'
$app="target/release/depthlab-studio-d22g.exe";$t="local/preview-1797380611930";& $app --refine "$t.dlfr" local/hand22fit.csv local/ref23.ply 0.2 1024 2 15 98 -63 18 288 331
$app="target/release/depthlab-studio-d22g.exe";$t="local/preview-1797380611930";& $app --samples "$t.dlfr" local/hand22fit.csv local/tilt23.bin 8 base 56 -23 314 .04 -.14 1
python scripts/front-consensus.py local/tilt23.bin local/front23.ply 56 -23 314 .04 -.14 1
$env:PYTHONPATH='local/d16lib';python scripts/detail-comparison.py "$HOME/Documents/EXStar Hub/Group_1/Project_1/frame0/cloud.bin" local/hand22fit.ply local/ref23.ply local/front23.ply local/focus23.png
~~~
