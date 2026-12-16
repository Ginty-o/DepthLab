# E142 · Recovering measured detail from active stereo

16 December 2026. Research and read-only replay. Keep acquisition, optics, FAST, Studio and storage unchanged. Prioritize a general reconstruction method over fitting the example board.

## What the comparison establishes

The [EXStar export](d28.md) is a different IR scan with 1,721 frames, displayed 0.20 mm resolution and 4.68 million points. The exported mesh has 6.16 million triangles after smoothing, filtering and small-hole filling. Its internal matcher, projector model, exposure schedule and pose optimization are unknown. It shows better detail and coverage on this object. Its dimensional error is unknown.

[D31](d31.md) supported 92.55% of the projected patch vs 97.79% for that export. [D30](d30.md) could reach 97.62% using inferred transitions for display. That distinction matters when comparing coverage. The best offline estimator still uses a special front patch and only 38 of 240 subsampled D29 stereo pairs in the refined depth comparison. Probe why poses or views fail before adding more frames. The live volume is coarser again.

Depth precision and lateral resolution need separate tests. With the D31 nominal rectification, depth Z in mm, focal length f = 1320 pixels and baseline B = 96.716 mm, the first-order disparity error budget for 0.05 mm is f B × 0.05 / Z². That gives 0.177 px at 190 mm, 0.071 px at 300 mm and 0.040 px at 400 mm, assuming no calibration or pose error. The D30 apparent transition width was about 0.30 mm. The synthetic 3 mm wide step retained 0.0497 mm of its nominal 0.05 mm height. A ridge only 0.2 mm wide retained about 0.21 mm of its 1 mm height. Making the D31 raster finer worsened split agreement on the common 36 mm test tile. Use the existing 0.10 mm raster as a control.

## What the saved data reveal

Run from the repository root after [D31](d31.md) with local private inputs. The optional page is self-contained. Give it a fresh output name.

~~~powershell
$env:PYTHONPATH='local/d30lib;local/d16lib;scripts'
python -W error scripts/exposure142.py --report local/Exposure142.html
python -W error scripts/pattern142.py
~~~

### Exposure and coverage

On the full 72 mm square, two time splits (26 and 12 registered D29 pairs) both supplied front heights at 293,414 of 518,400 sites. Absolute disagreement at those sites had median 0.0561 mm, p90 0.7564 mm and 11.19% above 0.5 mm. This is the split estimator before multi-source fusion. Common coverage, ROI and methods differ from the D31 final mesh and tile test.

Project the first split's depths into its own stereo pairs. Require nonzero, in-bounds samples in both eyes on at least half its pairs. Flag a site when either eye reads at least 248 in at least a quarter of usable pairs, or either eye reads at most 12 in at least a quarter. These are diagnostic thresholds on bilinear rectified 8-bit samples. They can miss dark, blurred or saturated regions. A flag does not distinguish exposure from reflectance, shadows, occlusion or bad projection.

| First split condition | Other depth missing | Median absolute difference where both present | Difference over 0.5 mm where both present |
| --- | ---: | ---: | ---: |
| Frequent near clipping | 33.44% | 0.0952 mm | 17.07% |
| Frequent dim signal | 21.00% | 0.1502 mm | 29.87% |
| Either flag | 31.40% | 0.1006 mm | 19.49% |
| Neither flag | 16.67% | 0.0531 mm | 10.32% |

Reversing the split gives 0.0996 vs 0.0531 mm and 19.40% vs 10.31%. Only 16.55–16.86% of disagreements above 0.5 mm belong to the flagged group. Positions where both estimates fail are absent.

To examine those holes, project a local height from the separate rigidly aligned vendor crop into all 38 pairs. Require at least three vertices in 7 × 7 cells spanning at most 0.30 mm in height and at least one vertex in the central 5 × 5. Use the count-weighted local mean of per-cell midranges. Both splits missed 36.12% of 54,100 flagged locations vs 17.73% of 346,029 others. Moving the proxy ±0.25 mm in local depth gave 36.08–36.17% vs 17.71–17.75%. Approximate registration, vendor interpolation and visibility remain confounders. No reference data enters reconstruction.

### Edges and false relief

Labeling edges from DepthLab itself is circular. A wrong match creates a jump. Inferred high-span neighborhoods account for 89–92% of the largest disagreements, but the independent tests below show a much smaller effect. For a height span over 0.30 mm in 7 × 7 cells, the frequency of differences over 0.5 mm was 17.55% vs 9.18% elsewhere using EXStar labels and 10.57% vs 8.12% using nominal STEP labels. The risk ratios remain 1.98 and 1.39 with 13 × 13 neighborhoods. STEP uses the E135 approximate mapping on the substrate with full design support. Vendor labels require three local vertices. Both are external indicators of shape, with distinct regions of overlap.

In higher-span vendor regions the rate was 30.93% for flagged sites vs 15.98% for others. In lower-span vendor regions it was 15.90% vs 8.54%. Treat missing exposure information and wrong surface selection as separate problems. Splits share pose refinement, selection and camera calibration. Sites are spatially correlated. None of these rates measure physical accuracy.

### Does the projected signal repeat?

Two [E130 stationary takes](d22-11.md), both mono cameras, central 512 × 448 pixels. Select 32 × 32 patches with little ambient texture, sufficient lit detail and no near clipping at frame 40. Subtract disjoint ambient means and a 9 × 9 spatial average. Compare patches starting at frames 60 and 148 (2.2 s apart). Across four camera/take combinations, median normalized correlation was 0.943–0.948 for singles, 0.984–0.986 for four-frame means and 0.992–0.993 for eight. A horizontal 11-pixel shift gave correlations near zero. Pre-light controls gave 0.134–0.197.

This supports testing stationary bursts. Surface texture, fixed sensor response and white illumination may contribute. It does not establish persistent dot IDs across depths, a calibrated projector, or a measured gain in depth accuracy.

## Recommended experiments in order

1. **Reconstruct arbitrary surfaces from the best observations.** Preserve the live tracker and preview. After scanning, solve the trajectory against overlapping keyframes and independently checked loop closures, then re-integrate corrected observations. [BundleFusion](https://graphics.stanford.edu/projects/bundlefusion/) demonstrates the pose revision idea. Use local patches oriented to measured surfaces and multiple candidate depths at discontinuities. Adapt [pixelwise view selection](https://demuc.de/papers/schoenberger2016mvs.pdf) using angle, sampling scale, left/right visibility, saturation, motion blur and depth consistency. Compare pattern intensities only within simultaneous pairs. Across poses compare geometry. Test soft visibility against the failed D28 hard rejection baseline. Keep thin sides separate and preserve holes when support is missing.
2. **Measure and reduce systematic bias.** Plot residuals against fractional disparity, range, image position, angle and signal level. [RealSense subpixel linearity work](https://dev.realsenseai.com/docs/white-paper-subpixel-linearity-improvement-for-intel-realsense-depth-cameras/) shows that periodic bias can occur in other stereo systems. Learn a correction only if the effect repeats on independent distances and targets. Never estimate scale from the evaluation part. Repeat synthetic tests with independent motion, blur, occlusion, flat print, weak pattern and glossy patches. Compare broad steps, thin ridges and false relief separately.
3. **Combine exposures in geometry space.** [RealSense HDR depth](https://dev.realsenseai.com/docs/high-dynamic-range-with-stereoscopic-depth-cameras) offers a working precedent and cautions about motion. Compare matched stationary bursts at raw mono settings 650 and 2000, gain and illumination fixed, with equal total pairs for short, long and mixed controls. [Rapid](rapid.md) verified those fixed settings separately. [Camera tests](camera.md) show timing can change. Log the first effective pair per setting and discard ambiguous transitions. Use short observations for glare, longer for darker regions and estimate pattern contrast in both eyes. During motion transform each pair from its own pose. Only try automatic sequencing after verifying timing and tracking. White fill targets the texture path. Test IR pattern power separately only if its supported control is verified. No laser or emitter power changes here.
4. **Use the projector as an additional geometric reference if possible.** [Neural Fields for Structured Lighting](https://openaccess.thecvf.com/content/ICCV2023/html/Shandilya_Neural_Fields_for_Structured_Lighting_ICCV_2023_paper.html) models raw camera observations with a calibrated projector and dot pattern. Test pattern identity on matte planes at multiple known distances, angles and restarts. Estimate projector rays and predict dot locations on withheld planes. If identities fail, retain ordinary active stereo. If they pass, test camera–projector residuals on stereo-ambiguous sites and reject disagreements. A projector ray can disambiguate a match. It cannot measure a surface hidden from every sensor.
5. **Train a small sensor-specific confidence model.** [ActiveStereoNet](https://arxiv.org/abs/1807.06009) addresses occlusion, local contrast and subpixel matching. [ActiveZero](https://openaccess.thecvf.com/content/CVPR2022/html/Liu_ActiveZero_Mixed_Domain_Learning_for_Active_Stereovision_With_Zero_Annotation_CVPR_2022_paper.html) combines simulated labels and real self-supervision. Start with a predictor of match validity and uncertainty using the full local disparity cost curve, competing peaks, left/right residuals, local contrast, angle and independent views. Train on randomized shapes and exposures, real static repeats and held-out geometry checks. Test by unseen object, material and capture session. Compare with analytic confidence and [FoundationStereo](https://arxiv.org/abs/2501.09898) as a challenger. Do not train to imitate the vendor export. Accept a predicted correction only if independent image evidence and physical measurements improve.
6. **Compare point-cloud processing downstream.** Test [PointCleanNet](https://arxiv.org/abs/1901.01060) for outlier detection, [RoutedFusion](https://openaccess.thecvf.com/content_CVPR_2020/html/Weder_RoutedFusion_Learning_Real-Time_Depth_Map_Fusion_CVPR_2020_paper.html) for edge-preserving depth integration and [Neural Kernel Surface Reconstruction](https://openaccess.thecvf.com/content/CVPR2023/html/Huang_Neural_Kernel_Surface_Reconstruction_CVPR_2023_paper.html) for a surface from a sparse noisy cloud. Score point displacement, ridge width, edge shift and geometry invented over gaps. Keep estimates with weak observational support in a distinct display layer. Never use printed texture alone as a height cue.

## What counts as twice the accuracy

Proposed primary metric is mean absolute error in mm on prespecified independently measured dimensions, averaged within objects then equally across objects. Require DepthLab at or below 0.50 × EXStar overall and separately for the poor-exposure group. Use paired object-level uncertainty intervals, report absolute errors and reference uncertainty, and call the result unresolved if the difference is below measurement capability. Treat 0.05 mm as a separate absolute target. Keep at least equal feature coverage and detail recall, no worse p95 dimensional error, and report every missing feature. Compare tracking losses and unsupported fill separately.

Use the same unit, IR mode, approximate path, distance range and capture time. Alternate order, repeat independently, log vendor processing, compare native measurement output and finished meshes separately. Use fixed evaluation dimensions, rigid alignment without fitted scale, and unseen parts with steps, holes, thin walls, curves, black and light patches and printed flat faces. Start with at least three paired repeats per condition to estimate variance. Increase object count before claiming generalization. The existing [paired step tool](../scripts/paired-steps.py) is a starting check on isolated step lands. Establish actual reference tolerance with measured artifacts before evaluating a 50 µm claim. A matching CAD design, display resolution or smooth surface cannot certify as-built dimensions.
