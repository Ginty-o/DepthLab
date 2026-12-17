# E149 · D36.11 · SD adapter and independent EXStar export

16 December 2026. A small dark plastic object exposes edge loss on a bright backing. The owner measured 23.90 × 31.84 × 2.00 mm by calipers before capture. The dimensions were known to the analyst. No reference length, vendor points or CAD enter stereo, camera scale, pose or fusion. The evaluation window was chosen after seeing the scans. This is a development comparison with one adapter, two different trajectories and unknown contact, thickness variation and caliper uncertainty. It cannot establish absolute accuracy.

## Results

The most useful artifacts are local/final3611.png, local/adapter3611.png and local/fixed3611/wide.ply. The DepthLab PLYs contain the measured 48 mm patch. The EXStar export contains the full scene. Both use mm. Independent local charts use a rigid transform only. All coverage below comes from triangle intersections, including the vendor's own post-processing.

| Surface | Center coverage | Outer band | Whole box | Face above backing | Center split agreement within 0.05 |
|---|---:|---:|---:|---:|---:|
| EXStar recommended open mesh | 72.66% | 23.04% | 53.28% | 2.111 | unavailable |
| DepthLab wide | 99.94% | 55.56% | 82.60% | 2.139 | 56.63% |
| Smaller support near contrast edges | 99.95% | 52.14% | 81.28% | 2.139 | 50.03% |
| Separate light and dark support | 99.99% | 57.93% | 83.56% | 2.138 | 54.78% |
| Wide plus strictly repeated additions | 99.94% | 55.75% | 82.68% | 2.139 | additions selected on repeats |

- Sample the nearest actual triangle every 0.10 mm with a barycentric depth buffer. The 26 × 18 center occupies 46,800 sites. The 3 mm outer band extends to a 32 × 24 evaluation rectangle. This includes the clipped corner and notches. Count sites within 0.50 mm of each fitted face relative to its backing. This loose inclusion threshold tests coverage only. The grid pitch does not establish resolving power. Translating the center window up to 1 mm per axis in nine combinations gave 68.50–75.55% Hub and 98.39–99.95% wide.
- Fit the face and backing independently using sampled triples followed by robust regression. Use the separation at the ROI origin projected onto the backing normal. The raw EXStar points gave 2.118 mm. Its mesh was closer to the caliper figure than our mesh. Both read high. Neither sees the hidden underside. Possible explanations include incomplete contact, label relief, bright/dark stereo bias and different sites touched by the calipers. A universal correction would be unjustified.
- Over 33,976 common central sites, wide minus Hub had a median signed difference of +0.011 mm. Median and p90 absolute differences were 0.062 and 0.173 mm. Only 42.35% agreed within 0.05 mm. The apparent precision of the median does not apply pointwise. The registration uses the observed backing opening in this specific export, with an approximate in-plane origin. These are differences between two estimates, without a traceable reference surface.
- In central strips no mesh yielded a continuous half-height crossing at both ends in either axis, requiring exactly one transition on each side without interpolating through a missing triangle. Thus no defensible outside dimension from the mesh. The separate 0.5 mm strip diagnostic allows interpolation across up to 1 mm between observed points. On the wide pre-mesh grid its estimates were 30.309 × 22.995 mm on 21 and 50 valid strips. This diagnostic can understate the size and changes with missing sites. Do not quote it as a caliper result.
- The strict extension left every original wide vertex unchanged. It requires split observations from alternating time blocks to agree within 0.05 mm with each other and their pooled value, with no contradiction from either wide block. Only 29 missing grid cells qualified, yielding 19 more vertices and 32 additional triangles. A preliminary looser gate admitted 98 cells, of which just 41 repeated within 0.05 mm. Prefer wide as the baseline. Keep the other outputs experimental.

## Capture record

SuperSpeed USB, EXStar and vendor services absent for DepthLab acquisition. Attended IR only, using the existing guarded [D33 probes](d33-physical.md). Built-in cooling and monitoring remained active. Fan target 102, actual raw 255 unresolved, no reported blockage. Maximum observed CPU field 37 on stationary runs and 38 moving. All seven returned to ambient with IR off acknowledged, cameras stopped and idle=true quiet=true. The operator later used EXStar independently. No laser test, white pulse, calibration write or change to device firmware, Studio or live defaults.

| Tag | Pairs | IR start / off ack ms | Face Z | Step | Image short × long |
|---|---:|---:|---:|---:|---:|
| sd36a | 60 | 850 / 1257 | 176.84 | unavailable | 23.871 × 31.825 |
| sd36b | 59 | 850 / 1262 | 176.84 | unavailable | 23.870 × 31.828 |
| sd36c | 60 | 850 / 1257 | 268.84 | 2.150 | 23.899 × 31.835 |
| sd36d | 60 | 851 / 1260 | 252.88 | 2.137 | 24.072 × 31.743 |
| sd36e | 59 | 850 / 1258 | 251.91 | 2.112 | 23.802 × 31.724 |
| sd36f | 59 | 850 / 1260 | 324.97 | 2.129 | 23.789 × 31.767 |
| sd36m | 239 | 850 / 4857 | median 325.32 | median 2.126 | see below |

Stationary runs each had seven illuminated pairs at mono request 2000, gain 400. A/B show the initial setup with a distant background. C has a white support with an adjacent PCB. D isolates the adapter. E is rotated a quarter turn and F is farther back. Depth uses the difference between the illuminated and pre-pulse stereo means. Image estimates are per-axis medians over ambient stereo and the texture camera projected onto the stereo face plane. Approximate pixel corners initialize the ROI. Fitting multiple gradients helps distinguish the lower shadow from the body, but cannot resolve every side. On F the strongest transition measured 25.796 mm across the short side. The second pass returned 25.817, 23.789 and 23.771 across the three cameras. E failed outright on that side using the strongest gradient. C's close result hides 0.82 mm of disagreement in the stereo width readings. The discrepancies vary with pose. The measurements are exploratory.

The four-second handheld circle used the guarded 40 Hz sequence. Of 159 illuminated pairs, 123 survived transition exclusions. All eight stereo intensity responses occurred two pairs after the scheduled changes. Each retained pair gave two robust planes. Step p10/median/p90 was 2.077/2.126/2.166. A square-side silhouette model corrects the apparent outline only for an eye that sees the outside of that wall. With inter-eye disagreement below 0.15 mm, median corrected long and short estimates were 31.816 (24 pairs) and 23.830 (84). Only 16 passed on both axes simultaneously, giving 31.757 × 23.791. Without the side model, separate medians were 32.094 and 23.887. The model also worsened several stationary estimates. These are image-derived estimates and depend on visibility assumptions.

## Matched comparison and bounds

Automatic dark rectangle detection uses coarse pixel size, orientation and disparity ranges for this setup. 78 of 123 views passed registration. 24 lacked a contour, 14 had inconsistent orientation and 7 inconsistent centers. Per-frame charting removes rigid pose from the estimated face and outline. It cannot measure long trajectory drift or tracking uptime. Compare all three costs on the same 78 frames with wide poses fixed. Split into 37 and 41 views by alternating 16-pair blocks. The blocks share optics, reference object, algorithm and exposure schedule. Center repeatability scores count missing cells as failures on the 0.20 mm grid. The wide median/p90 absolute split differences were 0.043/0.112 mm. Separate light/dark support uses Otsu thresholding on blurred IR in each eye, normalizes texture per class and restricts each cost window to the center's class. Printed text can also trigger this classification. Smaller windows and splitting each lost repeatability.

The surviving views include 15, 50 and 13 at mono requests 650, 2000 and 4000. Wide meshes by request gave center coverage 97.83%, 99.87% and 90.15%, with heights 2.144, 2.136 and 2.124 mm. View counts, poses and voting thresholds differ. No causal exposure claim or live change. The software never sends commands in replay.

EXStar Hub 2.1.0-14 showed IR Scan, Small objects, Features, 0.20 mm, no texture, range 160–300 mm, plane detection enabled and one observed Tracking Lost warning. 3,244 reported frames. Exported the whole ASC before meshing. Chose Unwatertight, recommended settings, high filter, standard smoothing, floating parts 1, simplification 40, 20M triangle limit, fill small hole perimeter 10 and remove spikes. Accepted the generated preview in post-processing and saved a new local PLY. No further editing. The vendor scan sampled the whole scene. DepthLab specifically followed the adapter with an exposure bracket. This comparison does not demonstrate a general advantage over Hub.

| Local file | Contents | SHA-256 |
|---|---|---|
| D3611_adapter_scan_Project_1.asc | 3,944,045 finite XYZ records with normals | 58D9419E34553031F198CD040CD079AD36967C98B98873F738B0A4008C42AB05 |
| D3611_adapter_mesh.ply | 2,604,109 finite vertices, 5,167,686 indexed triangles | 4AF4AEEB375A20679B23FB3DE55D117D50079E2E22F37D4088BB84373C3C5C6A |

## Offline replay

Keep the private raw folders and sibling .txt logs for sd36a through sd36f and sd36m, FAST, local/rig34.npz, D30/D16 Python libraries and both exports. Use a new output root. No attached scanner required. Use the fixed folder for paired comparisons. Results in the separate step folder use each frame's own measured pose and a slightly different inner mask.

~~~powershell
$env:PYTHONPATH='local/d30lib;local/d16lib;scripts'
$env:OPENBLAS_NUM_THREADS=1
$d='local/replay3611'
New-Item -ItemType Directory -Path $d -ErrorAction Stop
python -W error scripts/test3611.py
python -W error scripts/test36.py
python -W error scripts/reference3611.py $d/still
python -W error scripts/sweep3611.py sd36m $d/wide
python -W error scripts/sweep3611.py sd36m $d/small adaptive
python -W error scripts/sweep3611.py sd36m $d/split split
python -W error scripts/step3611.py $d/still $d/wide $d/step
python -W error scripts/step3611.py $d/still $d/split $d/variant
python -W error scripts/view3611.py $d/still/sd36f.npz $d/step/measured.npz $d/variant/measured.npz $d/adapter.png
python -W error scripts/paired3611.py $d/wide $d/small $d/split $d/fixed
python -W error scripts/hub3611.py "$HOME/Documents/EXStar Hub" $d/hub
python -W error scripts/compare3611.py $d/hub/vendor.npz $d/fixed/wide.ply $d/fixed/split.ply $d/final.png
~~~

Next isolate edge bias with multiple independent viewing directions and occlusion-aware matching. Use the saved exposure blocks and synthetic edge profiles first. For absolute accuracy eventually measure the installed step at several positions with a rigid, matte, independently characterized reference. Preserve point coverage, signed error and failure counts separately.
