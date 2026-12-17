# E151 - One continuous two-minute PCB scan

## What the owner saw

The owner reported smooth motion including the change at about 105 s, a sparse PCB and two clouds of apparently stray points in a side view. The cropped color sequence shows a change of viewpoint late in the sweep. The return position was not independently measured. There was no reported jump. Local registration corrections and 13 revisit warnings still indicate gradual misalignment. Zero tracking losses is insufficient evidence of accurate poses.

### Acquisition

The private PCB120/continuous1 library holds preview-1797482820512.dlfr, its live CSV, DLPROJECT4 recipe, timing and logs. The earlier independent 30 s passes are separate. EXStar was closed. One supervised USB SuperSpeed RapidFill take ran with a timer, firmware cooling and the existing IR and white controls. The lamp command interval was 120.011 s. Shutdown was acknowledged, mean IR levels returned below the ambient baseline and USB returned to idle. Scanner CPU peaked at 43 C. Fan target reached 204 and returned to 102. Speed field 255 remains ambiguous.

The 19,561,172,787 byte file passed session verification. It has 4,877 complete pairs at 40 Hz including controls, 178 color frames, 100,730 motion samples and 489 cooling records. There were no stereo gaps, queue drops, uncovered timestamps or motion gaps. Three color timing outliers, an unmatched trailing left frame and 1,728,512 partial bytes at stream termination were logged. The live path reported 4,797 accepted poses, 57 verified revisits and 13 drift alerts. Replay uses [35,4832), with one weak initial pair, 4,796 accepted and zero lost. All shared pose values match the live CSV. The live path also accepted ordinal 4832 at the stop boundary. Replay treats it as control.

### Why the point cloud looks sparse and noisy

The point view, preview triangles and Finish use different samples. Coverage sees the first and normally every third accepted frame, samples every fourth point, clips at 550 mm in this recipe and retains one representative per occupied 3D cell. A single observation can survive. Its display confidence is forced to one. On reaching 160,000 cells the grid coarsens from 1.5 to 3 mm and can coarsen again. This run reached level 1. A 72 mm length spans roughly 24 pitches at that level. Repeat visits replace samples. The separate live volume integrated 1,200 views with 103,286 final preview triangles. Neither preview is the source of Finish geometry.

The fixed 3 mm audit uses the same GPU preview solver and valid poses, omitting the stop boundary. It accounts for 1,599 views versus 1,600 live, 12,168,592 offers and 148,825 occupied cells. 48,615 had only one contributing frame. The audit rebuilds at the final pitch from the start, so early thinning and cell representatives can differ. The two analysis windows approximate the operator's side view. All percentages below refer to 3D cells, including overlapping projections.

| Approximate region | Cells | Seen once | At least 5 cross-checks | Majority see farther by over 25 mm | Majority see nearer by over 25 mm | Retained |
|---|---:|---:|---:|---:|---:|---:|
| Upper scatter | 7,055 | 68.7% | 6,310 | 6,287 | 0 | 0.3% |
| Lower scatter | 11,195 | 55.6% | 8,308 | 22 | 6,756 | 23.6% |
| Initial board slab | 1,107 | 13.5% | 1,106 | 0 | 0 | 85.5% |

The first mapped frame already has 28 upper-window observations. Reprojection into individual rectified IR pairs shows some at the recurring reflective dot pattern and high-contrast dark borders. A private 19 px correlation check with reverse agreement on sampled pairs found 129 upper observations with a substantially better match more than 25 mm farther away. Ambiguous stereo and one-hit retention are plausible contributors. In the lower window most other views see a nearer occluding surface. Some background is real. The available evidence cannot identify every point or attribute all scatter to one cause.

The diagnostic bins each twelfth preview in an 8 px native depth grid, takes nearest depth and excludes views within ten preview updates of the representative. It keeps six-frame cells unless most of at least five checks see farther. A two-frame cell can also survive if over 60% of at least five checks agree within 12 mm. Output has 68,796 points. These coarse thresholds are for visualization only. They discard thin real features too. Do not use them as a measurement tolerance or remove original samples. Next prioritize view-dependent repeated support, ambiguity checks at reflective edges and high-density local refinement outside the live frame budget.

### Detail and scan duration

A full 1 mm reconstruction crossed the previous 60,000-block limit after the 60 s checkpoint. Continuous offline replay now permits up to 3 GiB of voxel payload on demand plus overhead. The rerun used 78,485 blocks. All three earlier checkpoint PLYs were byte-identical across attempts. Live and fine budgets are unchanged.

One fixed front-facing 72 mm square, with vertices limited to -7 to +2 mm relative to the board, was projected at 0.1 mm sample pitch using existing triangles. Black gaps count against coverage. Global drift moves surfaces outside this slab. The reference is the earlier independent EXStar hub28 export, with 98.44% coverage. Its small components are still clearer. The PCB-only variant is an offline height field and cannot recover backs or undercuts.

| Elapsed | Studio poses | Full triangles | Studio coverage | Accepted patch views | Local mode coverage | Strict coverage |
|---|---:|---:|---:|---:|---:|---:|
| 15 s | 599 | 409,706 | 80.99% | 30 | 87.94% | 80.41% |
| 30 s | 1,199 | 559,570 | 87.56% | 42 | 89.93% | 81.30% |
| 60 s | 2,399 | 977,982 | 82.04% | 91 | 93.41% | 81.74% |
| 120 s | 4,796 | 1,516,358 | 61.91% | 164 | 94.81% | 81.67% |

A separate rigid refit of the finished global surface against the current anchor moved the board back into the window and yielded 89.03% coverage. It could not undo blurred components. On 18,278 shared 0.5 mm cells, median absolute depth disagreement with EXStar was 0.596 mm for this refit and 0.102 mm for local mode. The 90th percentiles were 3.088 and 0.705 mm. The starting fixed window gives different values (1.191 and 0.096 mm across 13,473 common cells). These measure agreement with a different scan. No absolute 0.05 mm claim or caliper validation is possible from this comparison.

Local stereo uses every twentieth pair starting at ordinal 38. Frame 138 supplies the registration anchor. The private cam.npy was seeded from four manually chosen corners in that pair and rigidly aligned to the prior DepthLab direct31 coordinates. No EXStar, CAD or caliper values enter depth fusion. Relative component layout and plane orientation initialize rigid alignment followed by local refinement. One hundred views passed directly and 64 more passed after initialization with a previous correction. There were 76 exclusions. Correction translation approached 15 mm at the end. The selection and the shared anchor limit generalization.

Mode voting on a 0.15 mm grid produced 223,721 vertices and 436,504 faces. Fusing each minute separately gave 0.046 mm median and 0.197 mm p90 absolute height difference on 94.75% common grid support. Only 52.5% of paired cells agreed within 0.05 mm. Strict voting yielded 192,041 vertices and 375,536 faces, 0.035 mm median and 0.100 mm p90 on 79.98% common support. Time halves share alignment and calibration. This is a repeatability check.

The printed label is visible in IR. Four sampled pairs at ordinals 998, 1018, 1038 and 1058 gave local dark-minus-blank apparent relief of +0.037, +0.037, +0.018 and -0.040 mm after a blank-area disparity plane fit and median comparison in nearby 29 by 25 px windows. The sign changes. No stable embossed signal was established. Depth was computed from IR. Color supports display and revisit checks. This does not reveal EXStar's internal algorithm.

## Offline reproduction

Use fresh output names and a verified recording. Set $studio, $q and $take to the built Studio executable, the private working folder and the recording stem without extension. Run from the checkout with NumPy, SciPy and OpenCV on PYTHONPATH. The private rectified cache contains s38.npy through s4818.npy at stride 20, cam.npy and the FAST calibration in the normal local folder. The private views.py and board.py helpers prepared that cache with the sibling prototype folder on PYTHONPATH. The scripts below use the recorded coordinates, timestamps and project settings for this study only.

~~~powershell
& $studio --mesh-stages "$take.dlproj" "$q/full.ply" 15 30 60
& $studio --coverage-audit "$take.dlfr" "$q/full.poses.csv" "$q/observations.bin" 550
python scripts/support151.py "$q/observations.bin" "$q/support.npz"
python scripts/visibility151.py "$q/observations.bin" "$q/full.poses.csv" "$q/support.npz" "$q/cam.npy" "$q/supported.ply"
python scripts/register151.py $q "$q/full.poses.csv" "$q/registered"
python scripts/patch151.py "$q/registered" "$q/validated"
python scripts/compare151.py $q local/hub28.ply "$q/report" "$q/validated"
python -W error scripts/test151.py
~~~

The private checkrigid.py, rematch.py and lettering.py probes cover the separate rigid sensitivity, individual IR matches and label experiment. Keep original takes, calibration files, caches, mesh exports and images private. Rerunning the registered patch pipeline reproduced all eight PLYs byte for byte. Repeating the coverage analysis reproduced the filtered PLY and comparison images.
