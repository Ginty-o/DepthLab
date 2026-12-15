# E82 • Camera coordinates and factory board detection

December 14, 2026 | DepthLab C1 and C2 | EINSTAR 2 firmware 1.71

## C1 • What the data supports

Read-only USB calibration, time and board returned byte-for-byte matches to E80. Vendor processes and services were absent. The new board-info command matches the 23 decoded bytes against the cached board.txt. The first 15 bytes match the board name. The next two little-endian float32 values, 115.6014 and 143.07968, round to the cached 115.601 and 143.08. Their geometric roles are unknown. Do not use as board dimensions or pitches. The separate 105-byte calibration record remains opaque. These metadata reads cannot replace the host camera files. No calibration or white balance writes.

Camera::parse checks 23 little-endian float64 values per 184-byte binary CCF. The first ten fields (fx, fy, cx, cy, alpha, five distortion coefficients) were unchanged by E49. The next twelve give translation and row-major rotation. The final scalar is an unclassified error field. Do not apply this decoder to ROI or laser files.

| E49 after | fx | fy | cx | cy | Center in left coordinates |
|---|---:|---:|---:|---:|---|
| Left / mono0 | 1317.826 | 1317.615 | 800.945 | 614.296 | 0, 0, 0 |
| Right / mono16 | 1321.998 | 1321.937 | 707.041 | 625.801 | 96.34184, 0.08152, 8.50288 |
| Texture / luma | 1513.995 | 1514.151 | 959.965 | 604.121 | 72.37786, 0.00882, 5.99969 |
| Texture sample | 1009.330 | 1009.434 | 639.977 | 402.748 | Same as texture |

The sampled texture file scales the first four parameters by 2/3 and preserves the others. Its dimensions are consistent with wireless color. Verify wireless pixel orientation and scaling on a board before use. No wireless board data was required for this pass.

Use native USB packet coordinates, zero-based, x right and y down, with positive camera Z toward the observed board. Restore one row to each mono y after skipping the damaged header row. Texture starts at payload byte 64. Displaying the board upright requires a 180° turn for E70. Keep this display transform separate from the camera model.

For Xcam = R Xworld + T, center C = −RᵀT. A point in the left frame maps to camera i as Ri Rleftᵀ (Xleft − C_i_in_left). DepthLab reports relative rotations and origins. Cross-checks used OpenCV five-coefficient distortion order k1,k2,p1,p2,k3, ignoring small alpha. The tests support that approximation, without resolving the manufacturer's exact skew convention.

**Correction to E49** — BaseLine.txt in the post-calibration FAST snapshot has two blocks. The Origin scalar matches the earlier binary baseline 96.72182911. The No All scalar matches the updated binary baseline **96.71636585**. The old note considered only the first scalar. Use a consistent binary set. All four cached profile folders contain identical same-name 184-byte records in this snapshot. Firmware selection remains unknown.

## C2 • The board

This board has 35 rectangular grid positions and five half-step extras. IDs 0–39 increase across each row in the upright pattern. These are DepthLab IDs. Larger anchors 11, 25, 27 and 30 set orientation. The 529-point file under CalibFile/p3d describes a different layout. The 25-point plane files also do not match the full observed set.

The Rust detector smooths and thresholds a stationary average, finds dark annuli with bright centers, computes outer silhouette centroids, resolves the asymmetric three-anchor row and fourth anchor, and refines a projective fit. It requires all 40 distinct matches on all three channels for CSV export. It rejects inconsistent threshold solutions. The CLI averages the last 20 complete planes per channel independently. Keep the board still. No moving-board synchronization or arbitrary exposure adaptation is implied. The detector operates on raw USB images. The thresholds and apparent marker sizes are based on E70 ambient conditions.

| Pose | Left RMS px | Right RMS px | Texture RMS px | Best pitch from right |
|---|---:|---:|---:|---:|
| E70 A | 0.763 | 0.872 | 0.992 | 31.980 |
| E70 B | 0.732 | 0.788 | 0.938 | 31.985 |

RMS uses a nominal 32-unit pitch, fitting pose from only the left camera then predicting right and texture with the post-E49 profile. Pitch fitting is a separate diagnostic. Physical mm accuracy is unverified. Swapping stereo inputs gave 455–481 px right RMS, rotating the coordinates gave 487–488 px, disabling distortion gave 2.97–4.31 px. Omitting the mono row raised color RMS to 1.49–1.52 px. Pre-E49 right RMS was 0.852 and 0.776 px. These observations cannot rank the two calibration generations reliably.

All 240 centers matched the earlier contour implementation within 0.087 px. The two algorithms share the layout assumption. Across four disjoint 20-frame windows per pose, maximum displacement relative to the first window was 0.149 px. This tests repeatability within two scenes. Six negatives (E68 A/B, E71 A/B and E81 USB 1/2) rejected across all three channels. Synthetic checks exercise rotation, perspective, reflection, missing sites and identity mismatch.

## E82 C • Additional physical pose

The original strict four-candidate filter found both mono patterns and rejected texture. An unrelated fifth large ring candidate fell outside the board. The revised detector tests candidate subsets and requires a unique orientation with all four expected anchor IDs in place. The same raw input now passes with all 120 sites, 0.731/0.796/0.932 px RMS, pitch 31.985, worst difference from the earlier contour detector 0.588 px. Treat C as development data. Rechecking E70 B with additional valid thresholds shifted color RMS from 0.935 to 0.938. Both original poses and all negative controls remain within acceptance.

## E82 D • Clipped view

The rotated board was fully detected in mono0. Independent OpenCV matching found 39 right and 38 texture sites. A projective fit placed the last right ring center near x=1523 in a 1536-pixel image. Two texture sites were estimated at y=−26 and −76 in upright display coordinates. The strict Rust path rejected the capture, and no estimated positions entered the data. The CLI now reports all three channels on rejection.

## E82 E • Framing control

Both stereo views matched 40 sites after repositioning. Texture still clipped two sites at the opposite edge. scripts/board-framing.py estimates upright center margins in pixels for positioning only. Signed negative margins indicate centers outside the frame. In D texture the top margin was −76 px. In E texture the bottom margin was −82 px. No missing observations are filled in. Allow margin in all three views, including room for the outer rings.

## Offline reproduction

Run from the repository root with a release build. Choose fresh CSV filenames. The optional verification scripts require NumPy and OpenCV for independent checks. The Rust CLI uses neither.

~~~powershell
$d = './target/release/depthlab.exe'
& $d board-info local/e82ref/board local/e49/after/FAST/board.txt
& $d ccf local/e49/after/FAST
& $d board local/e70a/ep83.bin local/pose-a.csv
& $d board local/e70b/ep83.bin local/pose-b.csv
python scripts/check-board.py local/e82ref local/pose-a.csv local/pose-b.csv local/e82c.csv
python scripts/board-framing.py e82c e82d e82e
python scripts/board-windows.py e82c
~~~

Use board on raw ep83.bin, DLFR0001 or a verified USB DLFR0002 session. Retain original files privately. The numeric CSV has channel, ID, grid units and native pixel coordinates. Do not substitute the board schematic for a calibration target.

## Verification

The owner ended the session with three complete poses (A, B, C). D and E are negative controls only. A, B and C contributed to development. Reserve an unseen pose for future independent validation during C3.

69 automated Rust tests passed, plus strict Clippy, format, locked release, synthetic EXStar import and the E70/E71 calibration replay. The legacy README vendor example was previously found incompatible with the finalized IR Rapid importer. Camera geometry work does not use that importer. Keep the hardware profile unchanged during future C3 and C4 fits.

## E106 - Loose marker diagnostics

Use depthlab annuli SESSION.dlfr NEW.csv on a stationary native USB recording. This reports anonymous candidates from averaged last 20 frames and their area-equivalent outer pixel diameters. Multi-level clustering can include duplicates and false positives. The separate board command uses the same clusters as a fallback and still requires the full geometric pattern in every camera. Neither command performs marker tracking.

Run python scripts/grid-e106.py NEW.csv local/e49/after/FAST with NumPy. Loose mode uses manually selected corner neighborhoods specific to the E106 sheet. For a complete board CSV, use the ordinary as-recorded point IDs. Triangulation uses the two mono cameras independently of reference pitch and no fitted scale correction.
