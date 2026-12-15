# E87 · C5 and C6 calibration checks

> Historical experiment superseded by E88. Partial observations are now preview-only. The masked solve below is expected to fail on current builds. See [current capture rules](calibration-ux.md).

## Detector and tracking

The guide uses a sparse brightness histogram for bright color planes, existing dim stereo retries and local normalization. It refines subpixel ring centers by intersecting lines fit to horizontal and vertical chord midpoints. Shifts of 0.75 px or more retain the silhouette centroid. An accepted pose up to 350 ms old can guide a fresh search when a camera detects fewer than 28 sites. Search uses ring size, unique assignments within 0.22 pitch and a planar consistency check. Predictions never enter the solver as observations. The guide shows per-camera measured counts and prompts smaller tilt when the display pose is steep and the fit fails.

## Acceptance and selection

Each camera must have 28 or more sites, three of four large anchors and points in each quadrant. At least 18 common IDs must be present in all cameras. These are provisional engineering thresholds. Live capture still gates on fresh data, at most 1.8 px RMS per camera and at most 6 px absolute component error. Pose diversity and the five groups remain required. The guide accepts views during motion, keeps original CSVs, and compares nearby substitutes using worst RMS plus 0.012 per missing observation. A replacement must preserve coverage. The final solve keeps originals when the alternative fails or provides no improvement in worst training RMS.

Each CSV has 40 ordered IDs per channel. Empty coordinate pairs mean missing. A pair of NaNs masks the corresponding rows internally. Zero residual and Jacobian weight for those rows, and per-camera RMS over measured points only. Truncated lists, partial coordinate pairs and insufficient geometry fail. Existing complete files remain readable.

## Reproduction from the repository root

~~~powershell
cargo build --workspace --release --locked --offline
$guide='./target/release/depthlab-guide.exe'
$fast='local/e49/after/FAST'
& $guide simulate
& $guide check $fast local/e82c/ep83.bin local/e82d/ep83.bin local/e82e/ep83.bin local/e83b/ep83.bin
python scripts/calibration-mask.py local/e86a local/new-mask
& $guide fit-session $fast local/new-mask
python scripts/calibration-compare.py local/new-mask
~~~

Use a fresh mask directory. The source is read-only.

|Replay|Measured left/right/color|RMS px left/right/color|
|---|---|---|
|E82 C|40/40/40|0.727/0.736/0.850|
|E82 D|40/39/38|0.729/0.744/0.828|
|E82 E|40/40/38|0.750/0.754/0.859|
|E83 B|40/40/40|0.695/0.691/0.802|

All three synthetic 15-pose raster runs completed. Worst camera training RMS was 0.047 px under even light, 0.056 under uneven light and 0.082 with uneven light, elliptical markers and omissions. A separate 130-frame synthetic coordinate sweep filled 15 positions through five groups in alternating directions. No physical timing follows from simulated frames.

The E86 selected observations with 4/6/8 coordinates deliberately removed per camera per pose gave 0.72/0.72/0.91 px training RMS. Five-fold pooled error on these observations was 0.8084 px limited versus 0.8373 FAST. Older views scored 0.7962 limited versus 0.7763 FAST. Keep FAST. E86 had 164 complete and 100 additional count-eligible detector reports out of 670. Counts alone cannot establish ID overlap, framing or acceptance. No physical accuracy claim.

## Live check

Follow [steady white](steady-white.md) with an attending operator and fresh scenario. Each steady session can retain up to eight pairs of three native camera planes under local/SCENARIO-samples, about 99 MB maximum. Treat these as private images. Replay with the guide's samples command followed by the FAST path and sample directory. Replay fits the pair independently, without prior live tracking. The samples cover orientations, partial fits and tracking failures as available. They are diagnostic examples, not a complete recording. Check cold replay, live timing, retakes and older holdouts before changing the active profile.
