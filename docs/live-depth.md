# DepthLab Studio • D5 and D6

## E92 · Stationary reconstruction

Use native USB and the existing local FAST camera calibration. Start with a recording of a stationary target and scanner. For a single pair use **Build 3D from stereo pair**. For the seven-frame filter, identify seven consecutive well-lit pairs. CLI indices start at zero. The IR take in E91 starts its fully lit sequence at index 18. Other takes can differ. Use fresh output paths.

~~~powershell
cargo build --workspace --release --locked
$studio = './target/release/depthlab-studio.exe'
$take = Read-Host 'Native IR DLFR path'
& $studio --stationary $take 18 local/stationary.ply
& $studio --benchmark $take 22
& $studio --replay-depth $take
~~~

The stationary command exports PLY and a sibling .ply.png. The benchmark compares GPU points to the CPU solver at the same rectified pixels. Replay uses native DLFR0001 pairs paced at 50 ms. The existing CPU review can also load native DLFR0002. The GPU path was tested on Windows DX12 with an RTX 5070 Ti. Fast preview requires a compatible adapter. CPU reconstruction is available separately.

The E91 foreground near edge had local correlation peaks at about 459–470 px, beyond the old 396 px limit. Widening alone recovered 6,178 points in the Z interval [140,150). The steep surface had shifting peaks and weak matches with square windows. Keep the existing 11 by 11 matcher, expand the interval to 65–500, reject endpoints and run a secondary 15 by 5 search on a -1.5 disparity per row hypothesis. Use those correspondences only where the primary failed and correlation reaches 0.75. This additional hypothesis targets the observed slope. Unknown slopes, occlusions and weak or repetitive texture still leave holes. The nominal rectified search span is approximately 128–982 native units from focal length times baseline divided by disparity. Synthetic endpoint tests check rejection and neighboring shifts. Real useful distance varies by surface and overlap. No bench calibration of absolute range.

Per rectified ray, keep the observed median sample if at least five of seven depths agree within 0.5% of that median. No inpainting or registration. Do not use on moving scenes. Sample standard deviation uses all seven observations on rays with full coverage before the consensus gate.

| E91 take | Points | Left Z below 220 |
| --- | ---: | ---: |
| Original pair 23 | 193532 | 318 |
| Revised pair 23 | 212962 | 18156 |
| Revised seven-pair result | 209243 | 16191 |

The 201751 complete rays had median temporal Z standard deviation 0.02261 and 90th percentile 0.07579 native units. This measures repeatability. Absolute accuracy is unknown.

## E93 · Live preview

Studio opens the first IR-prefixed recording in descending filename order when available. Choose **Replay depth · GPU** on a native v1 recording for an offline check. Replaying sends no hardware commands. In the USB panel the recording and preview buttons have different functions. Live preview retains the latest usable cloud in memory. Use **Export full PLY** to keep it. Use the separate recording controls for raw capture.

For a supervised run close all other Studio and scanner clients, keep the scanner stationary on SuperSpeed USB, keep vents clear and confirm normal fan sound. Stay present. Live ambient runs up to 15 seconds with mono exposure requests 650, 2000 or 4000 selected before starting. For one brief IR trial keep a matte target in view, clear the optical path and remain behind the scanner. Select IR and confirm readiness, then choose **Live 3D · one IR pulse**. The fixed IR trial requests reference exposure and one nominal 400 ms pulse during three seconds with cooling, brightness recovery and shutdown checks. Stop or Esc requests cooperative cancellation. Wait for USB idle. Initialization, control transfers and shutdown verification can take several seconds. A cancellation skips the complete optical response test. If the device fails to stop, power it off and verify recovery before reuse. No continuous projector operation, laser, IMU, recording or scanner calibration writes in preview.

The independent worker pairs ID and tick exactly and offers one pending pair without blocking USB. Queue overflow drops incoming pairs. The display takes the latest cloud and can skip rendered frames. Reported fps counts processed pairs. Milliseconds measure queue entry to processed result, excluding sensor exposure, transfer, pairing and rendering. The GPU uses 25 samples on alternate rows in both directions, reverse consistency and neighbor checks. The CPU dense slanted pass is offline only. The first pair is excluded from view fitting after a sparse startup cloud skewed the center. Fewer than 200 points holds the last accepted view with a warning. The distance is median left Z in native units. No pose or tracking inference.

| Check | Result |
| --- | --- |
| E91 replay | 59 pairs, 7 usable, 20.1 fps, no drops or gaps |
| Separate case replay | 8 pairs, 7 usable, no drops or gaps |
| E76b ambient replay | 100 pairs, 99 usable, 20 fps, no drops or gaps |
| E91 pair 23 | 90249 GPU points, about 12 ms warm. 89477 rays common to CPU, median absolute Z difference 0.1077, p90 0.3634 |
| New supervised ambient | 165 pairs at 20 fps, 0 usable, no drops, gaps or unmatched inputs. Stop verified |
| New supervised IR | 59 pairs at 20.1 fps, 7 usable, zero drops and gaps, one unmatched mono frame. No unpaired interior frame passed validation. Frame 322 exported with 89691 points, median Z 257.7422 |

SuperSpeed scanner present, EXStar and vendor service guard passed. Reference ambient exposure and one IR preview tested. Observed CPU readouts 36–37 °C and fan target 102. The preflight raw actual value 255 has unknown RPM semantics. Both trials returned to verified idle and quiet. The IR cloud was visible during the acquisition. The missing ambient texture in this setup precludes continuous useful depth between pulses. Other live exposure presets and sustained illuminated depth remain unverified. Preserve the bounded optical trial until the next supervised work. No tracking or fusion yet.

## E94-95 - [IR Rapid](rapid.md)

This supersedes the one-pair queue and adds a separate supervised rapid preview with sparse color. The original pulse remains available.
