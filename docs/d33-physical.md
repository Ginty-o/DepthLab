# E145 · D33 physical exposure tests · 16 December 2026

The three fixed camera settings and two short rapid runs worked. Keep Studio on the established fixed setting. The projected pattern barely changed with camera integration. The large expected HDR advantage in [E144](d33.md) depended on an assumption contradicted by this experiment.

## Capture and safeguards

Supervised USB SuperSpeed with vendor process and service guard before each command. Studio left idle. Operator confirmed a stationary scene, clear path and ability to power off, then confirmed a separate moving test. The same supported PCB and backing remained in view. No additional calibration, driver, firmware, laser, emitter power, white light or automatic exposure changes. No EXStar involvement. Each invocation acknowledged shutdown, verified channel idle and quiet input, and sampled stock cooling before, during and after. CPU reached 41 °C on the moving run. No reported blockage. Fan target reached 153. Actual speed field 255 still unknown.

[CLI](../apps/cli/src/main.rs) exposes two explicit supervised experiments. Use a fresh output directory and adjacent log for **one operator-approved trial at a time**. Follow [camera B1.5](camera.md) and [rapid](rapid.md). Keep the operator behind the device, stray reflections and the path clear, and the power switch accessible. Review off acknowledgment, return to ambient, idle, quiet and cooling before any further pulse. Stop and power off if shutdown is uncertain. No unattended sequence.

- `usb --ir-pulse-plane [650|2000|4000] --monitor-fan NEW_DIR` selects a single fixed mono exposure, default 2000, gain 400. Same 400 ms IR request as D32.
- `usb --ir-timing --monitor-fan NEW_DIR` uses [the four-second probe](../crates/usb/src/optics_timing.rs) within a six-second 40 Hz window. Changes occur every 16 completed pairs starting at 52. The existing rapid stream checks cadence, response, return to ambient and period restoration. The CLI consumer tracks USB input and completed right packets. No UI or DLFR recording. At most 1 GiB of complete packets in RAM before disk output. A failed run can leave an empty file. No arbitrary trigger, schedule or power level. A failed transient camera setting is not a verified reset.
- For a future approved run dot-source scripts/Assert-DepthLabLink.ps1, call Assert-DepthLabLink, use the release CLI and Tee-Object to local/NAME.txt next to local/NAME/ep83.bin. Check exit status and monitor logs. Do not use an old directory. Experimental schedules have no path into Studio.

## A and B · Stationary response at 20 Hz

All three sessions returned 59 matched stereo pairs, indices 18–24 lit. A also had a trailing unmatched mono0 outside the test window. Fitted backing range 278.90 mm at the left principal point across all three. Maximum phase-correlation shift under 0.006 px on rectified left signals. No external distance measurement.

| Take | Camera request | Left ambient counts | Left lit minus ambient | Right lit minus ambient | Left ≥248 | IR on / off ACK ms |
|---|---:|---:|---:|---:|---:|---:|
|hdr33a|650|1.646|30.191|28.030|0.342%|850 / 1256|
|hdr33b|2000|3.679|30.212|28.051|0.344%|850 / 1258|
|hdr33c|4000|6.719|30.200|28.031|0.346%|850 / 1258|

A short projector flash entirely within the camera integration window would explain the nearly constant increment. Actual pulse timing and emitter power remain unmeasured. Varying integration alone did little to mitigate glare here.

## C · 40 Hz transitions

hdr33t stationary and hdr33m moving each retained 239 complete stereo pairs at 250 ± 1 ticks. The incremental decoder waits for the following header and reported 238 on moving. The stored complete TX2 records independently pass both-eye IDs and ticks. 159/160 lit, 123/124 usable after excluding two on each side of every boundary. IR on/off 850/4857 and 852/4866 ms. Eight commands per run. HID acknowledgment 2.743–4.903 ms overall.

After 52, 68, …, 164 completed pairs the request was 650 / 2000 / 4000 / 2000 twice. Both eyes first showed each change at zero-based 54, 70, …, 166 in each run. Example for 52 completed pairs, images 52 and 53 still show the preceding setting. This is a measured offset to the consumer and is sensitive to buffering. No sensor register readback. [physical33](../scripts/physical33.py) requires unique signed steps in both eyes, constant measured lag, a single lit segment and valid packet metadata. A zero in the sidecar means excluded. Texture intervals were 6750, 6737, 7013, 6750, 6750, 6770, 6980, 6750 ticks in both takes. Keep native timestamps. No per-frame alternation or texture synchronization demonstrated.

## D and E · Depth comparisons

Use disjoint early/late groups of three lit pairs per reconstruction on hdr33t. Mixed includes one of each exposure. Fixed retains one setting within both subsets. All reconstructions share calibration. The ROI is a 68 mm square near the board, not a segmented silhouette. Full crop repeat requires two valid heights within 0.05 mm. The median and p95 below use the 50,130 locations common to all four comparisons.

| Camera request | Paired coverage | Full crop repeat | Median / p95 difference mm |
|---|---:|---:|---:|
|650|70.17%|40.83%|0.0358 / 5.0092|
|2000|70.22%|38.08%|0.0420 / 5.8774|
|4000|70.00%|35.36%|0.0484 / 6.1204|
|Mixed|70.14%|38.78%|0.0407 / 5.6950|

[Motion replay](../scripts/motion33.py) estimates a backing plane in each pair, tracks coarse image features independently in each eye and fits a rigid in-plane motion against frame 92. The affine RANSAC is an inlier initializer only. No scale fit. This method requires a textured planar support. Alternate sampled views into two groups. Ten 2000 frames vs ten mixed gave 18.41% vs 18.85% full-crop repeat with 68.31% vs 67.97% paired support. The views differ. All 18 mixed gave 26.41%, 74.73% support, median/p95 disagreement 0.0779/2.0692 mm. See [D34](d34.md) for further analysis.

Revised simulation retains E144 for comparison. With fixed pulsed illumination and a small integration-dependent ambient term, the 315 mm moving case now gives 42.49%, 41.99%, 41.74% and 42.03% flat sites within 0.05 mm for short, reference, long and mixed. Mixed bright interiors still fail. This tests a model assumption. No calibration of material reflectance or motion blur.

## Reproduce offline

Use fresh output names. The three plane32 cache names follow their raw capture names. Reuse existing caches when present. Requires E143 private calibration and captures.

~~~powershell
$env:PYTHONPATH='local/d30lib;local/d16lib;scripts'
$env:OPENBLAS_NUM_THREADS=1
# Once only when corresponding NPZ files do not exist
python scripts/plane32.py hdr33a hdr33b hdr33c
python scripts/physical33.py fixed hdr33a hdr33b hdr33c
python scripts/physical33.py hdr33t local/again33t.csv
python scripts/physical33.py hdr33m local/again33m.csv
python scripts/physical33.py stationary hdr33t local/again33stat.npz
python scripts/motion33.py hdr33m local/again33motion.npz
python -c "from bench33 import evaluate,optics;evaluate(optics(),1,315,fixed_pulse=True)"
~~~
