# E150 · Continuous USB scanning

> Historical controls. Follow the [current Studio workflow](studio.md) for project navigation, untimed capture, scanner feedback and mesh editing.

Studio can keep the same tracker and recording open from a single Scan tap until the operator stops. A timer is optional. The existing 4, 12 and 30 second trials remain available. Only USB IR Rapid with white fill has the new mode. The Wi-Fi recorder, calibration, diagnostic exposures and laser controls are unchanged.

## Starting Studio

Run one of these commands from the checkout after a locked workspace release build. Use a fast local NTFS volume for the library. Substitute the absolute path of the desired directory. Studio creates the directory if needed. The default library remains local/.

~~~powershell
$library = Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'DepthLabScans'
$studio = '.\target\release\depthlab-studio.exe'
& $studio --library $library --continuous
& $studio --library $library --continuous 120
~~~

These presets only select controls. The GUI also offers **Continuous** and **Auto-stop timer**. The timer accepts whole seconds from 4 and defaults to 120 when enabled. The 30 seconds shown at Ready are the time to tap the button. The capture timer starts at illumination. For a guided sweep, enable **Alternate Shift and Arc cues**. Prompts alternate every 30 seconds with no break in capture or tracking. They do not trigger any device commands.

1. Close EXStar and other scanner clients. Use a supervised SuperSpeed USB connection with a clear optical path, a stationary target, cable slack and normal cooling. Keep people, pets and stray reflections clear, stay behind the unit and be ready to power off if illumination persists after stopping.
2. Select the duration, tracking and project settings. Check the monitoring box and choose **Prepare scanner**. At Ready tap Scan once, release and hold the initial pose until depth appears. No lit preview lead-in for Continuous.
3. Use **Stop and save**, Space or a second Scan tap to end the take early. A timer also requests this same stop. Esc or closing during acquisition cancels the take. An immediate stop before enough lit samples can fail verification.
4. Wait for the lights-off acknowledgement, shutdown and recording verification. Choose **Back to resume or finish**. Resume near the previous view for another take or choose **Finish · Rebuild mesh** to process the saved project. Finish can take longer than acquisition. A project currently supports 16 separate takes. One long take uses one slot.
5. If an error occurs retain the private partial file and check the scanner state. A file needs a verified end record before it can be published. A crash or disconnected cable can leave an incomplete recording. Do not rename a partial to force it through reconstruction.

## Storage and verification

- Budget about 160 MB/s, 9.6 GB/min or 19.5 GB for two minutes including controls. Files are native and uncompressed. Check that the drive can sustain that write rate. Studio preflights the selected drive at 190 MiB/s for the timer plus two seconds or at least 32 seconds, plus 1 GiB. A 120 s request needs about 23.6 GiB free. Manual mode checks the minimum at launch. The SDK also checks for 6 GiB before opening a continuous file.
- The writer has a bounded 256-block queue and checks space approximately every 64 MiB. It requests a normal stop below 3 GiB or on a failed space query. Data sync runs about every 512 MiB. A sudden disk failure, full queue or competing writer can still interrupt a take. Sync does not create independently playable segments.
- DLFR0002 link 5 with a zero duration trailer requires a kind 4 stop marker at the measured stereo count and 32–56 trailing pairs. Start mapping at ordinal 35. Terminate at the exclusive stop ordinal. Early, missing and inconsistent markers fail validation. Existing finite budgets retain their own rules. Older builds reject zero duration.
- The USB owner retains the ambient baseline, verifies all three camera responses, checks progress and the UI heartbeat, samples cooling, requests both lights off and drains about 1.1 s after normal stop. Existing cadence, paired-gap and IMU requirements still apply. This mode requires attendance. E165 allows repeated isolated losses in continuous RapidFill after 40 clean pair transitions. Each skip must be a counter delta of two and a device time delta of 500 ticks within one tick on both eyes. No synthetic frames enter tracking. The stop and exposure markers count received pairs. The finite RapidFill trials retain a maximum of one such gap per take.
- Reduced previews retain original ordinals and at most 1,300 thumbnails per camera. The live navigation trail is bounded. Replay indexes camera and motion in rolling windows. Rebuild reads original packets. Pose, timing, motion and map metadata still grow. Live and fine volumes retain the 60,000-block spatial budget. [E151](continuous-pcb.md) permits up to 3 GiB of voxel payload on demand during continuous offline rebuild. Budget additional memory for indexing, poses and mesh generation. Available memory and scene size still bound a project.

## Offline checks

Use a new output stem each time.

~~~powershell
& $studio --audit $library
& $studio --mesh (Join-Path $library 'take.dlproj') (Join-Path $library 'rebuild.ply')
~~~

Set $scratch to the chosen test directory first. The optional disk test uses an existing verified 30-second dual-light recording, an existing scratch directory with more than 25 GiB free and a fresh exact output name. It drives the real writer and reader without opening USB. Its synthetic file contains private images. Keep it outside Git and separate from physical experiments.

~~~powershell
$env:DEPTHLAB_SOAK_SOURCE = Join-Path $library 'source.dlfr'
$env:DEPTHLAB_SOAK_OUTPUT = Join-Path $scratch 'synthetic-125.dlfr'
cargo test -p depthlab-usb --locked --release long_writer_replay -- --ignored --nocapture
& $studio --audit $scratch
& $studio --cloud $env:DEPTHLAB_SOAK_OUTPUT 5032 (Join-Path $scratch 'end.ply')
& $studio --mesh $env:DEPTHLAB_SOAK_OUTPUT (Join-Path $scratch 'long.ply')
~~~

## Evidence

The earlier Shift and Arc trials are independent 30 s USB recordings. The initial four-take procedure stopped after these two at the owner's request. Both ran at 40 Hz, with vendor clients absent and firmware cooling enabled. Each had 1,279 complete pairs, 47 color frames and 1,199 accepted tracking frames. Neither had transport gaps or preview queue drops. The second produced ten drift alerts. The count of accepted poses alone cannot establish accuracy.

| Private stem | Motion samples | Lights-off acknowledgement | Peak CPU | Triangles |
| --- | ---: | ---: | ---: | ---: |
| preview-1797480943120 | 28,380 | 30,008 ms | 40 °C | 568,780 |
| preview-1797481075465 | 28,290 | 30,009 ms | 40 °C | 340,390 |

The 125 s test repeated saved stereo and color images with synthetic timestamps, motion and cooling. It wrote 20,380,157,464 bytes in one take with 5,079 complete stereo pairs, 5,000 mapping pairs, 189 color frames and 101,580 motion samples. Maximum producer schedule slip was 1.2234 ms. Studio audit passed, with no gaps or uncovered camera timestamps. Pair 5,032 reconstructed 205,756 points. A separate synthetic one-hour index test crossed a timestamp rollover with 144,079 stereo pairs. Neither test measures physical accuracy or sustained scanner operation.

Full replay tracked 5,000 synthetic mapping frames and excluded 79 controls. Rebuild took approximately seven minutes on the test workstation. Two of 125,780 triangles had coincident corners in the saved mesh. The new export filter removes faces that have zero area on the five-decimal PLY grid. Applied to the reconstructed output it retained all 125,778 other triangles with identical coordinates and winding. Applying the same filter to Shift and Arc preserved every triangle. The original projects and their exports are untouched. The large throwaway disk-test files were removed after validation.

Live depth comes from the IR stereo pair. Timed color can support revisit checks, color export and optional fine-mesh edge protection. The live depth solver has no rule converting printed characters into surface height. Contrast in either IR image can disturb correspondence. Compare geometry-only output on a flat label against nearby unprinted areas before attributing relief to RGB or real embossing.
