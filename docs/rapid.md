# D6.1 • USB IR Rapid and throughput

## E94 · Host processing

Build with cargo build --workspace --release --locked. Run the release depthlab-studio.exe with --rate-test FILE FIRST using a native recording and zero-based index of seven consecutive lit pairs. E91 used 18. The test copies the seven pairs repeatedly from RAM at paced input rates for three seconds each. No USB calls, physical camera timing, tracking, rendering, IMU or disk recording in that benchmark.

E93-style serialized processing dropped 38 of 270 at 90 Hz. Overlap CPU rectification with the previous GPU job. Warm up with blank input before opening USB. Keep a bounded three-pair input queue and one prepared grid slot. The GPU adds a second search with a vertical disparity gradient of -1.5 pixels per row, including reverse validation. Prefer the standard match when both pass. On saved E91 pair 23 this raised GPU output from 90249 to 92328 points, 91140 in common with the dense CPU solver. Median absolute Z difference on shared rays was 0.1079 native units.

Two runs each on the RTX 5070 Ti, no queue drops. Median and p95 are time from enqueue through processing, in ms. Throughput can exceed the inverse of latency because stages overlap.

| Input Hz | Slope pass | Processed | Output Hz | Median | p95 |
| --- | --- | --- | --- | --- | --- |
|40|yes|120/120 twice|39.99, 39.98|15.60, 16.33|18.83, 18.48|
|90|yes|270/270 twice|89.97, 89.96|15.84, 17.19|32.12, 36.73|
|90|no|270/270 twice|89.98, 89.98|13.60, 14.03|29.41, 30.16|

## E95 · Physical preview

Use one Studio instance with the release CLI present. Close EXStar and services. Require user supervision, clear vents, normal fan, matte target, unobstructed path and operator behind the scanner. Check IR snapshot, then Live only 40 fps, optionally short mono exposure 650 or the sweep guide. Confirm readiness and choose Live 3D. The separate recording button still uses the original brief pulse. Stop or Esc requests cancellation. Wait for verified USB idle before another operation. Power off if shutdown is uncertain. Rapid preview saves per-frame numbers in local/preview-*.csv after successful return. Zero median marks a withheld frame. Export PLY separately. No raw recording or fusion in this mode.

E40 witnessed a 7.05 s vendor IR preview with 282 headers. E44 measured 250 ticks on both mono cameras and 6750 ticks between texture frames. Reuse the 25000 request, keep gain and IR power unchanged from the verified Rust trial. Restore the 50000 request after draining, with best effort on error. Sensor IDs and 250 ± 1 ticks are checked on both mono streams. Count texture separately with consecutive IDs. Preserve existing 20 Hz verification for other modes.

A fixed six-second acquisition provides dark controls on both sides of a four-second IR window. Require progress from both the UI and GPU worker. Abort on a 600 ms stall during preparation or the IR window. Retain stock fan control, cooling and sensor checks, explicit IR off, camera stop, idle and quiet checks. Validate at least 125 of 136 inner pairs brighter on both sides, then return near baseline. Early cancellation skips the full brightness test. No unlimited light mode. UI timing reports command-to-off acknowledgement, not measured photon emission.

SuperSpeed present and vendor guard passed before each run. Each produced 239 pairs at 40.00 Hz, 9 color frames, 159 usable clouds, zero timing gaps and zero queue drops. CPU peak 37 °C, observed fan target 102, preflight raw actual 255 remains ambiguous. IR shutdown, idle and quiet passed. The two moving trials each had one unpaired boundary frame. Both had consecutive pairs across all 238 intervals.

| Trial | Mono request | IR off ACK ms | Last cloud | Median Z |
|---|---:|---:|---:|---:|
| Fixed |2000|4008|91555|257.7233|
| Fixed |650|4011|91919|257.7316|
| Guided |650|4015|91226|261.5|
| Moving repeat |650|4014|89773|261.3325|

The guided motion arrived late. In the repeat, frames 1276–1434 produced 159 consecutive usable clouds, median 90675 points, minimum 88010. Median Z went from 251.17 to a peak of 306.69 and back to 261.33. Median processing 16.02 ms, p95 17.46 ms. This demonstrates response to changing geometry, without estimating a rigid pose. The two exposure requests are host settings only. No direct readback of the realized exposure.

## Rate limits

One stereo pair is 3883009 bytes. Each texture frame adds 3456065 bytes. With the observed 27:1 ratio, 40 Hz consumes about 160.44 MB/s. At 90 Hz stereo alone needs 349.47 MB/s. Equal-rate texture would require 660.52 MB/s, over the 625 MB/s raw signaling maximum of a [5 Gbit/s SuperSpeed link](https://www.usb.org/sites/default/files/usb_3_1_language_product_and_packaging_guidelines_final_0.pdf). USB overhead reduces available payload. The period query returned raw 100..100 even for known 20 and 40 Hz operation. It cannot establish an upper bound. [EINSTAR 2 specifications](https://www.einstar.com/pages/download-center-einstar-2) list IR speed in points per second. No physical 90 Hz attempt. Before higher rates, establish supported period and trigger modes, sensor readout and actual USB payload headroom. Avoid extrapolating the projector duty cycle from host processing rates.


## E96-97 - [Tracked mesh](tracked-mesh.md)

Rapid now saves native recordings, estimates pose and creates meshes. The four-second illumination and cooling checks remain unchanged.


## E98-E100

The original IR-only diagnostic remains separate. Studio Scan uses RapidFill with dual command acknowledgements, camera response gates, stock cooling and bounded shutdown. Physical verification pending. See [volume projects](volume.md).


## E101

E101 extends only the supervised dual-light path. Hardware validation remains pending. Use the four-second default first. See [scan sessions](volume.md).
