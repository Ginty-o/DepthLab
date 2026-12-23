# Decision history

## D01 · 2026-12-14 · Stock firmware, independent host

Retain the working device firmware and calibration to limit scope. A vendor SDK may provide a comparison path but any required proprietary host runtime would fail the clean-machine goal.

## D02 · 2026-12-14 · Separate offline replay and live acquisition

A saved keyboard recording gives deterministic test data while USB availability varies. Isolate the proprietary file layout in the importer. Start with USB to remove Wi-Fi coverage and discovery variables. Matching saved data cannot prove direct capture.

## D03 · 2026-12-14 · Rust workspace

The prototype mixed parsing, presentation and hardware in main.rs. Extra manifests are worthwhile for independent tests, smaller edits and explicit library interfaces. Add new crates only for actual boundaries.

## D04 · 2026-12-14 · Preserve native depth units

The observed FAST left camera principal point lies outside the smaller stored depth image. Scaling, cropping, rectification and radial versus axial depth remain unresolved. Validate with measured distances before reporting millimeters.

For each new decision record an ID, date, reason, alternatives, consequences and what evidence could change it.

## D05 · 2026-12-14 · Separate ambient camera acquisition from depth

E14 needed both a camera pipe and HID controls. Keep fixed operations in live.rs, with stop and close guards and no arbitrary command interface. Drain queued input because status alone did not establish freshness. Preserve bursts unchanged and decode offline so packet interpretations can be revised without triggering hardware. This costs disk space and does not address continuous streaming.

## D06 · 2026-12-14 · Characterize host hardware before reconstruction

Owner requires full host-side control and characterization first. Use a per-function evidence inventory. Expose typed observations and retain unresolved numeric codes. Keep gestures independent of UI actions. Reads change reported session state and can consume events, so monitor sequentially with an explicit stop. Keep control writes separate from diagnostics. Review unsupported hardware and unresolved behavior before reconstruction.

## D07 · 2026-12-14 · Require independent observables

Successful commands coexisted with incorrect packet layouts and flat sensor data. Keep raw recordings and compare captured pixels, frame IDs and host counters with physical targets, Windows adapter state and independent EXStar observations. Unknown units remain raw. Bound supervised illumination windows and separate from passive tests. Do not infer blue laser control from speckle success. Use a seven-second idle window following E22 and check actual state and endpoints.

## D08 · 2026-12-14 · Qualify startup by data and shutdown

A control response can precede a busy interval. Wait for the observed transient state with a deadline, then check again before setup. Keep other channel states as errors. Require the tested SuperSpeed packet size before changing camera configuration. Reuse the capture path with an in-memory destination to avoid writing private images. Validate mono pair alignment, cadence and changes to all three streams after warmup. These conservative thresholds are scoped to the tested ambient mode and may reject other valid modes. Stop and check both inputs before accepting a run. Do not retrigger automatically or reset the device to hide a failure.

E31 showed that channel 1 can persist while idle. Preserve the ordinary channel guard. Offer deliberate selection of channel 0 only after ending wireless ownership, with a fresh status check and no camera trigger in the selection command itself.

## D09 · 2026-12-14 · Compare one setting at a time

Keep camera test profiles fixed and ambient. Compare final frames to a repeated reference under unchanged light. Exposure and gain range queries return limits. Report sensor behavior separately from command acknowledgments. Keep the two fan bytes raw and preserve firmware fan management. A missing blockage warning cannot establish fan rotation. Sample from the same HID handle during a transfer to avoid competing consumers. Keep tests short, allow idle recovery, and defer active illumination while cooling is uncertain.

## D10 · 2026-12-14 · Keep fan pulses separate from imaging

E35 demonstrates a short-lived target change and audible response. A single request cannot guarantee sustained cooling. Preserve firmware control in acquisition, avoid repeated writes to counter automatic changes, and keep 0x51 raw. The isolated supervised probe only requests a fixed increase from the observed baseline and checks recovery.

## D11 · 2026-12-14 · Separate load testing from active optics

Use fixed 1, 3 and 8 second reference captures with stock cooling. Bound RAM and verify all complete frames after shutdown. For load profiles only, queue 32 transfers per input and poll the secondary input without waiting. The original wait on each secondary poll consumes time even when that input is quiet. Keep all stream checks including 20 frames per second ±2 frames over the whole trial. The timeout change improved results in E38, though the earlier losses cannot be attributed to a single cause.

## D12 · 2026-12-14 · Bound memory for continuous ambient acquisition

Use the existing hardware session and ordered USB transfer queues with an incremental consumer. Keep one prior mono image per side and one texture luma plane for exact repeat checks, plus at most one packet and the next transfer for framing. Accept a packet only with a valid next header at its expected stride. Reject faults instead of seeking through arbitrary data. Preserve the short burst path for offline investigation. The host still has supervisory timeouts and fixed trial lengths. No independent worker or raw recording is required for this test. A future downstream consumer must preserve bounded memory and handle backpressure explicitly.

## D13 · 2026-12-14 · Compare illumination within one acquisition

Use a single monitored pulse bracketed by ambient frames. Comparing one continuous series avoids startup variation and gives an optical check after the off command. Use the three-second buffered path for post-stop analysis with no raw files. Keep the continuous stream profiles ambient. Separate host timing, optical evidence and cooling observations.

## D14 · 2026-12-14 · Test startup order without changing legacy acquisition

Keep split sequencing explicit in the B2 test harness until replicated across power and mode transitions. Prefer period 50000 when every stereo pair needs texture. Preserve strict checks during intentional setting changes. The phase jump explains the observed interval error and does not imply a skipped ID. Do not silently drop or retime affected frames. Validate the observed mixed-rate case separately before offering it as a supported profile.

## D15 · 2026-12-14 · Preserve complete mono rows

Use packet-relative row alignment after E45 exposed the seam. Drop the first incomplete row, share the pixel origin between buffered and streaming decoders, retain packet offsets separately and preserve original captures for reanalysis. Keep user-facing orientation separate from native coordinates.

## D16 · 2026-12-14 · Preserve monitored white chart samples

Use a separate explicit command sharing the existing texture pulse. Record only after shutdown so disk I/O cannot delay the off command. This preserves ambient and illuminated frames at the cost of private disk space. Keep ordinary optics tests statistics only.

## D17 · 2026-12-14 · Separate exposure tests from display correction

Restrict the monitored chart to three previously observed texture exposures. Preserve the reference default and light timing. Offer optional offline per-channel preview scaling so the raw evidence remains comparable while hardware gain semantics and recovery remain unresolved.

## D18 · 2026-12-14 · Observe vendor calibration passively

Keep USB exclusive to EXStar during owner calibration. Compare private snapshots by hash and correlate logged readbacks with device-save messages. Do not restore mixed generations from the host cache. The observed baseline discrepancy makes timestamp-only selection unreliable.

## D19 · 2026-12-14 · Separate the live white balance query from camera activation

A plain status query must never silently start a camera when the device returns an error. Use an explicit ambient camera plan to issue the same query in-band, skipping exposure and gain setters. Preserve raw bytes. Live values can differ from the last EXStar calibration readback.

## D20 · Separate saved white data from transient gain trials

Use a fixed idle read for the E49 field, without a general storage interface. Treat each camera trigger restart as invalidating previous gain assumptions. Gate temporary live writes on the observed starting values and verify both application and restoration. Keep automatic application out of normal capture until other modes and units are characterized.

## D21 • Preserve failed controls and distinguish evidence

Keep fixed experimental profiles separate from production capture. E56 only recovered the manual baseline after a delayed second application. E57 sound ACKs and acoustic observations are separate facts. E58 sidecars validate an offline indexing concept before choosing a Rust recording format. No storage writer for calibration. Keep strict replay failures visible.

## D22 • Separate wireless association, application session and wired ownership

Measure each layer independently. E74 lost both service sockets before Windows lost association. E75 retained wireless selection after USB return. Check channel first, wait for idle, select wired only with Hub closed and Wi-Fi disconnected, then check health. Use local USB capture as the basement design baseline. A relay remains a proposal.

## D23 • Separate recorder policy from characterization

Keep native timestamps. Report texture jitter separately when IDs are consecutive. Leave existing diagnostic checks strict. A bounded writer can drop whole frames with explicit counters. Keep network sources independent of USB via Controls and Acquisition. See [scope](sdk-review.md).

## D24 • Preserve wireless JPEGs and use distinct session timing

A silent session closed in 5.508 s twice. Poll at one second when idle. Never reuse a failed session or silently restart capture. Use a five-second capture control timeout because camera stop took longer than 1.5 seconds. Preserve both streams and associate by native timestamps. No unverified transcoding to USB geometry.

## D25 • IMU coverage and asymmetric startup

Start IMU before cameras and stop it after camera acknowledgement. Require numeric clock coverage. Report an unmatched leading texture, preserve it and exclude it from pairs. No interior omissions allowed. See [E80](wireless-sensors.md).

## E81 • Native reads and scanner clocks

Keep USB and wireless codecs separate inside a common checksummed envelope. Preserve partial USB input and expose its length. Fail closed on queue overflow. Match by device ticks because control calls can buffer seconds of IMU reads. Validate physical timing separately during calibration.

## E82 • Use geometric anchor selection

A strict count of four large contours rejected a complete texture pattern in E82 C. Enumerate plausible anchor subsets with bounded candidate counts and require one full layout. Only use complete stationary views. Treat recovered pitch as provisional until independently measured. Use binary CCF as one generation and keep host and device metadata separate.

## E83 • Flexible coverage and deferred application

A strict ordered distance, first-frame tilt reference and extra hold rejected good captures during E83 C. Use disjoint bands in any order within each orientation and the median flat reference. Preserve every measured site requirement and final diversity checks. Retain CSVs for verified continuation. Separate the candidate solver from the device and keep vendor calibration untouched. Only the attended ambient guide supports an explicit open-ended session. No illumination or other experiment inherits it.

## E84 • Free-order sweeps

Allow free tilt order and independent rings with overlapping depth bands per arm. The owner found the first compass-only variant confusing. Preserve the full 120-site gate and final geometry checks.

## E85 • Guide feedback

E22 health traffic can induce a busy interval. Sample only after idle and ownership checks, on the same handle, before imaging. Keep the stopped sample and shutdown verification. Use a separate supervised white check pending evidence of detector improvement.

## E86 · [Steady white](steady-white.md)

Offer steady white explicitly to maintain visible contrast through tracking gaps. Leave ambient as default and keep FAST because older images scored better with it.

## E87 · [Partial boards](partial-board.md)

Accept distributed measured subsets to avoid losing a pose over edge clipping. Keep all ID slots, ignore missing residuals and reject weak geometry. Keep FAST after holdout regression.

## E88 · [Full-board calibration](calibration-ux.md)

Owner requires the full board in every camera. Supersede E87 partial acceptance. Keep guidance and defer UX redesign to scan app integration.

## E89 · [DepthLab Studio](studio.md)

Start app development using FAST and skip further calibration trials. Preserve 40 markers per camera. E86 geometry is close enough for development. See the comparison in the linked handoff.

## E90 · [Stationary stereo](stereo.md)

Start with single-pair CPU matching to test geometry offline. Use the verified bounded optical trial for new captures. Keep wireless geometry, motion and surface fusion separate.

## E91 - First supervised Studio IR scan

Keep the single view with the most accepted matches for the first export. Scores were similar across all seven. Preserve raw data for later analysis of foreground loss. Avoid interpolating missing surfaces or inferring dimensional accuracy from point count.

## E92–93 · [Stationary and live depth](live-depth.md)

E92 adds a slanted window after widening alone failed on the slope. Keep measured samples and use stationary consensus only for fixed scenes. E93 trades vertical preview resolution for latency. Keep recording and preview distinct. One supervised IR pulse uses the verified optics envelope. A held cloud must be marked to avoid suggesting tracking.

## E94-95 - [IR Rapid](rapid.md)

Use the measured 25 ms period with a bounded four-second IR window. Keep recording and rapid preview separate. Queue depth three absorbed short host delays at 90 Hz offline. No unsupported frame period writes.


## E96-97 - [Tracked mesh](tracked-mesh.md)

Keep the verified hardware rate. Preserve raw inputs before mesh generation. Use geometric tracking with independent IMU comparison and no automatic surface completion.


## E98-E100

Move preparation before Scan and avoid loading a large recording at launch. Require white fill alongside IR for mapping, retaining dark reference frames for response checks. Keep unobserved surfaces open. See [volume projects](volume.md).


## E101

Skip mesh building on pause. Keep spatial references but discard velocity across takes. Damped prediction initializes the geometric fit after a short gap. Full velocity failed on the second injected outage. See [scan sessions](volume.md).


## E102

Merge preview cells at saturation so new views remain visible. Keep the original reconstruction resolution and input untouched. Show unregistered depth while searching. See [E102](volume.md).

## E103 � Check geometry alongside tracking

Use bounded inverse fourth-power range weighting on point-to-plane constraints because depth uncertainty grows with range. Reduce silhouette weight from 0.22 to 0.04 as holes and changing occlusion can appear as motion. Keep full measured keyframes after volume correction. An experimental first-reference correction with raw refresh accepted 478 frames but inflated the fitted foreground diameter to 86.82. Rejected. No known object dimension enters tracking. Preserve unknown surface regions. A fixed inverse depth display ramp and calibrated projection replace automatic angled framing during scanning. Keep nominal budgets and avoid unsupported texture rate changes.

## E104 - Separate live and final stereo workloads

Keep extra disparity hypotheses offline to protect frame deadlines. Verify every ICP solution using a separate set of depth rays spread over at least three image tiles. Require at least 40 agreeing rays, and half of compared rays within two native depth units. This guards against some false alignments but cannot guarantee global consistency. Use a nearest-ray vote instead of first-arrival TSDF integration. This adds eight bytes per allocated sample. Average adjacent triangle normals for shading without moving vertices or filling unseen holes.

## E106 - Keep scale independent of dense reconstruction

Retain factory calibration and use the user-approved 32 mm pitch only for evaluation. Avoid global rescaling from a curved can fit. Test higher native stereo sampling separately from smaller voxels and use an independent fine-detail target before claiming a resolution.

## E107 - D10.6 through D10.8 native detail

Keep native stereo and fine fusion optional and offline. A full Test A pass takes about 20 seconds before export and finer sampling reduced coverage. Reuse accepted poses so comparisons isolate reconstruction from tracking changes. Keep gaps visible. Distinguish sampling, cylinder residuals, step height and stripe resolution. Do not rescale data to a nominal can or claim 0.1 physical resolution.

## E108 - Experimental 50 µm grid

Keep 0.25 as the Studio default and expose 0.05 only as an experimental choice. Simply halving the grid also halved the physical observation band, creating many apparent secondary surfaces on the can. Preserve the 0.1 noise scale and require repeated support for finer grids. Accept a small loss of coverage. Changes to this path do not affect live acquisition.

## E109 - Offline pose and subpixel refinement

Keep global correction, loop constraints and adaptive depth fusion opt-in. Different sweeps still disagree and reducing scatter can discard useful coverage. Score poses on separate rays and guard visibility. Keep loose marker odometry separate until movement is verified. Preserve strict board rules and never overwrite calibration.

## E110 - Ambient marker movement and recovery

Retain five-inlier minimum. Use a fixed anchor for the windowed test and recover via unique geometry after stale predictions. Bound SVD iterations and use the proper orthogonal rotation directly after an ambiguous symmetric fixture stalled the first test. Preserve full-frame and rolling-reference operation separately.

## E111 - Marker assist

Keep assistance opt-in. Anchor Rapid to measured geometry before using marker-only recovery. Preserve geometry when constraints disagree. Never fuse a prediction. Keep the fixed landmark set per take until a physical comparison validates identities across pauses. Sample every fourth pair live and use all eligible pairs offline.

## E112 · Test B

Keep the marker-only comparison separate from normal hybrid tracking. Fixed markers exposed tangential slip despite geometry acceptance. A high count of accepted frames cannot validate the map. Preserve both outputs and compare the same supported views. Avoid switching directly between divergent coordinate frames on a conflict.

## E113 · Adaptive tracking and tabletop replay

Separate geometry from accepted fusion poses so marker corrections cannot hide disagreement with the baseline. Use discrete confidence gates and retain the marker-free path. Do not silently enable the low-light layer on all scans. Its physical coverage gain is small. Keep independent full and object exports. Restrict the verification claim to saved replay and synthetic fixtures.

## E114 · Keep PCB sweep as a tracking regression

The confirmed recording gaps and pose gaps occurred on separate attempts. Replay the complete second take for dropout and false-depth work. Do not equate geometry acceptance with accuracy or tune scale to the reported board dimensions. Keep shadow optional given unchanged projected coverage here.

## E115 · D13 replay and recovery

Preserve initial marker decisions and make bracketed recovery auditable. Live recovery has a shorter horizon and cannot promote its own measurements to new anchors. Keep multi-view filtering optional because it removes legitimate coverage alongside false sheets. Do not report accuracy from mesh density. Restrict pair recovery to an observable complete gap in RapidFill. See recovery.md.

## E116 · D13.11 physical evaluation

Owner accepts current startup time and prioritizes 99.9% live tracking. Measure scheduled mapping slots, longest gap and accepted pose quality separately. Keep the physical failure as a regression. Investigate geometry relocalization from verified marker poses, reciprocal marker matching, and temporal rejection of spurious foreground depth before repeating a physical sweep.

## E117 · Keep acquisition failures visible

Use every scheduled slot to judge continuity, and score measured-pose coverage separately on usable frames. Return verified marker corrections to the surface tracker. Do not use an IMU-only or interpolated pose to improve the score. Preserve unfiltered meshes alongside multi-view exports because rejection costs real coverage. Keep the gyro timing unchanged until a common offset is demonstrated.

## E118 · D14.11 physical validation

Keep exposure limits unchanged. Time-based light shutdown can precede processing buffered frames. Direct timed scans use device slots with verified optical response to drain trailing data. Preserve preview, pause and stop behavior. Validate on hardware next.

## E119 - PCB inspection

Keep photo overlay separate from measured depth. Preserve holes. Match confidence alone overlaps heavily between PCB and suspected ghost. Use repeated support for preview without changing tracking input. Do not rescale from a nominal footprint or equate grid pitch with absolute accuracy.

## E120 - D16 PCB and STEP comparison

Use the supplied KiCad assembly as a nominal comparison. Do not fit scale, infer physical parts from unpopulated footprints, fill surfaces from CAD, or let nonrigid color registration change metric positions. The board substrate excludes the larger surrounding panel. Validate lateral alignment separately before claiming component accuracy.

## E121 - Markerless IR tracking

Keep surface tracking independent of both sticker detection and factory-board calibration. Use aligned gyro as a weak rotation prior after checking geometry. Never count an inertial extrapolation as a measurement. Prefer a 0.004 relative weight to 0.035 based on E118 replay. Preserve marker assist as a separate opt-in and compare after solving. Track scheduled availability, usable coverage, and pose disagreement separately. Do not advance the accuracy claim on the strength of coverage.

## E123 - D17.7 through D17.15

Retain independent depth validation and all nominal slots even when the active interval overlaps initial illumination settling. Preserve natural tracking as the default and offer Auto explicitly. Keep model refinement opt-in until return errors are measured on independent fixtures.

## E124 - D17.16 A and optional smooth mesh

Keep smoothing opt-in. Recovered alignment cannot explain artifacts present before the first loss. Strict multi-view filtering removes substantial box coverage. Do not silently fill holes. Tighten the first smoothing trial because the full scene upper tail got worse.

## E125 - D18 mesh quality and CAD verification

Keep quality replay and dense preview optional. The stricter reconstruction lost real surfaces. Use fixed original PCB registration, matching support, and protect coherent ridges even though smoothing across them improves flat-region scores. Keep CAD out of reconstruction. See [D18](d18.md).

## E126 - D19 sensor and view evidence

Keep review separate from removal. Pose optimization reduced conflicts from 4.28% to 3.38% on E124. Consensus deletion loses legitimate coverage. Flat priors and shallow local refits are opt-in because they can suppress true relief. Keep standard matching. See [D19](d19.md).

## E127 - D20 tracking and dimensions

Keep weak depth as tentative hints only in experimental replay. Sustained poses hid about 17 mm of visual disagreement at the end of E124. Retain the standard pose path until independent revisits and external measurements agree. Weighting reduced coverage and did not lower conflict rate. Do not apply it automatically. See [D20](d20.md).

## E128 - D21 revisit and dimensional checks

Keep sparse recovery and detailed retry as explicit replay experiments. Weak-depth recovery improved availability but local poses still drift. Refit extrinsics regressed held-out stereo spacing. Keep FAST and do not promote empirical gyro offsets. No automatic correction to live geometry. See [D21](d21.md).

## E129 - D22 drift and accuracy

Adopt gated same-pair stereo retries for markerless Rapid. Keep sparse recovery opt-in and the corrected preview reversible. Never silently promote its poses to Finish. Retain the existing subpixel matcher and finish defaults. Hold out whole view pairs from both detectors because same-edge data overlapped. A matched physical reference is still required for absolute accuracy. See [D22](d22.md).

## E130 - Physical validation and replay

Keep live and replay availability separate. Permit an offline diagnostic fit only on one uninterrupted measured span verified against Finish, preserving empty boundaries and the original project. Do not calibrate from silhouette bias or interpret roughness as accuracy. See [D22.11](d22-11.md).

## E131 - [EXStar detail](exstar-detail.md)

Keep the denser reconstruction optional. Retain physical gaps and track projected support separately from vertex count. The vendor cache is a reference only.

## E132 - [D23 performance and observations](d23.md)

Overlap readback with ordered poses using bounded channels. Only optional display work can be shed by the new stage. Preserve weak-normal observations with explicit validity. Retain hardware validation as a separate gate because replay baseline did not reproduce live overload.

## E133 - [D23 live validation](d23.md)

Accept availability on this sweep. Keep geometric consistency separate and preserve the original when closure validation fails.

## E134 - Keep native patch optional

Preserve real-time acquisition and automatic whole-scene Finish. Native replay increases local density but loses support on edges. Keep compact search experimental and omit depth offsets from exports due to worse held-out agreement.

## E135 - Optional HQ

Keep adaptive HQ and graph optimization separately selectable. Better local shield geometry and median revisit accuracy accompanied worse worst-case disagreement and reduced triangle coverage. Keep color independent of depth and never substitute nominal geometry. See [D24](d24.md).

## E136 · Keep sparse extraction optional

Use a separate Rust library so the field and topology can be tested with synthetic rays. Keep measurements separate from smoothing, color and CAD. Preserve the previous HQ path because projected coverage can rise while connectedness and local height fidelity fall. Keep the D25 plane experiments offline and D27 candidate plane data outside the scanner control path. See [E136](d25-27.md).

## E137 · D28

Keep the D28 local height patch separate from Studio. Frozen poses and shared grid axes let us compare methods. Export inferred transitions separately. See [E137](d28.md).

## [E138 · D29.1](d29.md)

Keep Shift and Arc independent to avoid blending incompatible poses. Preserve the supervised 30 s cap.

## E139 - [D29.2 through 12](d29.md)

Retain verified-view filtering and selective updates for experiments. Reject promotion of dense grids or the silhouette scale. The .05 mm pitch gave little extra relief. Keep inferred transitions separate.

## E140 - [D30](d30.md)

Keep inferred transitions display-only. Denser volumes improved some coverage but hurt small-component heights. Preserve existing Studio defaults and validate GPU costs through full reconstruction before promotion.

## E141 - [D31](d31.md)

Keep FAST and existing Studio defaults. Shared site offsets repeat across sessions but cannot certify board geometry. Nominal span validation rejected the new rig. Additional sampling and weighted fusion did not improve detail and median agreement together.

## E142 - [Active stereo research](reconstruction-research.md)

Evaluate geometric consistency and effective exposure before increasing mesh density. Test a confidence model before allowing learned surface corrections. Keep vendor meshes and design files evaluation-only and unsupported fill separate. Use independent physical dimensions and coverage to assess the proposed factor of two. Keep camera, Studio and recording defaults.

## E143 - [D32](d32.md)

Treat apparent projector centers as a local empirical model. A distant background can incorrectly enable the prior for an unrelated nearby object. Require neighboring confident anchors of comparable disparity. Keep phase correction off and FAST unchanged.

## E144 - [D33](d33.md)

Preserve original captures with separate inferred metadata. Exposure timing depends on mode and texture cadence changed in older logs. Keep the scheduler offline until transitions are verified and compare matched fixed exposures first.

## E145 - [D33 physical](d33-physical.md)

Use camera exposure changes only for explicit tests. The projected IR increment was almost constant while ambient light varied. No benefit demonstrated for routine bracketing. Keep Studio fixed and the original simulation reproducible. Check actual texture timing separately.

## E146 - [D34](d34.md)

Keep the new solver experimental. The moving replay improved tail repeatability at some cost to coverage. Stationary support fell substantially. Reject global phase compensation and retain the default ranking after recentering degraded real splits. Preserve opposite faces as separate charts. Retain coverage, repeat and external dimension checks side by side. Avoid rescaling to the CAD or confusing interpolation with captured data.

## E147 - [D35](d35.md)

Use common-image support for pose refinement. Preserve steep and narrow features during smoothing, even when broad smoothing improves split agreement. Keep the synthetic confidence and super-resolution experiments disabled after mixed or worse real results. Never force intersections from incompatible silhouettes. Keep sparse oblique patches and display interpolations out of measured fusion. Use an independent stepped reference before making any accuracy claim.

## E148 - [D36](d36.md)

Retain reciprocal stereo and separate depth layers for offline evaluation. Keep the combined campaign check stricter than the exploratory repeat export. Most new cells in that export have only one sweep behind them. Neural scores can rank evidence, but signed height updates degraded real disagreement. Wider averaging improved flat regions and reduced narrow relief. Do not change live settings or promote either solver on repeatability alone. A fitted plane removes offset and tilt, and CAD lacks the physical deviations of the actual board. Validate a blind step before claiming 0.05 mm or a win over EXStar.

## E149 - [D36.11](d36-physical.md)

Keep wide stereo as the baseline. With identical poses, separate bright and dark support improved outer-band coverage but lost repeatability. Keep the strict addition experiment separate and retain all baseline vertices. Reject a global scale or height correction inferred from one plastic adapter on an unmeasured support. Treat multi-camera contours as boundary evidence only. Shared shadows, missing sides and the need for a side visibility model make them unsuitable as ground truth. Preserve independent vendor point and mesh exports for comparison only.

## E150 - [Continuous USB scanning](continuous.md)

A scheduled two-minute test exposed the cost of restarting the tracker and rebuilding four times. Keep the same live map and one uncompressed recording across movement cues. Use the existing pause marker for the actual end, with a zero trailer budget reserved for continuous dual-light takes. This avoids changing finite profiles and lets old readers reject the new case. Check remaining space on the writer thread. Keep the raw file for future reconstruction. A failed take can still require recovery of a partial recording. Do not treat partial files, disconnected sweeps or simulated data as a verified continuous hardware result.

## E151 - [Continuous PCB replay](continuous-pcb.md)

Use the existing tracker and volume for cumulative checkpoint exports. Raise only the offline continuous voxel budget after the previous ceiling interrupted the physical take. Preserve the recorded resolution and keep the budget finite. Retain original data and display behavior. Visibility and vote filters remove genuine detail as well as scatter. A separate local rigid fit restores much of the component layout, but still depends on an anchor and a limited relief range. Keep both experiments out of live tracking.

## E152 - [Preserve original evidence while correcting drift](d37-38.md)

Keep point display budgets independent of full-resolution evidence. Weight distinct observations and use directional visibility to avoid deleting occluded surfaces. Correct a copy of the pose table offline so global revisits can inform earlier views without changing acquisition. Reject weak and conflicting links at scan level, withhold entire frame pairs and report the largest conflicts. Preserve original rows for control or lost frames. Keep both the relaxed motion prior and narrow stereo opt-in. The former improved a synthetic endpoint while worsening the largest observed board discrepancy. The latter recovered more reference relief with poorer repeatability. Use 0.10 mm locally as the practical comparison pitch. A fourfold triangle count did not establish extra accuracy. Do not replace standard Finish with a Python study or assume every surface has a single height.

## E153 - [Select by evidence and keep standard output](d39-40.md)

Reject inconsistent IR revisits before pose optimization. Retain the unfiltered metrics and allow coherent motion at fast transitions. Additional direct plane fitting regressed an independent visual check. Keep it outside Studio. Use up to 400 native views and 0.38 mm fine spacing for optional Finish. Doubling triangle count by shrinking pitch barely helped the comparison, while using more independent times recovered missing surfaces. The patch experiment improves some small features but reduces split repeatability. Neither the patch nor the reference mesh replaces measured regions. Keep the experimental job off by default because it needs Python, substantial temporary disk, minutes of processing and adequate synchronized observations.

## E154 / Exposure and full-detail review

Keep manual stereo exposure as the default. On a fixed target, increasing exposure changed image offset more than useful pattern contrast. Agreement-weighted blending reduced coverage. Keep Auto experimental. Enable full detail on eligible first takes by default because preview hides supported geometry. Retain standard as a quick result, comparison and fallback. Accept extra time, disk use and memory to hold both meshes. Report named stages because the steps have unequal costs. Tracking work paused at the owner's request. See [D41](d41.md).

## E155 / Solid orbit, explicit orientation and recoverable processing

Keep every retained triangle in motion. The old sampled-point shortcut exposed background through otherwise solid surfaces. GPU review uses a private 32-bit floating-point depth buffer, cleared on every draw. CPU fallback reduces moving raster resolution instead of removing occluders. Both use the same yaw and pitch convention. Mark rear views and provide Front from every review tool. A view change must never rewrite native coordinates. Use an asymmetric landmark and overlapping surfaces to catch sign and depth failures independently.

Keep trims per surface in bounded in-memory history and only export new files. This costs memory and requires exporting before leaving a mesh, but preserves the measurement reference. Limit heavy work to one reconstruction with cooperative cancellation. Keeping the standard result available and scratch files inspectable takes priority over immediate cancellation. Count standard pairs and weight detail stages independently. The previous one-step-per-operation estimate understated fusion time. See [workspace guide](ui.md).

## E156 / Retain measurements across independent passes

Use a folder of independent scans because the old recipe always replays raw takes and laser-line capture lacks an independent decoder. A processed layer gives a stable reference for a later acquisition even after the raw take is gone. Keep manual landmark seeding and a separate preview. Symmetric parts can give plausible results at the wrong rotation. Forbid scale and reflection in the solve. Preserve overlap in a new assembly and leave the source geometry intact. The tradeoffs are duplicated triangles, possible seams and the current viewer limit.

Make retirement explicit and per file. Removing frames permanently loses future reprocessing choices. Never purge a take automatically at Finish. Skip multi-take dependencies and unknown or incomplete recipes. Report the exact affected filename, bytes and retained surfaces. Confirm and revalidate before removal. Retain scratch data and project metadata. The developer workflow continues to treat the user's recordings as read-only. Only test removal using disposable synthetic captures. See [Home](home.md).

## E157 / Projects first and fixed reference semantics

Keep one normal acquisition path. Prepare explicitly, start with the scanner key, stop manually and reconstruct. Display elapsed time only. Remove duration presets, guided sweeps, validation modes and developer diagnostics from normal navigation. Keep scanner sounds enabled at launch and use no Windows alert fallback. Leave supervised factory calibration separate. Existing diagnostic tools remain offline or explicitly invoked. See [Studio](studio.md).

A fixed setup means an immutable survey. Dot stickers carry no optical IDs. A single center cannot resolve pose, and repetitive arrangements can fit incorrectly. Require an unambiguous five-center or stronger match and withhold uncertain frames. Never silently switch to relative tracking on loss. Keep unsurveyed Marker assist and Markerless as explicit choices. Store the survey inside each affected recipe so later project changes cannot reinterpret previous data. The 16-center limit bounds the current correspondence search.

A mesh edit is a separate reusable surface. Preserve originals and ask before discarding unsaved cuts. Keep raw recording removal behind the existing explicit review. No automatic culling. Review status and replay belong to the selected scan.

## E158 / Recover verified detail and move dense stereo to GPU

Preserve the original raw measurements, standard reconstruction and pose table. A low color-link count can be genuine, and lost poses previously inflated the denominator. Exclude untracked exposures and test the largest continuous tracked section before spending time on motion fitting. Initial limits are 72 tracked pairs and at least 60% of tracked coverage. Choose by length before computing residuals. Preserve the four-second constraint, training support and held-out checks. Label partial coverage permanently. Reject disconnected fragments when none dominates.

Use the existing wgpu stack in Rust for dense stereo. Correspondences can change compared with CPU SGBM. Retain the offline OpenCV reference for controlled comparisons. Keep sparse registration and verification in Python pending independent parity tests. Favor wall time and verified coverage over aggregate GPU occupancy. Reuse validated depths to retry only capacity failures at a documented larger voxel size. Exact CLI pitches stay exact. Scratch depth pairs are temporary. Keep recordings and completed meshes independent from detail job success.

## E159 / Preserve geometry while reducing elapsed time

Compare inputs, pose rows, held-out residuals, depth volume bytes and resulting meshes before promoting an optimization. Occupancy alone cannot measure reconstruction speed. The native warp must preserve interpolation and rounding before integer quantization. Keep a guarded CPU decision for near-threshold descriptor scores. Preserve OpenCV SIFT and SciPy refinement until replacements demonstrate equivalence. Split CPU edge enumeration, then sort before triangulating so thread scheduling does not determine vertex order.

Allow a larger edge budget when vote storage is small. Limit large layers using free memory. A failed capacity check may retry at a coarser pitch, while failed geometry checks still stop. Keep GPU volume integration behind an explicit opt-in because differences in rare surface decisions exceeded the requested tolerance. Keep acquisition overlap opt-in until a live benchmark includes drops, latency and stop behavior. Preserve all on-device controls and scanner protections.

Reprocessing creates another recorded layer, preserving trimmed copies and the recording. Keep left drag for selection in Trim, provide secondary drag and the cube for orbit, and reserve middle drag for pan. Consume both ends of a short drag even within one render frame. Explicitly isolate the worker's stdin when Studio has released its Windows console.

## E160 / Keep diagnostics independent of reconstruction

Printing the verification report can panic when the parent has closed stdout. Detaching a Windows console can also leave stale standard handle values that may be reused by unrelated files. Replace only the private console's handles before detaching and make human-readable progress best effort. Preserve the cause when a worker panics. Reserve scanner recovery guidance for actual capture failures.

## E161 / More passes, recoverable deletion and reusable markers

Continue from one recipe into a new cumulative version. Keep the selected scan, independent exports and any detail work. Preserve the tracking mode, survey, voxel size, distance and IMU settings. Show only the current pass in the live preview. Replay from the original recordings after stop, including the new pass. If a pass never locks, report that pass and offer an independent last-pass rebuild. Separate recordings can have identical camera ticks, so use causal assist decisions for multi-pass fusion. The detail and retrospective correction pipelines still expect one clock.

Use a project-local deletion flag for one layer. Deleting the original files could strand a later continuation or a different reprocess layer. Keep retention checks aware of every recipe, including deleted ones. Restore removes just the owned flag. Keep intentional storage retirement separate.

Allow marker maps to grow without a row or candidate-count limit. Bound the work spent searching ambiguous poses. Preserve the five-inlier minimum and distance checks. Fixed coordinates remain immutable. Export the saved positions and original IDs from the chosen source, including estimated marker-assist coordinates where available. Reimport always checks whether a layout is suitable as a fixed reference.

## E162 / Reclaim storage on scan deletion

Hiding a scan left the largest files on disk. Replace E161 soft deletion with explicit permanent removal after a size review. Count shared recordings once and keep them while any remaining recipe needs them. Give older hidden scans a separate restore, individual removal and confirmed batch cleanup path. Never silently migrate or purge them.

Use recognized generated names and remove only empty directories. Exports can live beside the reconstructed mesh, so deleting a directory tree could remove independent work. Unknown files stay where they are. Keep single-recording retirement separate for people retaining their finished meshes.

## E163 / Preserve measurement gates through brightness changes

Version the new mode so historical scans, continuations and assisted modes keep their prior settings. Keep the original bootstrap when supported. Using only normalized corner scores lost the return on the private regression, so normalization supplies a second feature set. Predictions initialize or reject measured solutions. They cannot fill unmeasured gaps. Avoid learning transient visual templates and permit a geometric match in the reverse direction when visibility changes. Reject conflicting anchor hypotheses.

Choose a like-for-like shutter for the final ambient comparison. Exposure changes can invalidate the original brightness comparison. Increasing tolerances would also mask a light that remained on. Keep both shutdown acknowledgments and the strict measured dark tail. Preserve a failed take and its diagnostics separately from playable captures.

## E164 / Recover on overlapping measured surfaces

The latest loss happened while the previous measured step still met the tracking bound but exceeded the translation predictor cutoff. Keep the predictor available across the accepted range. Retain the original fit and step bounds.

A scan can cover many sides before a tracking interruption. Protect distinct older viewpoints as well as recent poses and the origin. Search the accumulated geometry independently when local and appearance-based alignment fail. A rejected visual proposal previously displaced a better geometry hypothesis on the recorded return test. Keep weak visual proposals out of the geometry search. Use occupancy only for candidate ranking, verify the actual surface with independent rays and reject conflicting poses. Leave fusion paused when ambiguous. Accept the extra recovery work on loss to avoid changing the normal tracking path's frame budget.

Persist a new mode so replay and continuation remain reproducible. Keep the previous recording and outputs unchanged when comparing the new algorithm.

## E165 / Re-arm isolated pair tolerance in continuous capture

A lifetime limit of one missing stereo pair failed a long scan on the second isolated event even though 692 ordinary transitions separated them. Use a local loss rate for continuous RapidFill. Require 40 clean transitions before admitting another single missed exposure. One second at 40 Hz is a conservative engineering choice. Revisit it with more recordings. Preserve strict rejection of bursts, malformed packets, bad timestamps, individual-eye mismatches, repeated pixels and incomplete recordings. Keep existing timed trial rules and preserve independent checks for motion, exposure changes, illumination and shutdown.

Do not invent data to close an interrupted recording. A diagnostic PLY can use earlier complete stereo observations with unambiguous logged poses. Isolate this procedure from publication and normal project playback.

## E166 / Save usable measurements without inventing a successful stop

An actual interrupted scan can contain thousands of good pairs. Keep the original, pin a run of sequential blocks and require fresh validation on every read. Use separate recovery recipes. The application never silently resumes illumination after losing USB. Restart as a new overlapping take, with no assumed maximum one-frame movement across the interruption. Display source, preview and tracking counters independently.

A failed color pose graph should not invalidate measured stereo depth. Keep the original synchronization and independent correction checks. If they fail, require bidirectional depth agreement on the existing accepted poses and make the lack of color correction visible. If neither detail method is justified, retain the standard surface. Avoid presenting a large triangle count as evidence of dimensional accuracy.


## E167 / Preserve the standard layer and validate depth revisits

A finer lattice alone produced duplicate surfaces on the interrupted PCB replay. Permit a second layer from checked complete stereo pairs. Preserve the standard layer, original poses and capture. Restrict small rigid corrections to the independent depth finish, require out-of-fit sample improvement and screen foreground contradictions without filling gaps. Start recovered detail at 0.48 mm because the finer replay showed more sharp folds at similar coverage. Retain the primary color route on finalized sessions. See [E167 tradeoffs](e167.md).


## E168 / Success requires an extracted mesh

A worker exit code alone cannot guarantee usable geometry. Keep alternatives until extraction succeeds, then discard generated stereo intermediates. Never replace the primary surface or relax observation checks for completion. Prefer an explicitly labeled coarser layer on resource limits. Use only the trusted replay boundary for interrupted recordings.


## E169 / Validate work before reuse and preserve measured scale

Use bounded retries for known capacity limits and verified restarts at completed standard and depth stages. Keep prior versions intact. Select loops by reciprocal spatial evidence and accept only rigid corrections that improve held-out agreement. Keep real measurements at low weight under weak return. Reject the stronger attenuation and finer global grid because of lost coverage and folds. Confidence ranks local agreement and carries no calibrated error bound. [Measurements](e169.md).

## E170 / Separate display geometry from reusable measurements

Preserve camera-rate pose solving and raw recording priority. Accept sparse local detail progressively. Never substitute a display grid for the standard or finished mesh. Use an exact-input check for speculative integration, drop the prefix on any discrepancy, and keep recovered recordings on the verified cold path. Prefer the 0.38 mm live grid on the replay evidence. Reject provisional pose adjustment because median PCB agreement got worse. [Limits](e170.md).

## E171 / Markerless alignment warning

Keep the markerless alignment warning latched because a renewed local lock cannot validate previously fused observations. Require independent incoming views before warning. Continue recording and preserve all poses for later recovery. A single large correction still leaves measurable drift. See [E171](e171.md).

## E172 / Guarded markerless tracking

Keep local motion estimates separate from poses admitted to the visible map. A low plane residual can hide tangential motion. Prefer short gaps over repeated features when gyro, appearance or geometry conflict. Version the change in DLPROJECT8 so continuing an old scan does not silently change its coordinate history. A correction is causal and cannot repair all prior drift. See [E172](e172.md).

## E173 / Native surface matching

Replace the Python post-scan worker with in-process Rust so Studio can match and verify surfaces without a Python environment. Accept a different feature selection only under coverage and held-out checks. Weight smoothness by elapsed camera interval to avoid abrupt corrections between adjacent samples. Preserve stereo and standard fallbacks. See [E173](e173.md).

## E174 / Fixed-pitch reconstruction

Keep grid pitch independent from the physical depth scale for fixed-pitch experiments. A narrow band increased noise and holes in the same scene. Keep automatic defaults until multiple scenes show reliable quality. See [E174](e174.md).

## E175 / RAM-first recording and fine meshes

Prefer lossless compression and discardable derived matches over losing raw views that may be needed during recovery. Stop remains the automatic durability boundary. Keep an explicit disk option for crash recovery. Use measured memory headroom with a reserve and shrink batches before reducing quality. Keep Standard as default because the 0.20 mm trials still show missing edges. See [E175](e175.md).

## E176 / Separate the room cutoff from the hallway experiment

Keep a 3.4 m fusion cutoff. Stable passive stereo matches beyond 6 m coexist with sparse projected-light evidence. Avoid advancing on a lone plane. Keep mm outputs and the stock brightness guard. See [E176](e176.md).

## E177 / Keep visual density separate from registration

Expose every solvable ray for inspection, preserve the previous checked set and run its checks on the missing rows. Keep appearance controls and unverified geometry outside the tracker. A single viewpoint can look complete even with major disparity errors. See [E177](e177.md).

## E177 follow-up / Keep stationary IR subtraction offline

The projected pattern improves close coverage. Combining off and lit views added little in the hallway, dropped far returns and needs a static viewpoint. Keep the normal illuminated stereo workflow and validate far surfaces from another pose. See [IR comparison](e177-ir.md).

## E178 / Room acquisition and color review

Promote Room to a scan type with guarded startup and independent recovery from short, plane-induced interruptions. Keep uncertain frames out of the map. Prefer repeatable, checked complementary scanlines over the all-ray view. Offer real camera color independently of surface shading. On-demand projection adds one verified read to first use and requires keeping a small companion file. It preserves existing geometry, defers storage cost and avoids blocking the ordinary reconstruction. See [E178](e178.md).

## E179 / Room finish and measured sections

Keep live pose admission unchanged. Apply room graph corrections only after scoring unused depth patches. Restrict loop closure to nearby, well-constrained returns and keep the original trajectory on insufficient evidence or memory pressure. The cost is a post-scan fusion stage and a finite correction basin. Preserve gaps in suggested wall outlines. Repeated far rays may have systematic errors and remain contextual. See [E179](e179.md).

## E180 / 20 m Room trial

Extend measurement range separately from mesh range. At 20 m a tenth of a pixel of disparity error moves depth by about 0.6 m. Keep an explicit 5% upper search margin so the edge is not biased entirely toward short estimates. Preserve the original Room default and never insert untracked points into the map. See [E180](e180.md).

## E181 / Room light response

Retain the original response test and add a narrowly scoped alternative for dim Room starts. Require distributed, prompt contrast gains in both sensors and a fresh color response before any exposure increase. Keep the watchdog deadlines and check the dark tail for residual structure. Distinguish recovered geometry from a complete scan. See [evidence and reproduction](e181.md).

## E182 / Weak Room startup response

A fixed fractional increase rejected a real IR response in one eye at the dark offset. Compare each camera and tile against measured pre-light variation with absolute floors and denser spatial sampling. Keep the independent white check, joint coverage, timing and shutdown criteria. See [E182](e182.md).

## E183 / Moving Room views

Use overlapping bright surfaces to corroborate a moving view only after normal white verification and with recent structured IR in both eyes. Keep the last absolute reference fixed during supplemental checks. For noisy Room alignments, try a narrower fit and require agreement with the motion seed and held-out depths. Limit corrections from color landmarks on a continuous lock because a small rotation around a distant feature can shift the camera by centimeters. Leave measured motion and explicit recovery independent. See [E183](e183.md).

## E184 / Room tracking through a turn

After full startup, Room can retire white fill on verified stereo evidence and confirmed white shutdown. This keeps IR depth available during a dark turn at the cost of dimmer RGB. Use one distance-aware validation on Room retries to avoid a second fixed object gate. See [E184](e184.md).

## E185 / Room illumination and gravity

During Room sweeps, changing views can defeat brightness verification despite healthy camera delivery. Warn on weak image evidence after verified startup and keep stream timeouts, manual stop and shutdown checks. Use gravity and brightness in the viewer to keep the raw measurement frame and stored sensor values reproducible. See [E185](e185.md).

## E186 / Studio wireless scanning

Keep the saved direct AP and a private two-port route separate. Report radio quality only on the direct AP. Keep original JPEG packets and distinguish received gaps, processing latency and pose loss. Stop explicitly on communication loss. Never transfer control or resume lights automatically. See [E186](e186.md).

## E187 / Wi-Fi camera profiles

Prefer the 20 Hz full view by default. Offer 25 Hz cropped with 10 Hz live RGB on the PC. Keep the delivered JPEGs. Keep 30 and 40 Hz requests diagnostic because sustained stereo and RGB delivery failed in short tests. No automatic rate switching while illuminated. See [E187](e187.md).

## E188 / Room at 25 fps

Use the existing centered 25 Hz crop for new wireless Room sessions. Keep the wider 20 Hz choice available. Object continues to default to 20 Hz and USB Rapid is unchanged. No faster or experimental clock requests in the UI. Room uses a 3.4 m working distance for the mesh as the user walks.

For wireless Room, reserve additional depth samples to verify challenging fits. Keep a delayed image from vetoing a newer pose indefinitely. A fresh conflict still withholds geometry. Prioritize integration over republishing the entire growing mesh. Hold the map during a loss so raw depth cannot be mistaken for moved geometry. The timed walk replay still has an unresolved last turn and no verified loop closure. See [measurements](e188.md).

## E189 / Room tracking and point preview

Use gyro and color to propose motion on wireless Room. Confirm depth scale and overlapping measurements before publishing. Keep acceleration limited to tilt and residual gyro bias. A consistent turn does not establish position. Default Room to live points and let the operator select Mesh or RGB. [E189](e189.md) explains the range-dependent stereo check and tradeoffs.


## E190 / Room alignment

A flat wall can bound heading and distance but cannot identify lateral position. Anchor the remaining axes with stereo-verified color features. Require multiple confirmations and keep the original recording because filtering small disconnected surfaces can also remove genuine fragments. See [E190](e190.md).


## E191 / Room tracking and measured surfaces

Constrain the change to the 25 Hz crop after the new return policy degraded the tail of the full-field regression walk. Limit instantaneous map corrections and distribute confirmed visual disagreement over earlier poses on finalization. Preserve separately observed stereo points when triangle support is sparse. A noisy low patch can guide the slice height but cannot anchor a whole trajectory. [Evidence](e191.md).

## E192 / Room coverage investigation

Keep the installed E191 policy until weak frames can be handled without crop-edge matches. A strict mask alone caused early tracking loss. Do not increase raw sampling or switch to short-range laser alignment as a general solution to missing room surfaces. [Evidence](e192.md).

## E193 to E195 / Room coverage

Use Full view at 20 Hz by default on Wi-Fi and keep the 25 Hz crop as an option. Remove the crop signature at the input. Require measured agreement for depth fusion even when a wide visual track can update the camera. Keep distant observations out of the camera solver and inferred layout out of measurement and export. Track agreement on revisits alongside the number of poses. [Evidence](e195.md).

## E196 / Stationary wall observations

Retain the supervised blue-line diagnostic outside Studio. Independently fit each view, reject competing periodic matches and export only observed samples. A repeated wall can constrain orientation and normal distance while leaving three degrees of freedom unresolved. Require measured range and motion controls before changing Room registration. Evaluate stationary IR integration separately. [Evidence](e196.md).

## E197 and E198 / Keep recovery evidence separate from motion

Allow an established full-profile Room track to evaluate sparse observations. Keep the initial lock and spatial checks. Require agreement from independent views and depth for broad recovery. A more permissive vote caused metre-scale false alignment on the saved walk. Let measured visual revisits correct accumulated motion when the graph is well constrained. Never treat a projected stripe or dot as a fixed landmark. Keep the laser example offline and provisional labels out of the solver. Spend extra time on reconstruction and sample additional rows without changing the trajectory. [Decision evidence](e197-198.md).
