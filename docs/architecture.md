# Workspace architecture

Arrows point to dependencies. The CLI composes libraries.

~~~text
apps/cli (depthlab)
  ├── depthlab-exstar ──► depthlab-core
  ├── depthlab-render ──► depthlab-core
  └── depthlab-usb ─────► nusb + hidapi (Windows)
~~~

| Path | Responsibility | Verification |
| --- | --- | --- |
| apps/cli | Arguments, dispatch, output and bounded CSV monitoring (monitor.rs) | tests/replay.rs generates a project and checks audit, PNG, overwrite protection, invalid index and truncated file |
| crates/core | Frame dimensions, row-major f32 samples, validity | Frame shape invariants |
| crates/exstar | Metadata checks, segment offsets, sample decoding and audit | Partial final chunk, invalid values, E01 |
| crates/render | Percentile palette, texture averaging and create-new PNG output | CLI replay and E01 |
| crates/usb | Candidate selection, active configuration and endpoint inventory, explicit claim, bulk input counts (listen.rs) and Windows scanner HID counts (button.rs via hidapi), Windows fixed query client (status.rs), independent health.rs and keys.rs decoders and offline TX2 header audit (trace.rs), bounded active capture (live.rs) and borrowed luma slices (texture.rs) | E02, E04, E05, E11–E18, report and header fixtures |

The audit reuses a single raw buffer. Random access seeks directly to the requested frame. The XML reader is specialized for one observed layout. Keep file dimensions out of new source interfaces.

When a second source needs it, introduce a shared acquisition trait. Give calibration and projection a geometry library once a metric test exists. Tracking consumes observations independently of saving them. Keep a future GUI alongside the CLI for headless testing.

## Hardware diagnostics

The USB crate uses control.rs for internal fixed-operation ACK checks. live/pulse.rs owns the bounded light guard. indicator.rs and motion.rs have separate device experiments. inertial.rs handles saved motion records without Windows dependencies. planes.rs validates observed frame strides for both the texture API and CLI inspect command. The renderer exposes an experimental full-range color conversion. Scripts orchestrate independent CLI runs and check the link before triggering. Hardware outputs stay under local and are excluded from Git.

The Windows initialization module orchestrates idle polling, an in-memory live.rs probe, and a separate listen.rs observation after cleanup. The portable readiness module checks parsed planes for both the probe and offline verify-burst. See [initialization](initialization.md).

Track B uses camera.rs for fixed profiles, cooling diagnostics and per-stream summaries. The camera probe follows the shared Windows live path with serialized in-band status checks. The guard in scripts/Assert-DepthLabLink.ps1 is shared by Test-Camera and Test-Initialization. See [Track B](camera.md).

B1.4b adds a portable incremental decoder in stream.rs. The live USB reader queues 64 transfers of 256 KiB per input for these profiles. The queue absorbs short delays while a single loop services HID and validates each completed transfer. This keeps one owner of the device and avoids a second unbounded queue. A packet staging buffer and three previous planes are reused. Processing is synchronous and a slow consumer can exhaust queue headroom. No recording or downstream reconstruction is involved. Legacy burst validation remains separate.

The Windows optics module evaluates a single three-second buffered burst after shutdown. The live loop brackets a guarded pulse with ambient input and samples cooling during transfer. Test-MonitoredOptics.ps1 runs one mode per invocation.

B2 uses steps.rs for fixed settings and aggregate frame statistics, live.rs for transport, readiness.rs for strict timing, and Measure-CameraSteps.ps1 for offline joins by received byte offset. No raw images in step logs.

The offline color-frame CLI selects a texture plane by index. render/color.rs owns provisional UV conversion and optional preview normalization. The monitored white chart reuses camera profiles and the original optics guard.

B2.6 uses one fixed status.rs query for standalone and in-stream RGB reads. The white-balance steps plan shares the existing live.rs HID owner during ambient acquisition. It never opens a second device client during the stream.

B2.7 uses usb/white.rs for fixed-record decoding and a bounded live gain guard, status.rs for fixed HID reads and live.rs for timing and trigger control. steps.rs checks both sides of the intentional gap. Ordinary streaming checks stay strict.

E52–60 add CCF parsing to exstar, fixed firmware, calibration and cue operations to usb/status, timed ambient control to usb/steps and wrap checks to usb/inertial. Python scripts are offline experiments independent of the Rust runtime. See [verification](sdk-verification.md).

## SDK and recording

[Control and capture interfaces](sdk-review.md) live in depthlab-usb for now. The CLI consumes sdk::Controls and sdk::Acquisition. The recording module accepts packet callbacks from USB or another producer. DLFR playback requires no device. Keep future transport-specific network ownership outside the recorder.

## Direct scanner AP

The wifi module under depthlab-usb contains separate wire, capture, images and loopback relay modules. JPEGs have independent IDs and different geometry from USB. Use wifi::images::replay with a Read source and a callback. Keep network transport out of the JPEG parser.

## E81 • Sensor sessions

session owns the DLFR0002 disk queue, native stream demultiplexing, replay and per-view motion index. live and wifi::capture own device lifecycle. apps/cli/src/sensors.rs exports verified numeric tables. See [format](sessions.md).

## E82 • Factory board

core::board operates on grayscale planes. exstar::calibration owns cached camera transforms. usb::metadata validates fixed device fields. CLI board averages stationary planes and exports IDs. scripts/check-board.py provides an independent contour and projection check.

## E83 • Guided calibration

crates/calibration owns the board model, pose and joint fit, progress policy and offline CLI. apps/guide owns eframe presentation, simulation, bounded frame assembly, fit worker and CSV persistence. crates/core owns pixel detection and dim retries. usb::sdk::board_preview owns monitored ambient USB through the live stream. Keep display and nonlinear fitting off the acquisition thread. See [guide](guided-calibration.md).

## E84 • Free-order sweeps

Guide workers fit the latest two-frame window in parallel. A display-only masked fit uses measured IDs during dropouts. Full observations alone feed the limited candidate writer after idle.

## E85 • Guide feedback

The guide controls live USB through GuideControl. The acquisition thread alone sends cues and commands the bounded optional white pulse. apps/guide/src/quality.rs preserves originals and selects improved fits after shutdown. Use calibration-compare.py with --original after the session argument to omit retakes.

## E86 · [Steady white](steady-white.md)

GuideLight selects ambient, a board pulse or steady white. The UI sends a heartbeat. The USB loop owns the light lifetime and requests shutdown on completion or stale heartbeat.

## E87 · [Partial boards](partial-board.md)

The core detector refines ellipses and recovers IDs. The guide keeps a short pose prior and bounded private samples. Calibration owns mask validation, serialization and scoring.

## E88 · [Full-board calibration](calibration-ux.md)

The guide can track a partial grid for display. Shared calibration validation requires exactly 40 finite measured points per camera. This applies to saving, replacement, resume and fitting.

## E89 · [DepthLab Studio](studio.md)

apps/studio owns the desktop UI, capture guard and bounded review cache. Existing SDK owns USB acquisition, native recording and validation. The guide and CLI remain separate.

## E90 · [Stationary stereo](stereo.md)

crates/stereo owns rectification, correspondence, left-camera triangulation and PLY. Studio depth.rs reads native frames independently from the review cache. viewport.rs handles viewing and measurement.

## E92–93 · [Stationary and live depth](live-depth.md)

crates/stereo owns cached warp maps, dense matching, stationary agreement and DX12 compute. apps/studio/live.rs owns ID/tick pairing, bounded GPU delivery, stats and UI. crates/usb owns all HID and endpoint activity, health checks and cancellation. Keep processing off the USB thread.

## E94-95 - [IR Rapid](rapid.md)

Add a pipelined CPU warp worker and GPU slope pass. Studio tracks sensor rates separately from throughput. Stream validates sparse texture independently in rapid mode.


## E96-97 - [Tracked mesh](tracked-mesh.md)

USB recording uses the session writer alongside the live depth sink. Stereo owns pose estimation and fusion. Studio scan orchestrates verified replay and its viewport rasterizes indexed triangles.


## E98-E100

Studio owns project recipes and the live map. Stereo owns local registration and sparse volume fusion. USB owns trigger preparation, pause timing and optical checks. See [volume projects](volume.md).


## E101

ScanLimit selects a bounded active duration. Project stores a RAM-only preview checkpoint. The verified file and immutable recipe remain authoritative. See [scan sessions](volume.md).

## E103 � Live fusion and projection

Studio navigation owns path segments and the current depth inset. Stereo View maps native mesh coordinates through the rectification basis and inverse pose into upright scanner pixels. Orbit changes only display. Studio fusion runs a separate 2.5-unit TSDF worker behind a two-job nonblocking channel, sampling every third point on selected locked frames. It publishes after two integrations, then every fifth and at finish. The project can cache a volume for resume. The full rebuild reads verified recordings independently of preview backpressure.

## E104 - Detailed reconstruction

Live depth uses the existing two GPU passes in each direction. Studio scan rebuild requests five with Preview::detailed. Extra matches are evaluated only for unresolved pixels after the original passes, with tighter score and neighborhood thresholds. All passes run on the GPU. A per-voxel distance and current-frame vote allow a better ray from the same frame to replace an earlier vote. Normals are derived for display in Studio only.

## E107 - D10.6 through D10.8 native detail

Studio fine_panel owns an offline worker after single-take Finish. fine joins a verified Rapid replay with the pose CSV. Stereo native owns cached remapping, compute pipelines and bidirectional fields. fine_volume projects bounded GPU slabs and hands supported samples to CPU surface nets. detail_bench exercises these stages without a device. Live acquisition is unchanged.

## E109 - Offline pose and subpixel refinement

Studio optimize validates the recording against the pose table and builds keyframes. stereo tracking/graph uses existing ICP and optimizes the trajectory. Studio marker_track produces an independent pose table using stereo markers and the core ring detector. Fine crop can run optimize and adaptive GPU fusion in sequence. See [D11](refinement.md).

## E110 - Ambient marker movement and recovery

stereo marker_windows proposes local windows for the existing annulus detector. Stereo markers owns rigid recovery. Studio marker_track chooses the search and anchor modes. Motion prompts wrap existing CLI telemetry. Plotting uses verified exported tables offline.

## E111 - Marker assist

The stereo hybrid module owns measured poses, bounded gyro predictions and joint refinement. Studio hybrid owns read-only replay and evidence tables. Live consumes matched pairs, updates the active tracker and annotates its depth inset. Scan independently reconstructs the single-take volume after an accepted pose table change. See [hybrid](hybrid.md).

## E112 · Test B

Studio scan shares single-take integration between Finish, marker-only diagnostic and explicit pose table replay. Hybrid clears geometry estimates for the independent marker solve. See [Test B](hybrid.md#e112--test-b).

## E113 · Adaptive tracking and tabletop replay

The stereo crate owns ellipse detection, reference constraints, the Assist state machine, shader and tabletop clustering. Studio runs one geometry tracker as an independent baseline and passes only the measured, accepted output to live fusion. The reviewed geometry table feeds the equivalent offline policy. See [D12](adaptive.md).

## E115 · D13 replay and recovery

The stereo bridge owns correspondence, relative gyro and geometry checks and bounded recovery. Studio recover.rs validates paired recording and Finish tables. Volume filters voxel votes and Fine transforms an optional local plane. USB stream and timeline independently check complete-pair omissions. See [recovery](recovery.md).

## E116 · D13.11 physical evaluation

Studio buffers per-frame live pose, match count, conflict and short-recovery indicators alongside timing. Extended CSV is written after acquisition. scripts/score-tracking.py uses the no-preview 30-second RapidFill schedule and validates IDs and ticks across stages.

## D14 · Measured pose feedback

Studio live.rs and single-take scan.rs call stereo/hybrid::navigate::Navigator with borrowed rectified planes. It owns Assist and a temporal stereo patch bank. Accepted observations feed Tracker::anchor. Studio trajectory.rs journals the depth solution before correction and separately publishes the measured trajectory. Visibility checks use separated depth images only during offline mesh extraction. See d14.md for thresholds and evidence boundaries.

## E118 · D14.11 physical validation

Studio timed_pair uses wrapping stereo frame IDs and a fixed 40 Hz schedule for direct RapidFill. The worker may process buffered measurements after stage 5 with confirmed illumination response. Pause disables tail processing and cancellation suppresses acceptance. No transport changes.

## E119 - PCB inspection

Native fractional stereo and reverse verification feed the fine volume. The optional relief extractor pools crossings across slabs in a bounded XY array. Studio owns ROI and stride. A photo sidecar uses one synchronized raw packet with rig projection. Only the independent live fusion worker uses the preview vote policy. See [D15](d15.md).

## E120 - D16 PCB and STEP comparison

The Rust photo_stack module verifies the recording and exports synchronized raw NV12, planar lookup maps and reference eyes. Numerical tools under scripts perform bounded tile orchestration, analysis-only optical flow, CAD comparison and local packaging. Stripe detection is offline and requires externally matched windows. No capture changes.

## E121 - Markerless IR tracking

Rapid markerless live and rebuild share Tracker::markerless. Zero estimates take-local angular bias from at least two consistent quiet preroll windows. A steady slow rotation can mimic bias. Missing or noisy windows disable zeroing and unsupported intervals omit the gyro prior. No device writes. Use a damped translation prediction, adapt normal support, refresh references earlier and retry geometry on failed inertial seeding. Finish uses the live stereo configuration for Rapid poses and computes detailed points separately for fusion. This costs an extra stereo pass and avoids feeding the evolving volume back into only one solver. Marker-assisted refinement remains single-take.

## E123 - D17.7 through D17.15

Live and rebuild use Tracker::natural for markerless Rapid. See tracking/natural.rs for the bounded feature archive and measured recovery, patches.rs for two-eye patch flow, tracking/model.rs for earlier-surface alignment and tracking/graph.rs for loop refinement. Synthetic dropout is replay only. No capture protocol changes.

## E124 - D17.16 A and optional smooth mesh

crates/stereo/src/surface.rs projects bounded vertex changes onto original normals over a two-ring neighborhood. Lock sharp or open edges and non-manifold edges, limit motion to a quarter voxel and local edge limits, revert collapsed or inverted faces. apps/studio/src/fair.rs saves a separate copy and PNG from the original viewpoint.

## E125 - D18 mesh quality and CAD verification

Stereo quality estimates per-ray support, volume accumulates robust weights and frozen stores supported distances for extraction. Studio fusion remains independent of tracking. The offline Python relief finisher consumes only a tiled mesh and plane. CAD enters in separate scoring scripts. See [D18](d18.md).

## E126 - D19 sensor and view evidence

Stereo evidence reprojects native mesh vertices into separated depth maps. Patch applies only an explicit bounded plane prior. Native exports per-ray measurements via Studio samples. Python separates local registration from scoring and rigid photo datums. No CAD or RGB in the reconstruction solver. See [D19](d19.md).

## E127 - D20 tracking and dimensions

Live and Finish share the conservative tracker. Studio replay adds optional blocking complete playback and a separate experimental sparse solver. The preview worker samples the existing TSDF before updates. Offline observations exports synchronized texture and depth for RGB links and visual graph verification. Adaptive fusion receives real left sensor data. See [D20](d20.md).

## E128 - D21 revisit and dimensional checks

Rust stereo landmarks support offline links and a bounded Studio background revisit worker. Metrology measures selected parallel patches. The offline robust loop optimizer and transfer checks are Python. See [D21](d21.md).

## E129 - D22 drift and accuracy

A bounded motion channel separates USB samples from readers. Studio uses per-take gyro zero, common detailed retry gates and an optional markerless recovery recipe. The RGB-D monitor integrates corrected keyframes in an independent preview volume. Native closure uses left rigid increments and training-only robust weighting. See [D22](d22.md) for gates, replay commands and limitations.

## E132 - [D23 performance and observations](d23.md)

Studio live splits rectification, stereo readback, ordered tracking, coverage and TSDF. Pressure replay uses the same workers. Stereo oriented derives camera-facing normals in native coordinates. Studio archive writes unmerged per-frame measurements for offline reuse.

## Offline patch analysis

Studio --oriented-detail selects a separate native GPU entry before replay. Both archive modes feed scripts/finish-patch.py through the same versioned PLY. This offline analysis has no access to the scanner or live tracker and writes a separate partial surface. See docs/d23.md.

## D24 offline geometry

The opt-in Studio Fine crop path calls Native::use_layers. Two compute passes reuse the field before binocular refinement. GPU fusion stores visibility conflicts beside phase coverage. Mesh::fair_protected takes optional image pins for a separate export. External holdout analysis reads immutable products. See [D24](d24.md).

## E136 · Offline surface reconstruction

Studio fine.rs adapts native depth to depthlab-reconstruction. This library owns only local surfels, sparse node evidence, dual extraction and topology. It depends on nalgebra and has no device, file, renderer or vendor dependencies. Studio handles color, output, support maps and display. rays.rs exports rectified data separately for offline experiments. See [E136](d25-27.md).

## E137 · D28

The [offline D28 scripts](d28.md) consume DLRAYS01. Reference alignment and CAD evaluation are downstream only. Standalone reconstruction requires NumPy and OpenCV. Rigid alignment requires SciPy.

## E140 - [D30](d30.md)

Offline D30 Python experiments feed a standalone Rust DX12 scorer in crates/stereo/examples/sweep30.rs. Private D30TEST1 inputs carry 16 float32 header values per frame (row-major pose, baseline and padding) followed by rectified left/right 1264 x 1536 pairs of float32 normalized residual and weight. Output is 54 x 720 x 720 interleaved score and denominator float32. No CLI, Studio, firmware or recording format change.

## E141 - [D31](d31.md)

Host-only offline D31 experiments consume full three-camera CSV observations and saved ray caches. The DX12 example uses the last three reserved frame parameters as optional pitch and XY origin. Zero pitch retains D30 lookup rounding. The CPU alternates pose updates with GPU scoring. No live or calibration file format changes.

## E143 - [D32](d32.md)

apps/cli exposes the existing fixed monitored optics::ir_pair_burst through an explicit flag. scripts/plane32.py validates paired native images, rays32 and pattern32 model angular structure, optical32 measures signal and phase, match32 and transfer32 evaluate replay. No new device protocol.

## E144 - [D33](d33.md)

Offline modules separate exposure metadata inference (timing33), synthetic image formation (scene33), weighted world-coordinate stereo fusion (hdr33), fixed replay (replay33), comparison and local reporting (bench33 and report33). No change to the session format or Studio.

## E145 - [D33 physical](d33-physical.md)

The CLI selects a fixed monitored IR profile or a separate rapid timing probe in crates/usb. The probe uses the existing timed stream, cooling, optical and stop guards. The consumer retains whole packets with bounded memory and logs the completed pair count. physical33 infers response after capture. motion33 estimates poses from a supporting plane and texture.

## E146 - [D34](d34.md)

Offline metric patches and two-eye visibility live in patch34. match34 ranks alternatives, optics34 validates phase and angular terms, bundle34 solves coupled pose corrections and rebuild34 replays archived rays. dense34 and finish34 register and reconstruct the new bracket with the existing Rust DX12 sweep. gauge34, align34, combined34 and view34 separate dimension checks, rigid registration, cross-session fusion and visualization. Studio defaults and file formats are unchanged.

## E147 - [D35](d35.md)

Offline D35 modules separate photometry (light35, contrast35), edge fitting (silhouette35), pose correction (wide35, drift35, split35), oblique normals (walls35), DX12 cost grouping (groups35), stereo alternatives (peaks35, sheets35), learned scoring (learn35), finite sampling (sampling35), local fits and exports (precision35, finish35), and verification (test35, reference35, audit35). No SDK or live dependency changes.

## E148 - [D36](d36.md)

Offline scripts stereo36, visibility36 and cloud36 produce camera-space samples with correspondence features. normals36 updates poses against older local tangents. volume36 forms a 3D field and two depth hypotheses per column. fusion36 keeps session support separate from model agreement. direct36 and repeat36 operate on the moving crop with archived poses. scene36, bench36 and relief36 provide procedural truth. neural36 trains on these synthetic features alone. flat36 tests archived plane signals. controls36 reads local logs only. audit36 and test36 check exports and hardware-free fixtures. There is no new Rust runtime dependency.

preserve36 derives the preferred moving export from the separate repeat36 result and the original D35 per-block masks. The held comparison never votes on coordinates within the opposite block.

## E149 - [D36.11](d36-physical.md)

Offline reference3611 and sweep3611 fit measured face charts and optical contours on read-only stationary and moving captures. stereo36 adds an optional two-class support mode, off by default. step3611 aggregates one vote per view per bin and emits open patch meshes. paired3611 holds poses fixed across variants. hub3611 validates and crops this independent ASC/PLY pair. compare3611 uses a triangle depth buffer for coverage, view3611 explains shadow selection and test3611 provides synthetic cases. No new Rust or capture dependency.

## E150 - [Continuous USB scanning](continuous.md)

ScanLimit::UntilStop selects the recorded RapidFill path. The optional timer, Scan key, Space and storage reserve request the same measured stop. The USB owner handles both lights, the dark tail and sensor shutdown. The bounded disk worker publishes free space and syncs data. DLFR replay indexes with a rolling IMU window. Studio stores a recipe beside the verified take, keeps a bounded thumbnail cache with native ordinals and defers the expensive offline mesh until Finish. See the report for resource bounds.

## E151 - [Continuous PCB replay](continuous-pcb.md)

Studio --mesh-stages uses sensor ticks for cumulative single-take markerless exports. --coverage-audit reuses Coverage::samples to record pre-thinning world points at nominal display cadence. DLCOVER1 is a private diagnostic stream with little-endian u32 id, tick, count and count XYZ float32 triples per view. Three zero words mark successful completion. Python support151 and visibility151 measure repeat observations and cross-view depth agreement. register151, patch151 and compare151 operate offline on a rectified patch cache and existing poses.

## E152 - [Supported display and offline correction](d37-38.md)

The tracking coverage module is a bounded, confidence-weighted display cache. Studio keeps its worker separate from pose estimation and the volume. --point-replay runs that same cache against an existing trace. --rgbd streams selected color images to the output directory and publishes the verified manifest after replay. --mesh-poses and adaptive replay can use the continuous volume budget for long traces. scripts/pipeline38.py coordinates fresh offline outputs. links38 and stereo38 attach positions to features, graph38 and joint38 solve rigid corrections, align38 and fuse38 register and integrate local stereo samples. narrow38 provides the reciprocal comparison. audit38 and drift38 are separate scoring tools with access to private comparison data. No capture format or firmware changes.

## E153 - [Verified replay and volume](d39-40.md)

Studio keeps the normal reconstruction in scan.rs and calls detail.rs only on explicit offline single-take markerless Finish. The standard path has no Python dependency. The worker launches pipeline40.py with the current Studio executable and typed filesystem arguments. --rgbd-motion exports verified motion and RGB-D in one replay. --rays supplies rectified pairs. verify39 checks reciprocal dense overlap and color conflicts, gyro39 brackets device motion and bundle39 eliminates shared landmarks. maps40 writes DLVOL040 with little-endian u32 count and resolution multiplier, then a row-major 3 x 4 world-to-rectified camera matrix and 768 x 632 times the multiplier on both axes per view, all f32. Zero depth means no measurement. volume/detail.rs validates, activates sparse blocks, integrates votes and extracts one mesh. Its output uses native left-camera mm. The separate cue39, stereo39 and fuse38 local chart path uses local mm. adapter40 and report40 use private evaluation fixtures only.

## E154 / Capture controls and mesh review

The USB owner polls key edges in the armed and active phases. crates/usb/src/exposure.rs owns bounded per-session exposure state with an optional stereo meter. Only RapidFill recording after optical validation passes requests to the existing stereo exposure report. The UI cannot send HID directly. The DLFR schema, pose solver and projector settings are unchanged.

Studio runs standard fusion on a worker with a progress callback. Its optional detail worker uses pipeline40 stage.txt milestones and build.log, then renames a completed partial file to scene.ply. The live panel swaps results while keeping the viewpoint and separate picks. meshes.rs loads saved pairs asynchronously through the restricted viewer parser in fair.rs. D41 analysis remains outside the production reconstruction path.

## E155 / Studio review and processing

See [UI1 through UI8](ui.md). workspace.rs owns navigation and gates capture access. catalog.rs indexes local artifacts. session::free_space exposes the existing filesystem query without device access. sensors.rs produces bounded samples with a nonblocking handoff. live.rs still owns acquisition and delegates progress and cancellation requests to processing.rs. detail.rs polls its subprocess and requests cancellation through a marker in that build's private output. pipeline40.py checks for it between stages.

viewport.rs retains the CPU camera and fallback. workbench.rs owns per-surface view, edits and picks for saved GPU review. mesh_gpu.rs caches indexed geometry and face state in the current GL context. mesh_target.rs isolates color and depth from the egui surface. geometry_tools.rs shares the camera transform for nearest intersections, regions and sections. mesh_export.rs writes an immutable snapshot to a new file. The original poses, tracking, fusion, calibration and recording format are unchanged.

## E156 / Projects and independent surfaces

[Home](home.md) is entered by default except for explicit startup actions. home.rs dispatches UI actions, shelf.rs indexes loose recipes and immediate project folders, and station.rs runs user-initiated checks and delegates to the existing calibration script. Device ownership remains exclusive. A named folder has a .dlspace marker. Recipe formats 1 through 4 and DLFR remain unchanged.

layers.rs imports binary STL or supported PLY, recording acquisition type in the new filename. alignment.rs uses the GPU workbench for correspondence selection and preview. registration.rs solves a proper rigid transform and refines on bounded nearest-vertex samples. The assembly stores both triangle sets in reference space with a text transform report. These paths require no poses, recordings, vendor application or new calibration. retention.rs independently reviews regular local files and every referencing recipe before the user can retire one capture. Raw sessions cannot rebuild from a saved surface.

## E157 / Project workspace and surveyed references

workspace.rs coordinates the project, acquisition or replay and one mesh viewer. It gates departure on active operations and both versions of a surface. Home indexes named folders separately from loose recipes. Entries use an optional title.txt sidecar. Each scan keeps its own folder-local recording, recipe and derivative names. Project saves use an exclusive new Edit-*.ply beside the scan, including for detail meshes from a nested directory. Geometry saves compare removed-face masks on edits and completion. Selection changes alone do not dirty a copy. Full mesh review frames the actual bounds. The raw preview retains percentile framing.

anchors.rs imports a measured layout into a named project. project.rs embeds a snapshot in DLPROJECT5, preserving versions 1 through 4 and DLFR. A surveyed recipe explicitly separates fixed tracking from relative modes. The camera pose is solved against that layout for each usable pair in both live.rs and scan.rs. Missing or ambiguous fits stay out of the volume. Fixed meshes use the world coordinates directly. Relative reconstructions retain their existing output transform. Playback takes a single recipe or a recording. Use a recipe to test the saved mode.

The Studio tracker publishes stable transitions through a coalescing atomic slot on the active DepthControl. The existing rapid-fill USB owner services the request after optical confirmation, only when a higher priority exposure, stop or pause is absent. It uses the established scanner sound packets and a minimum 800 ms gap. Replay never opens this path. The CLI and calibration guide keep separate hardware entry points.

## E158 / Offline stereo throughput

See [GPU detail](dense-stereo.md). The eligible standard rebuild pipelines pose estimation, GPU stereo and single-writer volume integration through bounded channels in rebuild.rs. The original replay thread owns pose decisions and row order. Each stage propagates errors to its owner. No worker participates in capture.

For detail, observations.rs and rays.rs read the recording together. The Studio --stereo-depth command consumes DLRAYS01 independently of Python. crates/stereo/src/dense.rs owns the wgpu pipelines and reusable buffers. dense.wgsl implements two-scale bidirectional patch correlation and subpixel verification. scripts/dense158.py memory maps DLMATCH1. The same depth results support held-out tests and native DLVOL040 serialization. pipeline40.py remains responsible for scheduling, coverage selection and feature links. detail.rs controls cancellation, surface capacity retries and publication. Optional partial.txt and pitch.txt sidecars distinguish coverage and spacing without changing recipe or recording formats.

## E159 / Reconstruction and editor

[Pipeline ownership and validation](e159.md). session/stream.rs handles ordered checked playback. Standard rebuild.rs prepares stereo clouds through a bounded channel, leaving the tracker, acceptance and commit order on one thread. For detail, observations.rs drives the same checked timeline. dense.rs uses a persistent GPU warp, matcher and readback buffers, producing DLPYRA01 and temporary DLMATCH1. The input pass for motion and Rapid coverage is still required before standard reconstruction.

features159.py sends detected corners and raw descriptors through the release binary's bounded native workers. pairs.rs lifts stable infrared landmarks and matches descriptors on the GPU. trajectory.rs solves the anchored graph. Python applies correspondence, holdout and sensor checks and runs final inertial refinement. The verified DLVOL040 volume passes back to Rust for tile selection, reference voting, parallel edge extraction and deterministic triangulation. See dense-stereo.md for the legacy input commands.

Capture can optionally submit accepted pairs to precompute.rs through a lossy one-slot channel. This queue owns no device, controls or pose decisions. Job-local checksummed results can only replace exact calculations inside the offline pass. The offline recording remains authoritative. UI mesh_input.rs owns ordered drags independently of redraw rate. view_cube.rs projects the same rotation as the depth-tested viewer. workspace.rs resolves a recorded layer's project recipe before delegating to a fresh offline job.

## E160 / Studio worker diagnostics

The Windows GUI redirects console-backed standard handles to process-lifetime NUL handles before releasing its private console. Other callers retain their streams. The console module uses fallible writes for optional diagnostics. The mesh and pose writers, verification and machine-readable worker protocols keep their checked results. The live job monitor includes the last reported stage and any string panic payload in its existing status and history. Nested pose, stereo and volume work preserves panic reasons at thread joins.

## E161 / Project versions, deletion and marker references

Home routes a project row to the continuation setup or the marker CSV preview. The viewer shares the same continuation path. Setup snapshots the recipe and rechecks scope, settings and sources before normal readiness. Live appends the newly recorded take to that in-memory recipe. Finish retains the tracker and volume across passes. Assisted tracking carries just the measured marker positions across the sensor clock boundary, clearing motion, patch and pending observation state. The multi-pass pose table is ordered by take and includes its index. The final measured map uses the existing poses.landmarks.csv convention.

The shelf and alignment picker honor a validated sibling .dltrash flag. Only direct project recipes and standalone PLY layers are eligible. The storage dependency walk can still see the recipes. Deleting and restoring a layer never rewrites recordings or meshes.

Large marker lookup uses sorted positions and triangle distance checks to propose poses. The small-map matcher remains available up to 16 centers. Larger views use up to twelve seed selections and 8,192 candidate trials, with support measured against the full set. Excessive ambiguity declines a lock. These are computational bounds, independent of map size. Survey parsing checks cell neighbors for the 6 mm separation rule. Marker export writes a new CSV in millimeters, using either the embedded survey, saved project setup or ordered assist map.

## E162 / Project file ownership

Home reviews deletion and applies confirmation on background workers. The trash module reads and restores legacy flags. Its purge module inventories exact scan sidecars and detail cache names, checks for links and resolves every local recipe's takes, including hidden versions. A recording or retirement note belongs to the set of recipes referencing it. A batch removes a shared file only when all of those references are selected. Mesh-only layers have a separate, narrow file list.

The review captures the project root, source set, file lengths and modification times. Execution repeats the review, checks Windows delete access and verifies each file again before removal. It removes generated files before raw data, then removes sources, legacy flags and empty cache directories. A second dependency check before raw removal covers the time spent clearing detail files. This is a sequence of filesystem operations. A concurrent external edit, device loss or crash can interrupt it. Keep projects local and avoid concurrent writers.

## E163 / Adaptive tracking and exposure events

Studio stores new markerless scans as DLPROJECT6 with the adaptive mode. DLPROJECT4 selects sparse recovery and other older recipes keep the standard solver. Studio feeds the same recovery policy to live tracking and offline pose estimation. The stereo crate owns geometry, visual templates and brightness transition detection. The [E163 benchmark](e163.md) is a test-only reader.

DLFR0002 RapidFill adds optional checked block kind 6. Its ten payload bytes hold completed stereo pairs as little-endian u64 and the acknowledged stereo exposure request as little-endian u16. Up to 16,384 ordered changes are retained, matching the bounded CSV history. Later changes can still be detected optically. Older files need no conversion. Readers predating this block reject recordings that contain it. The post-stop shutter restoration is outside mapping and goes to the exposure log. Only successful capture, shutdown and recording verification publish the DLFR. Studio records errors separately when a take fails.

## E164 / Scan-wide recovery

New markerless scans select DLPROJECT7 map. The original DLPROJECT6 adaptive, DLPROJECT4 sparse and older policies remain available by recipe. Live and replay both call Tracker::natural. In the stereo crate, natural.rs maintains a bounded set of measured views per tracker. scan_map.rs selects and reprojects overlapping views and checks each measured solution. retrieval.rs builds a lazy, disposable multiscale occupancy index from those same views. Shared immutable keys and the cached index can be cloned with a tracker. A new key invalidates that tracker's index.

The map uses registered stereo points before preview thinning or TSDF integration. It has no dependency on display updates, user edits, project siblings, camera I/O or final mesh generation. Unmatched input cannot enter the registered map. The private replay and rebuild checks live in Studio's return_bench.rs under cfg(test).

## E165 / Continuous stereo gaps

The USB capture owner selects Stream::continuous_fill for the zero-duration RapidFill mode. The stream and session timeline share the isolated_pair predicate. Each live eye checks its own counter, cadence and most recent skip. The stream still requires a common ID and timestamp for every pair. Both session readers check the same rule for every skip before the trailer identifies the duration. Report::verify permits multiple skips only for a continuous session with an explicit stop marker. Report::skipped_pair records the last received ordinal after a gap. Report::missing retains per-channel totals. The on-disk format and the mapping, pause and exposure indices stay in received-pair units.

## E166 / Acquisition boundary and mesh fallback

The USB session stream shares one block and timeline validator across ordinary replay, discovery and bounded replay. The latter two are explicit offline operations. Only a complete session can pass Report::verify. Studio interrupted.rs owns capture intent and project recovery. project.rs stores DLRECOVERY1 bounds alongside the normal tracking recipe. shelf.rs discovers candidates without replaying large recordings. scan.rs and rebuild.rs consume the same bounded source during pose and surface generation. New takes reset motion while retaining the spatial map.

Studio detail.rs owns the optional color worker, standard result isolation and adaptive mesh extraction. stereo_finish.rs is an independent Rust route from checked DLMATCH1 observations or native recording replay to DLVOL040. The volume solver and surface support requirements remain shared. See [E166](e166.md).


## E167 / Independent depth alignment

Studio project.rs owns single-take detail eligibility. interrupted.rs shares read-only bounds and post-replay checks between standard and dense stereo. detail.rs keeps recovered prefixes out of whole-file color processing. stereo_finish.rs selects connected cameras and streams screened depth in ordered batches of at most eight. The stereo library trajectory/depth.rs uses the anchored block solver to adjust only volume camera rows, validates held-out source samples and checks free space. See [E167](e167.md).


## E168 / Ordered detail attempts

detail/attempts.rs owns the finite source order, panic boundary and stop conditions. detail.rs applies resource-only spacing retries within each candidate and publishes only an extracted mesh. stereo_finish.rs explicitly separates checked cache and fresh recording paths. Recovered takes never use a complete-take cache.


## E169 / Reconstruction handoff

Studio standard.rs isolates replay attempts and checkpoint.rs binds saved work to recording, recipe, calibration, pitch and published outputs. stereo_finish.rs and trajectory/depth.rs handle temporal and spatial links for independent stereo. The Python color and Rust stereo writers share the DLVOL041 depth and left IR stream, consumed by volume/detail.rs. support.rs binds aligned support bytes to the saved PLY. The viewer uses them only for coloring. See [E169](e169.md).

## E170 / Live refinement and speculative standard integration

The tracker hands off accepted observations through bounded nonblocking channels. fusion.rs manages coverage. precompute.rs dispatches raw stereo matching and fine display work. volume/detail/progressive.rs owns the local grid. live_surface.rs and mesh_gpu.rs present immutable layers in one depth target. warm_standard.rs integrates an ordered prefix independently. scan.rs accepts it only after matching the inputs during standard replay. See [E170](e170.md).

## E171 / Markerless alignment warning

The revisit worker owns a bounded set of coherent landmark displacements. It publishes first confirmation and peak separation to the live UI and alert controller. Closing the queue retains the evidence for the timing log. The shelf checks timing logs of component takes for a persistent warning. See [E171](e171.md).

## E172 / Guarded markerless tracking

Studio pairs color luma with stereo and forwards the same observations to the native live and reconstruction paths. The stereo tracker owns six-axis support, IR motion, gyro checks, a bounded color and depth archive, competing corrections and the admission decision. The existing independent revisit monitor remains separate. Offline review tests and check172.py consume private data without opening a device. See [E172](e172.md).

## E173 / Native surface matching

Studio detail/native and detail/inputs own progress, private observation files and publication. The stereo refinement module owns feature detection, 3D correspondence, revisit screening, gyro integration and joint adjustment. The old Python entry point is now a research tool. See [E173](e173.md).

## E174 / Fixed-pitch reconstruction

Fixed-pitch fusion reuses the census and dual-cell triangulator in spatial slabs. Confidence values follow shared vertex IDs through global cleanup. Saved PLY inspection has its own resource checks. See [E174](e174.md).

## E175 / RAM-first recording and fine meshes

The USB session writer owns packed RAM pages, disk spill and ordered save. Studio selects capture policy and passes derived matches directly to native matching by ownership. The stereo library owns local alignment, uncertainty weighting and tiled CPU/GPU fusion. Studio owns mesh quality selection, fallback and publication. See [E175](e175.md).

## E176 / Room mapping

The stereo GPU and tracking modules own wide-range matching, connected support and scaled registration. Studio owns room recipes, burst selection, range exports and PLY review. See [E176](e176.md).

## E177 / Offline survey display

Stereo owns the full-height forward search and interleaved checks. Studio burst owns time alignment, texture projection and export. The diagnostic PLY feeds only the review renderer. Neither unverified depths nor splats go to the map. See [E177](e177.md).

## E178 / Room acquisition and color review

Studio tint handles bounded time pairing, sensor color and calibrated per-vertex projection. Its saved module runs outside reconstruction and binds optional DLRGB1 layers to the exact PLY. The same vertex order feeds the CPU and GPU views. Room owns provisional startup and an archive of measured depth maps. The evidence guard distinguishes an interruption from a contradictory observation. Stereo owns both checked row sets. See [Room and RGB](e178.md).

## E179 / Room finish and measured sections

Stereo room/graph solves relative plane constraints between accepted keyframes in rectified millimeters. Studio room/finish defers fusion within a memory budget and publishes accepted poses, a native mesh and a geometry-bound DLROOM1 sidecar. Studio room/planes and room/plan produce gravity-level sections from measured surfaces. Optional distant context and RGB stay outside the solver. See [E179](e179.md).

## E180 / 20 m Room trial

Studio keeps the near tracker on Preview::room. A separate Preview::extended_room provides provisional wide samples and checked stationary estimates. DLROOM2 stores independent camera-local returns separately from registered context. The viewport offers click measurements for both. See [E180](e180.md).

## E181 / Room light response

Studio opts into the supplemental check through DepthControl at continuous Room setup. The USB stream samples both decoded images in place, keeps one ambient tile table and folds per-pair evidence alongside its bounded brightness history. No session format or reconstruction changes. See [evidence and reproduction](e181.md).

## E182 / Weak Room startup response

The supplemental Room detector keeps running first and second moments for the ambient tile means and contrast. It uses the same rolling stereo evidence and scan session format. Failures report the required means, last and peak counts and the reason for blocking supplemental verification. See [E182](e182.md).

## E183 / Moving Room views

The Room USB verifier now retains a reduced image of the latest absolute color pass plus a cached overlap score. It uses no tracker output. Room registration passes its scaled stereo baseline to a guarded local retry and limits camera motion introduced by color updates. Object alignment, optical control, storage and calibration formats remain unchanged. See [E183](e183.md).

## E184 / Room tracking through a turn

The USB response watch tracks confirmed camera samples and requests white shutdown through a callback. Live capture owns the device, acknowledgement and UI flags. Registration selects the held-out depth test by fit type. The recording format is unchanged. See [E184](e184.md).

## E185 / Room illumination and gravity

The bounded motion buffer now carries all six channels. Room pairs quiet acceleration windows with poses to level the cameras and orbit basis. The RGB transfer curve runs on display copies. The optical watch only reports status, with separate frame freshness and brightness checks after verified Room startup. See [E185](e185.md).

## E186 / Studio wireless scanning

Home owns an optional connection across projects. Idle heartbeats and live capture serialize access. The USB crate owns Wi-Fi control, bounded reading, JPEG adaptation and DLFR0002 link 6. Studio shares calibrated pair processing, gyro, reconstruction and RGB review. A metadata survey avoids repeated decompression. See [E186](e186.md).

## E187 / Wi-Fi camera profiles

Wi-Fi owns camera profiles, crop placement, scoped timing restoration and delivery metrics. Timeline carries the profile through survey, recovery and replay. Studio freezes the connection choice before capture and samples color for preview after validation and recording. Pose estimates and warnings use the selected or recorded cadence. See [E187](e187.md).

## E188 / Room at 25 fps

The Wi-Fi connection has separate camera choices for Room and Object. Setup and live capture use the same mode key, including continuations. The live delivery warning uses the rate frozen at acquisition. Saved profiles still control offline timing, independently of any current connection.

The tracker consumes the nominal wireless rate separately from frame timestamps. A provisional seed inherits the same clock. Both Studio paths sample cropped RGB for poses without discarding the recorded color stream. Room can add checked odd-row measurements to empty cells and fit a weak view against its immediate predecessor, reserving one quarter of its rays for validation. The preview volume has a bounded queue, a variable publication budget and a final flush. See [E188](e188.md).

## E189 / Room tracking and point preview

Wireless Room now pairs by sensor time before release, tracks color patches with gyro and stereo scale, and uses bounded accelerometer tilt feedback. The visual solver works in full millimeters before the existing registration scaling. Both the live path and the standard rebuild use this estimate. Transient room points live entirely outside the mesh worker. See [E189](e189.md).


## E190 / Room alignment

Wireless Room registration owns the gravity-aware wall bank and the bounded RGB-D archive. Both preview and reconstruction provide the same measured vertical. Corrections transform the output frame while local depth references stay local. Room mesh cleanup precedes support indexing. See [E190](e190.md).


## E191 / Room tracking and measured surfaces

Room registration records metric relative visual observations and corrections for a bounded gravity-constrained path solver in depthlab-stereo. Studio Finish runs the solver before patch refinement and fusion for eligible single takes. Repeated stereo cells live in DLROOM3 beside the unchanged mesh format. Readers retain DLROOM1 and DLROOM2 support. Plan estimates a local floor only from recovered cells when a global plane is missing. [E191](e191.md).

## E193 to E195 / Room evidence and layers

The stereo library supplies crop validity, short-baseline visual-inertial motion and the gravity-referenced plane solver. Studio applies the same validity mask in the live and offline paths, owns the bounded distant grid and writes the existing DLROOM3 format. The viewer draws a filtered index buffer over the original vertices for the RGB-capable confirmed surface. Inferred geometry lives in a separate orbit-only buffer and cannot change the original mesh. [Details](e195.md).

## E196 / Separate line diagnostic

The Rust Wi-Fi laser module owns the direct-session guard, dark stream check, fixed supervised pulse and shutdown. The CLI saves the received records unchanged. Offline scripts decode the observed coordinate prefix, test a stationary plane, visualize actual returns and compare IR averaging. These research tools add no Python dependency to Studio and do not affect Room tracking or fusion. [Evidence](e196.md).

## E197 and E198 / Optical replay and Room evidence

The USB Wi-Fi records module decodes saved line coordinates. Stereo owns rectification, correspondence, provisional table labels and burst consensus. The laser_replay and room_ir examples have no hardware actions. Room registration collects full-profile visual ties and can search archived metric RGB landmarks after loss. Temporal IR enters the live point display and the offline repeated layer. Complementary stereo rows enter offline integration after registration. Pose solvers receive the original depth prefix. The Python revisit check stays outside Studio. [Boundaries and commands](e197-198.md).
