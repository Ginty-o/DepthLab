# Handoff · 2026-12-23

## Current handoff - E197 and E198

[Laser replay, Room drift and coverage](e197-198.md). Installed the new Studio in place. Full Wi-Fi Room Scan 02 retained 2,683 of 2,695 active frames. Median repeat disagreement fell to 23.26 mm on matching pairs. Near cells increased to 211,701. Use local/E198/dual/room.ply and its sidecars, local/E198/Room-02.html and local/E198/room-top.png. Backup in local/E198/previous-studio.exe. Original project unchanged. Next verify a fresh measured Room loop with visible floor junctions. The offline laser decoder passed the saved 2.995 m burst. Independent distance, angle and movement validation must precede any proposed new optical mode.

## Previous handoff - E196

[Standalone Wi-Fi laser wall test](e196.md). One supervised pulse, five populated frames, 6,707 measured points and a fitted centre about 2.995 m away. Mode, level and triggers returned to zero. Private outputs under local/E196/result. Studio still uses IR. Keep the new CLI experiment separate and attended. Absolute accuracy and moving laser tracking remain open. Explore stationary IR accumulation and independent wall validation next.

## Previous handoff - E193 through E195

[Room tracking, coverage and layers](e195.md). Installed Studio in place, previous build in local/E195/previous-studio.exe. Separate offline output in local/E195/final/room.ply with support, poses and RGB. Comparison in local/E195/Room-01.html. On the cropped Room Scan 01 replay, p90 disagreement fell from 87 to 42 mm across 230 repeated pairs and 2,553 distant points were retained. Near-only coverage dropped. Floor and ceiling remain unverified. Next run a measured full-view loop. No hardware used.

## Previous handoff - E192 investigation

[Room coverage and crop artifact](e192.md). Keep E191 installed. Replaying the latest Room Scan 01 confirmed improved repeat agreement after correction and a false surface near 689 mm from the 25 Hz crop. Masking alone broke early tracking. Doubling stereo samples did little for repeat coverage. Local comparison in `local/room-laser-review/Room-01.html`. Next test full-field coverage and replace reliance on border points before deploying a crop fix. No hardware operation.

## Previous handoff - E191

[Room visual registration and recovered points](e191.md). Installed the release executable and kept local/E191/previous-studio.exe. Room Scan 02 remains unchanged. See local/offline-room-1797997461976/room.ply and local/E191/Room-02.html. Median disagreement on 190 long returns improved from 307 to 18 mm. Four large mismatches remain above 200 mm. Two opposing wall candidates and a weak local floor were found. Validate on a separate loop with visible floor, repeated doorway and measured spans. Investigate bias estimation per take and independently anchored submaps. No device operations.

## Previous handoff - E190

[Wall tracking and visual returns](e190.md). Installed Studio in place. Offline replay of the interrupted 20 Hz Room walk placed 4,672 of 4,710 frames. Rebuilt separately, with saved-pose mismatch on 437 repeated views down from 64 to 23 mm median. The monitor still disagrees by about 176 mm. No hardware session. See local/E190/Room-01.html for the comparison. Retain the original. Next address long oblique returns and propagate loop corrections through the saved trajectory.

## Previous handoff - E189

[Wireless Room tracking and point preview](e189.md). Updated release installed in place. No active hardware session. The original W25 scans and meshes remain untouched. The second walk used 20 Hz full view and the extended trial. Accelerated replay placed 11,968 of 12,467 frames, with 3.35 s unresolved at the end. First walk paced replay placed 3,461 of 3,508 at 25 Hz. See private local/E189 for traces and Scan-02.html. Neither global drift nor dimensional accuracy is certified. Next validate with an independent measured loop and a new paced walk before drawing accuracy conclusions.

## Previous handoff - E188

[Wi-Fi Room walk and tracking replay](e188.md). Room defaults to 25 Hz crop, Object to 20 Hz full. Both choices remain available. Owner walked about half the room on direct Wi-Fi. The original capture ended idle. No further hardware test active. The updated Studio release is installed in place. Private W25 remains unchanged. Paced replay tracked 3,346/3,508 instead of 3,171 and published 1,479 surfaces instead of 534 in 140.32 s. Last 2.32 s still unplaced. No verified full loop. Investigate delayed RGB returns and verify a fresh repeat before drawing conclusions about room dimensions.

## Previous handoff - E187

[Camera profile results](e187.md). Default full view 20 Hz and optional 25 Hz crop with 10 Hz live color. Saved RGB stays at the delivered rate. On the direct AP the stationary trial passed at 25 Hz. The 40 Hz target remains unmet. The owner skipped physical motion. Do not infer motion or routed performance from synthetic replay. No active device test pending. Returned to wired channel 0, idle. Next useful investigation is camera-side scheduling, alongside pose stability at the initial exposure change.

## Previous handoff - E186

[Wi-Fi scanning](e186.md) installed. Home selects USB, Direct Wi-Fi or a private routed address. Short attended Room capture passed with the cable attached and both shutdown acknowledgements. Rebuild accepted 77/80, no missing frames. PC left the AP and returned to idle USB. Next validation is a supervised moving pass with a physical stop. A separate router is untested.

## Previous handoff - E185

[Room light, gravity and drift](e185.md) installed. The 112 s recording recovered 96.4% of mapping poses. Weak returns now warn after verified startup. Leveling and display brightness default on. The chair under the print differed laterally by 27-31 mm on revisit despite continuous tracking. No loop links. Replay and synthetic checks only. Next physical check is a supervised repeat ending with Scan. Preserve the project as a drift fixture.

## Previous handoff - E184

[Room tracking and white fill](e184.md) installed. Both new interrupted passes track continuously after acquisition in separate replays. The two-pass rebuild succeeds but excludes 130 mapping frames while joining the second pass. Evidence on common rays is slightly worse. White shutdown during capture has only been simulated. Next step is a supervised turn through the same room and a normal stop. Projects and scanner untouched.

## Previous handoff - E183

[Room sweeps and tracking](e183.md) installed. Latest interruption at 911 pairs came from sustained RGB verification. The earlier tracking gaps were separate. On replay the updated optical check covers the saved interval and 874 of 876 mapping pairs track, including every pair after 37. A previous Room scan retains its 124-pair gap. Projects and scanner untouched. Next validation is a supervised sweep past 23 seconds, manual stop and light shutdown.

## Previous handoff - E182

[Room startup with a weak stereo return](e182.md) installed. A second Room Scan 01 exposed a fixed percentage gate in E181. New onset checks pass the saved interruption, the earlier full Room session and independent IR-only wall and hallway windows. Verify the new executable on a supervised fresh start and normal stop. No hardware commands or project changes.

## Previous handoff - E181

[Room illumination at startup](e181.md) installed. The interrupted Room Scan 01 passes the revised response check offline. The earlier complete Room session passes startup, sustained response and shutdown. A supervised retry is still needed to confirm live behavior. Start stationary near a textured corner. No device commands or edits to existing projects.

## Previous handoff - E180

[Experimental 20 m Room measurements](e180.md) installed. Choose New scan > Room > 20 m trial. Try Range points on local/E180/Hall.ply with its .room companion. Nearby Room 03 mesh, camera poses and RGB are byte-identical to E179. Single-view measurements work on synthetic 20 m recordings without a tracking lock. Physical 20 m performance remains unverified. No scanner commands or original project changes.

## Previous handoff - E179

[Room finish and floor plan](e179.md) installed. Open local/E179/Room03.ply with its .room and .rgb companions. Test / Scan 03 and its source are unchanged. Room now checks and refines accepted poses before fusion, blends RGB and offers Coverage and Floor plan beside Front. Independent odd-row mean disagreement fell from 17.054 to 15.027 mm on the same rays. Live acceptance stayed at 1577/1703. A measured physical loop is still needed. No scanner commands were issued.

## Previous handoff - E178

[Room and camera RGB](e178.md) installed. Select New scan > Room. Map and RGB depth switch during capture. Use RGB beside Front on a saved mesh. The operator ran Test / Scan 03 during development. Its first weak pair stranded tracking at 1/1703 mapping poses. The final replay retained 1577/1703, withheld a flat interval, returned with two archived views and gyro agreement, and matched the offline pose IDs and translations. Open local/E178/Room03.ply with --view, keeping Room03.rgb alongside. Room03-color.ply embeds the colors for import. The original project is unchanged. Next validate a second, independent, measured room loop on the installed build. Do not infer drift or dimensions from the acceptance rate.

## Previous handoff - E177

[Color clouds and Gaussian splats](e177.md) are installed for offline stationary flash inspection. The hallway recording yielded 426,641 estimates with 104,459 passing stereo checks on both row sets combined. Use Match status and orbit before interpreting the color image. No camera, registration, room fusion or exposure changes.

[IR on/off replay](e177-ir.md) retained 84,035 hallway estimates with IR versus 44,194 before the pulse after both repeatability checks. The isolated pattern did not corroborate the 471 retained beyond 6 m. No live changes.

## Previous handoff - E176

[Experimental Room mode and hallway review](e176.md) are installed. Room uses 15 mm voxels and a 3.4 m cutoff. Inspect the separate hallway point clouds with --view. Stationary camera returns around 3 m are possible, incomplete and sensitive to contrast. A moving room sweep remains open. Keep the normal supervision and brightness checks in place.

## Previous handoff - E175

[RAM-first recording and fine meshes](e175.md) are installed in Studio. New continuous scans buffer losslessly in RAM by default, spill under pressure and automatically save the original on Stop. Use Disk when crash recovery matters. Complete single markerless jobs now have Fast, Standard (default), Adaptive and High. Both 0.20 mm modes are experimental. High rebuilt 59.79 million triangles from a real take and poses in 123 s. Adaptive reduced overlap with a coverage cost. PCB edge errors remain substantial. See the calibration comparison and supervised next checks. No new device runs.

## Previous handoff - E174

[Fixed 0.20 mm reconstruction](e174.md) is available as an explicit Studio command. A 373-view archive produced 65.25 million triangles using a 0.48 mm depth scale. More coverage but also more roughness and depth overlap than the 0.48 mm grid. Check the original before interpreting fine detail. No default change or physical capture.

## Previous handoff - E173

[Native surface matching](e173.md) is installed in Studio. Color and IR feature matching, revisit checks and gyro refinement run in Rust. Two Python-free detail replays produced identical meshes and support at 0.48 mm in 48.7 and 47.5 seconds. The joint solution passed on a recording previously limited to stereo. Screened IR coverage just met its threshold, and older unscreened matches still contain outliers. Check additional scenes and measured references before making accuracy claims. No changes to live capture or existing projects.

## Previous handoff - E172

[Guarded markerless tracking](e172.md) is installed for new markerless scans. Older recipes retain their previous behavior. The entire verified 3,415-pair prefix of a second affected recording was replayed. On 174 fixed view pairs, P90 disagreement fell from 23.63 to 2.73 mm, with 97 additional poses withheld. One pair still exceeds 5 mm. No live device tests. The owner retains the original project. Next check generalization on a new scene, especially after prolonged weak geometry, and profile preview backlog under CPU and GPU contention. Verify with a measured reference before drawing conclusions about dimensional accuracy.

## Previous handoff - E171

[Silent markerless slip](e171.md) covers the installed warning. A replay of the affected scan accepted every mapped pose yet independently placed matching features about 143 mm apart. Two distinct matched views can now raise a persistent alignment warning even during local lock. This change leaves acquisition, tracking poses and fusion intact. The original project is untouched. Next investigate splitting the map around weakly constrained motion, fitting separate segments and validating them on unused observations before fusion.

## Previous handoff - E170

[Progressive live surfaces and verified reuse](e170.md) covers the installed in-place release. The 0.38 mm local live layer uses native stereo. Standard integration and depth matching can overlap capture. A paced replay, synthetic step test and physical GPU readback passed. No USB trial. Next compare a supervised slow sweep against a fixed measured reference, including capture latency, occlusion, stop and full Finish time. Real 0.05 mm accuracy remains unverified.

## Previous handoff - E169

[Recovery, global alignment and confidence](e169.md) documents the installed release. The same private interrupted replay gave matching output bytes after restart. The new confidence layer is available on newly finished detail meshes. Coverage improved slightly and folds decreased. Repeated PCB height disagreement remains above 0.05 mm. A separate physical check is needed to measure absolute accuracy. No scanner activity.

## Previous handoff - E168

Studio now retries failed automatic surface extraction using independent inputs. The order for finalized single markerless acquisitions is color-assisted depth, validated cached stereo when available and one fresh native stereo replay. Recovered prefixes use the native path directly. The two private E167 and E168 finishes produced identical mesh bytes. See [retry policy and tests](e167.md#e168--automatic-retries). The updated regular release is installed. Repeated corruption, insufficient measurements, storage errors and hardware failures remain possible.

## Previous handoff - E167

[Recovered stereo detail and PCB inspection](e167.md) documents the finer independent finish for an interrupted single markerless scan. Rebuild checks the pinned boundary again. The depth-only route now validates rigid corrections on separate samples and rejects repeatedly contradicted foreground points. The private saved result opened in the regular Studio release beside its standard mesh. A representative PCB return improved from 2.07 to 0.26 mm median local height disagreement. Residual folds and overlapping layers remain. No live capture or absolute metrology was performed.

## Previous handoff - E166

Studio now preserves the intended recipe, recovers interrupted continuous USB takes offline, and builds stereo detail if the optional color solve fails. See [E166 evidence and scope](e166.md). Two real interrupted takes now have recovered standard meshes. Scan 01 has a separate 8,457,781-triangle stereo result. The original recordings are unchanged. Use the regular release executable. An older E164 binary cannot load DLRECOVERY1. No live USB fault was induced. The next physical check is an optional supervised overlapping continuation of a recovered scan. Confirm shutdown before a new Ready step. Investigate exposure-dependent camera timestamps before changing the 25-tick color gate.

## Current handoff - E165

Continuous USB RapidFill now continues after isolated matched drops throughout a take. The decoder re-arms after 40 good stereo transitions. Live and saved-data checks use the same spacing and clock rules. Timed tests retain the original limit. See [Studio guidance](studio.md#e165--interruptions-during-scanning) and [offline regressions](experiments.md#e165--isolated-pair-loss-in-continuous-scanning). The failed recording remains unverified. A separate diagnostic PLY was recovered from its complete pairs and matched live poses. The standard Studio release includes both E164 and E165. No hardware was needed for these checks.

## Previous handoff - E164

[Scan-wide markerless recovery](e164.md) is enabled for new markerless scans. DLPROJECT7 persists the solver. Prior continuations and rebuilds preserve their saved mode. The long private replay passed all 3,742 mapping pairs and a separate standard rebuild. Nine earlier-view tests and three interrupted trajectories reacquired on the first presented pair. These are replay comparisons. The prior low-depth recording still loses 115 pairs. The next useful physical check is an actual loss and return to another distinctive side, followed by inspection for seams. No device was operated for this work.

## Previous handoff - E163

[Adaptive markerless tracking](e163.md) was the E163 default. Restart the release build. Existing recipes retain their mode for playback, continuation and rebuild. The interrupted private recording remains read-only. Replay accepted 2,000 of 2,115 mapping pairs, up from 261 standard and 1,530 sparse. A 115-pair gap remains, including 80 frames below 2,500 points. The tracker returned without filling the gap. Neither physical accuracy nor 99.9% tracking is established.

Next is the optional supervised E163.11 physical check. See the last section of the E163 notes. Stop at a higher selected exposure and verify both lights turn off, the stereo shutter restores, the dark tail passes, the recording verifies and the rebuilt surface aligns. Keep all normal device guards. No hardware was operated in E163.1-10.

## Previous handoff - E162

Scan deletion now includes exclusive raw takes, mesh versions and processing caches. Shared takes survive through the last project reference. Older hidden entries still use disk space until explicitly removed through Deleted scans. No existing scan was purged. See E162 in the experiments log for the offline checks.

Restart the release build for [Continue scan](studio.md#continue-a-scan), [permanent scan deletion](home.md#continue-or-remove-a-scan) and [marker export](home.md#export-markers). Continuation creates a new cumulative standard layer and keeps all source recordings. Marker assistance carries stable IDs between passes. Fixed layouts and measured exports use millimeter CSV. No fixed marker-count ceiling, five identifiable centers required for a fixed pose. See the E161 experiments for replay successes and failures. The next physical check is an overlapping pass from a previous stop on the same untouched object. Monitor capture normally. No device was opened during development.

## Previous handoff - E160

Restart Studio after saving edits to pick up the Windows rebuild fix. Reprocess still uses the original recording and leaves earlier layers intact. Worker diagnostics tolerate a closed output pipe, and a new failure should include the last stage and cause in Details and the layer history. The old generic warning does not identify a hardware fault. See [E160](experiments.md#e160--closed-output-during-replay).

## Previous handoff - E159

Read [Studio](studio.md), [the E159 pipeline and test plan](e159.md) and [GPU detail](dense-stereo.md). Restart Studio after saving edits. Use the new release executable with its matching scripts. The recording and previous outputs are retained. **Reprocess** builds another layer from the original capture. The repaired Windows worker launch was exercised through the editor, including reopening the new 8.4 million triangle layer. Trim uses left drag to select, right drag to orbit and middle drag to pan. The cube also orbits and snaps views.

Default reference fusion, the Rust graph solver and compact stereo stream preserved both recorded depth volumes on the benchmark setup. Verification, OpenCV feature detection and final inertial refinement still require the local Python environment. GPU fusion is experimental due to outlier geometry. Capture-time preparation is opt-in pending a supervised on/off comparison for dropped frames and latency. No scanner changes or physical measurements in E159.

## Previous handoff - E158

Read [GPU detail](dense-stereo.md) and [E158](experiments.md) before comparing results. Build and restart Studio after saving edits. Older executables do not expose the new worker commands. Offline replay now overlaps stages for a single markerless Rapid take. Detail stereo correspondence runs on the GPU under Rust. Python still drives the overall finish, feature links and alignment. A dominant tracked interval can produce **Partial detail**. Watch the actual pitch and coverage when comparing meshes. Both standard output and original recording are retained.

One prior failed finish has a separate recovered layer beside it in the private project. It shares the recording, and the original failure remains in history. Two real replays and synthetic checks used no scanner commands. The next useful performance work is profile-guided input decoding and surface integration. Validate both geometric bias and coverage on independent measured targets before making precision claims.

## Previous handoff - E157

[Studio](studio.md) and [Home](home.md) describe the shipping project workflow. Earlier scan lists, diagnostic screens, timed presets and guided test sweeps have been superseded. Open a named project and choose New IR scan. Use the physical key when Ready. Stop to save and build. Scanner sound alerts default on. Fixed markers require a surveyed layout of 5 to 16 centers, at least five matched. See [experiments](experiments.md) for E157 offline replay and UI verification. Live USB remains untested in this revision. Preserve prior Studio sessions with unsaved work. Multiple instances block device use.

Next operator check when requested: save any previous edits and close older windows, then confirm vendor apps closed, clear scene and operator readiness for IR and white light. Use one short manually stopped pass to check physical start, exposure steps, sustained lock, loss, reacquisition sounds, clean stop and automatic processing. Verify shutdown, USB idle and recording continuity. A separate known survey and repeated views are needed to quantify fixed registration accuracy. Raw captures stay read-only. Tracking and reconstruction experiments remain separate from this workflow work.

## Previous handoff - E156

[Home and projects](home.md) describes the logo, USB check, calibration launcher, independent IR layers, imported laser surfaces, landmark alignment and manual recording retirement. Use the regular depthlab-studio.exe. No hardware operation or user recording removal in E156. The previous process was kept open because its offline result had selected triangles. Export any edits before closing it. Multiple Studio clients block physical use. Private Next156 has controls, the EXStar IR adapter import, alternative.txt landmark list and Assembly-1797581838766.ply with its alignment report. Do not mistake the EXStar IR reference for a laser capture. Native laser-line acquisition remains unimplemented. The new USB and calibration buttons still need an operator test. Tracking work stays paused. Do not delete captures autonomously.

## Previous handoff - E155

[Studio UI1 through UI8](ui.md) covers saved mesh orbit and depth, capture feedback, button controls, trimming, measurement, sections, library, export and reconstruction progress. Build the regular depthlab-studio.exe. The E153 PCB-400.ply opened at 6,573,799 triangles with 4/4 GPU checks passing. Front or F restores the scanner view. Rear views are amber. E154 standard and full detail rebuilt byte for byte. Private Next155 contains final.log, the camera orientation reference and a separate Library with reruns and cancellation history. No scanner access. Keep tracking work paused. Next physical check when the operator is available is a supervised early center stop, then a separate pause, resume and Finish check for multiple takes. Experimental Auto remains optional and unverified on hardware.

## Previous handoff - E154

[D41](d41.md) and [Studio](studio.md) describe the fixed adapter exposure comparison and full-detail viewer. Use the rebuilt regular depthlab-studio.exe. Private Next154 has scored, D41.png, full-comparison.png, full-comparison.log, app.log and Studio. The 24-second markerless take 1797558677856 built standard and 0.38 mm detail automatically. Launch with --view pointing at its .detail/scene.ply and --library pointing at Studio. USB returned idle. This take measured 2.033 mm on the 2.00 mm adapter with 99.97% center support versus 2.125 mm and 87.85% on the owner's EXStar STL, but acquisition differed and outer spans were short. Do not generalize accuracy. Physical start and five exposure changes were recorded. A timer stopped this take. Early stop via center and opt-in Auto remain to be tested on hardware. Preserve the user's pause on tracking development.

## Previous handoff - E153

[D39 and D40](d39-40.md) cover visual-inertial correction and full-scene detail. No scanner changes. The existing Studio process was left alone. Use the separate depthlab-studio-e153.exe build, one markerless take with synchronized color and IMU, and opt in to Detail pass after Finish. The standard mesh survives job failure. Private Next153 has PCB-400.ply, main-10/local.ply, compare/scene.png, compare/adapter.png, final.png and result.log. The subdirectory PCBFinish is the 96-view control. The full 400-view archive is all.vol. PCB coverage improved from 88.10% to 94.15%, with EXStar at 98.44%. Median residual against earlier local fits is still 0.587 mm. Adapter thickness error fell to 0.078 mm against EXStar 0.111, but the outer spans are short. No claim of general 0.05 mm, twofold accuracy or continuous lock. Next isolate exposure and mixed pixels with the camera and stepped object fixed across exposures. Validate the actual surfaces on a fresh object with independent dimensions before changing capture defaults.

## Previous handoff - E152

[D37 and D38](d37-38.md) cover the supported point preview, offline joint color and IR correction, raw reintegration, 0.05 to 0.15 mm local passes, reference controls and reproduction commands. No physical test or device access. The existing Studio was left alone. Use the E152 executable or rebuild after closing it. Private Next152 contains comparison/trajectory.png, comparison/preview.png, comparison/detail.png, corrected.ply, supported.ply, main.10/local.ply and checked-main.csv. Prefer the conservative prior and 0.10 mm local pass. The 120 s PCB-center median discrepancy fell from 11.78 to 0.59 mm, while 65.8% of shared local grid samples agreed within 0.05 mm between halves. Small features and absolute accuracy remain open. Four withheld IR frame pairs still produce gross mismatches. The can did not meet the graph support threshold. Live throughput under GPU contention failed on old and new builds. Next repeat offline pressure with the GPU available and validate measured step edges on a new scene. Standard Finish does not apply this offline solver.

## Previous handoff - E151

[Continuous PCB replay](continuous-pcb.md) covers the supervised 120 s take, the point-display audit, checkpoint meshes, IR label and previous EXStar comparison. Lights acknowledged off and USB idle. The prior Studio window was left open. Use the E151 release binary or rebuild after closing the old window. The private PCB120/continuous1 library holds the raw file, full.ply, supported.ply, mode-120.ply and report images. Global drift blurs component detail despite smooth tracking. The board crop recovered 94.81% coverage, with 0.046 mm median and 0.197 mm p90 between time halves. Keep the filter and patch offline. Next test uncertainty-aware point retention and drift correction on unrelated existing scenes. No new physical capture required.

## Previous handoff - E150

[Continuous USB recording](continuous.md) adds one supervised RapidFill take with manual stop or a custom timer. Pick a library on a fast volume. Keep the two existing independent 30 s Shift and Arc PCB passes. Their separate recordings and the repeated-image 125 s disk test are different from the pending real 120 s experiment. The scanner was left idle. Recheck ownership and operator readiness before illumination. Next validate a single 120 s take with the PCB and flat label, save once, then Finish and compare geometry with the separate EXStar exports. Document drift and geometry independently from frame acceptance.

## Previous handoff - E149

[D36.11](d36-physical.md) completed six stationary IR captures, a four-second moving bracket and an independent EXStar ASC and PLY export. The scanner acknowledged shutdown after each DepthLab capture. Hub was left open at Mesh Editing after export. Check ownership before any new USB work. See local/final3611.png for the measured comparison, local/adapter3611.png for the shadow and local/fixed3611/wide.ply for the offline patch. Hub and wide central coverage were 72.66% and 99.94% on this adapter. Heights above backing were 2.111 and 2.139 mm against a 2.00 mm caliper thickness. No mesh produced reliable paired outside boundaries. A strict extension gained only 19 vertices. Keep live defaults. Next isolate mixed stereo support at occlusions on saved data. Absolute accuracy and general superiority remain open.

## Previous handoff - E148

Prefer local/locked36.ply and locked36.png for the moving scan. This variant keeps the D35 per-block footprint, with 69.46% of the full grid within 0.05 mm and fewer discrepancies over 0.15 mm. The higher 70.35% variant below introduced 644 large disagreements among 1,831 additional paired sites. Both use a separate final face check.

[D36.1–10](d36.md) ran offline. No scanner access. See local/motion36.png and motion36.ply for the 119-pair moving scan. Its separately refined time blocks agree within 0.05 mm over 70.35% of the full crop, up from 68.20%. Frame dimensions still fail. See local/both36.png for the independent EXStar comparison. local/strict36.ply admits 55 additions supported across sessions (93.27% projected coverage). local/both36.ply includes less certain single-sweep additions (94.20% vs 97.79% EXStar). Use ridge36.ply and confidence36.ply only for diagnostics. Earlier volume36.ply and learned36.ply scratch exports had collapsed faces and are superseded. Keep FAST, Studio, illumination and calibration unchanged. Next use the independent matte step in D36.11 and check edge localization in both eyes before more smoothing.

## Previous handoff - E147

[D35.1–10](d35.md) ran offline. No new hardware use. See local/compare35.png and compare35.ply for the measured comparison, steady35.png and steady35.ply for the moving replay, separate35.npz for the split audit. The separate pose refinements gave 68.20% of all sites within 0.05 mm vs 63.29% before. Measured comparison coverage 93.24% vs 97.79% EXStar. Caliper dimensions still fail. Keep Studio, firmware and FAST unchanged. D35.11 needs a separately measured, matte stepped reference with two-axis camera motion. Preserve the independent EXStar and CAD comparisons strictly for evaluation.

## Previous handoff - E146

[D34 offline results](d34.md) and [D33 exposure trials](d33-physical.md). The moving run ended with IR off acknowledged, USB idle and quiet. No additional capture required for replay. The new scan produced local/final34measured.ply and final34repeat.ply. See final34.png and quality34.png. The latter compares an independent EXStar export, the registered moving crop and a combined mesh. Full-crop split repeat within 0.05 mm was 63.29%. Physical height and width checks missed that target. Keep the fixed exposure, FAST and Studio defaults. The next question is how to distinguish true geometric boundaries from shadows and occlusions, with physical checks on independent references.

## Previous handoff - E145

[D33 physical](d33-physical.md) completed. Three fixed pulses and two four-second IR tests verified shutdown, idle and quiet. The last one was moving. Both showed eight concurrent stereo changes at the same pair offset. Fixed projector response invalidates the large HDR gain predicted in E144. Keep Studio settings unchanged. Private inputs under local/hdr33a, b, c, t and m with adjacent logs. No new hardware required for replay.

## Previous handoff - E144

[D32 optics](d32.md) and [D33 offline HDR](d33.md). Last IR burst off acknowledged, USB idle and quiet. Private plane32a–d captures, meta33a and meta33fixed CSVs and Exposure33.html under local/. Use the empirical pattern only when supported by local stereo at similar depths. Keep Studio, FAST and exposure defaults unchanged. Next physical work would require a separate approved multi-exposure test. No live alternation validated.

## Previous handoff - E142

[Exposure, stereo evidence and research](reconstruction-research.md). Inspect local/Exposure142.html for 26/12 pair disagreement. Keep compression deferred and prioritize arbitrary objects. Next offline tests should isolate geometry-aware view selection, systematic disparity bias and pose revision. Test matched IR exposure bursts before live alternation. The 2× physical accuracy goal requires paired measured objects. No live changes.

## Previous handoff - E141

[D31.1 through 10](d31.md) complete. Fresh check31d has 40/40 per camera, USB idle. Keep FAST and Studio defaults. Inspect local/final31.png. D31.11 needs independent physical step heights and repeat measurements. Existing board is a repeatability target.

## Previous handoff - E140

[D30.1 through 13](d30.md) offline experiments and Rust GPU benchmark. Inspect local/final30.png, edge30.ply and display-only implicit30.ply. No live changes. Fine detail and physical 0.05 mm accuracy remain open. D30.14 independent validation needs physical setup.

## Previous handoff - E139

[D29.2 through 12](d29.md) offline experiments complete. Inspect local/review29.png and local/revise29.ply. Next separate side surfaces from the front patch and verify true edges in both cameras. Weak Arc intervals excluded. No calibration or live default changes.

## Previous handoff - E138

[D29.1](d29.md) Shift and Arc acquired and checked. Both idle. See local/full29.png. Investigate image-based reprojection residuals before merging.

## Previous handoff - E137

[D28](d28.md) verified Group_1 IR export. Inspect local/compare28.png and local/update28.ply. Offline front patch only. Next controlled short-range sweep and independent new crop. Retain stock optical shutdown. No laser capture.

## Previous handoff - E136

[D25, D26 and D27.1–4](d25-27.md). Offline only. local/compare-final26.png shows the same 600 views. Keep HQ selected for geometry. Sparse dual contouring is experimental due to boundary length and excess relief. Next isolate secondary returns using held-out rays. Laser tables and headers unverified against physical exposures. No device actions needed to continue offline.

## Previous handoff - E135

[D24 HQ](d24.md). Experimental single-take Fine crop option built. local/v24all.ply and local/panel24all.png show 1199 optimized views. Improved large shield, remaining gaps, low component heights and worst-case drift. No absolute .05 mm claim. No hardware operations. See d24.md for next steps.

## Previous handoff - E134

[Offline native patch](d23.md#e134--offline-native-front-patch) on E133. See local/compare134.png and local/patch134dense.ply. Increased local density but missed components. Keep live defaults. Next trace support loss in stereo. No new physical test required.

## Previous handoff - E133

[D23 physical test](d23.md#e133--physical-usb-validation) passed throughput and pose availability on preview-1797384574681. USB idle. 1199/1200, zero queue drops, peak 27.5 ms. Revisit disagreement 2.32 mm median, validation rejected correction. Keep this take as a regression for drift and upper-right stray geometry.

## Previous handoff - E132

[D23.1–5](d23.md) implemented and verified offline. Use target/release/depthlab-studio-d23e.exe. Recorded-timing replay 1198/1200, zero queue drops. E130 live backlog remains unconfirmed on hardware. Next one supervised 30 s markerless USB sweep with new sidecars. Native observation archive local/d23points.ply. No scanner operation in E132.

## Previous handoff - E131

[EXStar PCB comparison](exstar-detail.md) offline. Native .20 mm improved local density but left gaps. Test coarse matching support and edge-preserving fusion before promoting it. E130 live latency investigation remains open.

## Previous handoff - E130

[D22.11](d22-11.md) physical checks complete. USB idle. Live B 821/1200, offline 1198/1200. Profile the queue with simultaneous recording and rendering before new hardware trials. Separate corrected mesh local/hand22fit.ply still has holes. Frame calipers 71.65 mm horizontal and 72.00 mm vertical. No scale change.

## Previous handoff - E129

[D22](d22.md) offline. Use target/release/depthlab-studio-d22g.exe and local/D22-Comparison.html. Experimental sparse recovery is opt-in. Final paced replay 6472/6480, no usable losses. Mixed offline closure improved 186/186 held-out revisits but median residuals are 0.45–0.61 mm. Native snapshots remain advisory. No scanner operations. Next use an independently measured step and repeatable return, then matched unscaled EXStar PLY crops. No physical accuracy claim.

## Previous handoff - E128

[D21](d21.md) offline. Studio build target/release/depthlab-studio-d21final.exe. Inspect local/D21-Recovery.html. 6472/6480 scheduled poses in experimental paced replay. Drift remains. Conservative live tracker plus advisory visual check. No device operations. Next measure a physical step, return to a repeatable stop, compare paired vendor data.

## Previous handoff - E127

[D20](d20.md) offline tracking and accuracy experiments. Build target/release/depthlab-studio-d20final.exe. Compare local/D20-Recovery.html and local/D20-Review.html. Recovery is an explicit replay option only. It reached 6449/6480 measured slots but drifted before offline correction. Keep conservative mapping and ordinary quality fusion. No scanner operations. Next collect independent measured step and matched vendor exports with operator supervision.

## Previous handoff - E126

[D19](d19.md) offline. Build target/release/depthlab-studio-d19final.exe. Open local/D19-Evidence.html. Owner prioritizes general scanning robustness over specific targets. Keep default matcher, use separated-view support and range before filtering. No new physical operations. Next compare matched IR scans with a measured reference, no absolute accuracy claim.

## Previous handoff - E125

[D18](d18.md) offline quality replay, optional dense live mesh and fixed STEP comparison. Build target/release/depthlab-studio-d18final.exe. Open local/D18.html. Physical 0.05 mm unverified. Keep quality opt-in due to coverage loss. No hardware session. Next measure a known step and compare near-field static versus motion.

## Previous handoff - E124

D17.16 Test A on hardware recovered but missed the tracking target. See E124. Investigate geometry before first tracking loss and progressively fuse known-good views. Current build target/release/depthlab-studio-d1716.exe adds optional smooth export only. Compare local/D1716-A.html. No Test B yet.

## Previous handoff - E123

[D17.7-15](d17.md) offline pass, target/release/depthlab-studio-d17.exe. E122 replay 1199/1200, pooled 5273/5280 below target. Verify return alignment physically in D17.16 before accuracy claims. No physical operations in E123. Local D17-Tracking.html, d17verified.ply and d17suite. Preserve E122 and avoid concurrent paced runs.

## Previous handoff - E122

D17.6 failed the physical markerless sweep. Use E122 in experiments.md as a mandatory regression for tracking and return-to-view recovery before PCB metrology. No new capture needed yet. USB idle. Preserve the original take and use fresh stems for rebuilds.

## Previous handoff - E121

Prioritize markerless Rapid before further D16 work. Use target/release/depthlab-studio-markerless.exe. See E121 in experiments and studio. No hardware changes. Next validate a genuinely undotted asymmetric scene with a fresh project, stationary startup, modest arc and return. Compare drift, coverage and visible double edges. Preserve marker-assisted recipes. No claim of 99.9% across scenes or metric accuracy.

## Previous handoff - E120

D16.1-10 offline and synthetic pass. See [D16](d16.md) and E120. Use target/release/depthlab-studio-d16.exe and local/D16-Inspection.html. Near focus, real stripe correspondence, measured height, physical tracking and smaller package relief remain open. No new hardware session. Use the actual assembly photograph to check STEP population before scoring. Preserve all private scans and CAD locally.

## Previous handoff - E119

D15.1-10 offline PCB inspection. See [D15](d15.md) and E119. Use target/release/depthlab-studio-d15.exe and local/D15-inspect.html. No hardware operations. Physical 1197/1200 unchanged, release replay 1199/1200. The 50 micron grid does not establish accuracy. Next evidence would be a measured step target beside the PCB plus a fresh timed sweep with the owner.

## Previous handoff - E118

D14.11 physical scan finished. See E118. Tracking continuous through the sweep. Physical 1197/1200 fails 99.9%, replay and Finish 1199/1200 pass. A subsequent timed-pair processing fix has only synthetic coverage. Next physical task is an independently authorized unpaused 30 s validation with depthlab-studio-e118.exe, same marker/gyro settings and Guide 30 s validation sweep checked. No change to illumination or hardware commands. Review local/D14-11-aligned.html for coverage tradeoffs.

## Previous handoff - E117

D14.1–10 replay and synthetic implementation. Read docs/d14.md and experiments E117 before changing tracking or scoring. No hardware used. Both paths covered 2876 usable frames out of 2880 nominal slots. Two full-length tapes still fail 99.9% from acquisition losses. Test B passed. The auxiliary visibility export greatly cuts the right foreground at a cost to real surface coverage. Local comparison in local/D14-comparison.html. Existing Studio instance held the standard executable, so launch target/release/depthlab-studio-d14-final.exe for this version. Next milestone is a supervised unseen D14.11 sweep, including capture edge timing and an independent return check. Do not assume pose truth from replay acceptance.

## Previous handoff - E116

D13.11 physical failed the owner's 99.9% goal. 759/1200 live, 798/1200 Finish. See E116 in experiments.md, local/D13-11-report.html and scripts/score-tracking.py. Prioritize loss at 7.925 s and geometry collapse at 12.275 s on preview-1797364548804. Keep E114 and Test B as cross-checks. No startup changes requested. USB idle at handoff.

## Previous handoff - E115

[D13.1–10 replay](recovery.md) and experiments E115. Studio marker assist and gyro enabled. PCB live worker replay 1156 accepted, Finish 1190 of 1200. 21 live recoveries remain. Board outline incomplete. No USB activity. See local/D13-report.html, d13auto.ply, d13final.ply, d13plane.ply and DepthLab-D13.exe. D13.11 needs a supervised physical sweep. The already-open older Studio process is unchanged. Rebuild standard release after exit or use separate executable. No simultaneous scanner owners.

## Previous handoff - E114

D12.10 supervised USB PCB retry completed after one early frame skip. Recording passed. Frequent tracking pauses and incomplete geometry remain. See experiments E114 and private local/D12-10-report.html. Replay preview-1797362763773 before another hardware request. Investigate loss around 13.45 and 18.93 seconds, and inconsistent foreground above the PCB. Preserve full data and confidence checks.

## Previous handoff - E113

[D12.1–9 offline implementation](adaptive.md) passed saved Test B replay and normal single-take Finish with marker assist, 414 accepted and 66 withheld. No USB access. D12.10 supervised live validation remains. Private results in local/D12-report.html, d12finish.ply and d12isolate.object.ply. Check marker reliability at steep angles, the dark object, the new overlay and export button. Keep the old recordings read-only.

## Previous handoff - E112

Test B completed, USB idle. See [Test B](hybrid.md#e112--test-b) and experiments.md. The captured Studio version missed the illuminated markers. Revised detection and a separate marker-only reconstruction corrected severe vertical stretching offline. The regular hybrid policy still favors slipping geometry on conflict. Next work should gate fusion on observable geometry and persistent marker disagreement, then validate with the saved take before another physical scan. The dark tape measure is incomplete. Private outputs local/e112-comparison.html and local/e112-corrected.ply.

## Previous handoff - E111

[D11.6–D11.10 marker assist](hybrid.md) is opt-in. Offline ambient motion, Rapid negative controls, composite conflict and missed-pose tests, paced GPU replay and single-take Finish exercised. 125 workspace and 3 GPU tests passed. No device access during E111. Next step is a supervised RapidFill take with real stickers and depth in the same scene. Launch the new build for that check. Prior open Studio instances can predate these changes.

## Previous handoff - E110

Physical [marker motion](refinement.md) A1–A4 recorded. Six stereo marks, 487 of 519 poses accepted after offline recovery, including every frame with at least five candidates. Camera and IMU stopped, USB channel 0 idle and quiet. No lights or calibration changes. Next test marker-assisted geometry against feature tracking on a supervised Rapid take. Existing Studio process may predate the release binary.

## E109

[D11.1–D11.5](refinement.md) are opt-in offline experiments. See experiments.md for E109. Alternating Test A observations improved to 74.7% within 0.05 on common cells, with lower coverage. Two can fits still differ by 1.92. No physical scan or calibration change. Next validate irregular marker tracking during motion, independent sweeps and a known step artifact.

## E108

Studio [Fine crop](native.md) now supports experimental 0.05 pitch. See E108 in experiments.md for the can split and synthetic staircase. Only 69% of paired cell depths agreed within 0.05 between alternating subsets. No absolute accuracy claim. Next use a calibrated step artifact and independent captures. No device changes.

## E107

[D10.6–D10.8](native.md) shipped as optional single-take offline Fine crop and GPU detail benchmark. See E107 in experiments.md. Use 0.25 to inspect, keep the full coarse mesh. Fine sampling leaves gaps and is not proof of physical accuracy. Next useful evidence is an independently measured relief target. No hardware or calibration changes.

## E106

[Stationary marker checks](board.md) replaced the proposed paper wrap. The centered factory grid passed all cameras. See [measurements](experiments.md) for limits. No calibration writes. Next test native stereo sampling versus the half-height preview and finer bounded volumes.

## E105

[Unwrapped can Test A](experiments.md) completed on E104 with USB idle and lights-off acknowledgement. New lower body estimate 68.81 differs from the previous 66.47. Repeatability remains open. For a future supervised comparison match initial range and keep height and pitch steady. No Test B capture yet.

## E104

D10.1 to D10.4 implemented and checked offline. See [can benchmark](volume.md) and [synthetic tests](experiments.md). Workspace tests 110 passed plus explicit GPU check. Relaunch Studio normally before the next supervised check. Need a new scene to validate generalization and live viewport behavior. An actual diameter and a matte paper wrap comparison would distinguish size bias from coverage. Keep factory cooling and existing optical limits.

## E103

[Can replay, tracking and live fusion](volume.md). One supervised USB take completed and both lights went out. The still-open Studio may be the previous build. Relaunch normally before another supervised scan. Current release adds calibrated scanner view and foreground weighting validated offline. Do not infer dimensional accuracy or surface completeness from acceptance. Next priorities are missing foreground depth, independent scene validation and reliable cross-take registration. See [Studio](studio.md) for preview recording semantics.

## E102

[Extended USB trial](volume.md) verified 30 seconds at 40 Hz and 1199 accepted frames. Operator observed intermittent white light and confirmed shutdown. No second taps. Physical pause remains untested. The first project failed across a changed view. The independent extended recording succeeded. Preview saturation fixed and replayed. Restart Studio normally before future tests to load the preview fix.

## E101

[D8.1, D8.2 and initial D9](volume.md) add prepared timing, supervised 4/12/30-second scan budgets, early pause with a dark tail, live preview continuity and short-gap tracking recovery. Offline work only since E99. Run the updated release build for the next supervised four-second dual-light check. The previous Studio instance may still be open. Close it normally before starting the new binary. Verify shutdown before any extension.

## E100

[Volume projects](volume.md) covers D7.2 and D8. E99 ended idle. Owner requested offline work only after the first sweep. E100 replay tracked 159 usable pairs and exported checked meshes. No new physical run. Future supervised checks include prepared tap latency, simultaneous IR and white response, pause and real second-take alignment. Preserve existing cooling and stop checks.

## E97

[Tracked mesh](tracked-mesh.md) covers D6.2 and D7.1. One supervised Rapid recording is available for replay. First live run lost 44 frames. Corrected replay tracked 159/159 useful pairs and reproduced the same mesh and poses in Studio and CLI. Scanner idle. Next validate a second scene, improve drift and add multi-view fusion. Physical rate remains 40 Hz.

## Previous handoff - E95

[IR Rapid](rapid.md) verified at 40 stereo Hz in four supervised runs including motion. USB idle. 90 Hz is a host benchmark only. Next preserve synchronized inputs for offline tracking and validate higher device rates only with corroborated supported modes. No open-ended IR or laser tests.

## Previous handoff - E93

[Dense stationary reconstruction and live depth](live-depth.md) passed replay and supervised USB checks. Scan app open at last validation, scanner idle. Live ambient at reference exposure lacked texture in this setup. The IR preview produced seven usable clouds during one pulse. Next validate sustained useful depth before relying on tracking. No continuous IR authorization. Native scale remains unverified.

## Previous handoff - E91

[Stationary USB capture and reconstruction](stereo.md) passed on seven illuminated pairs. Inspect foreground rejection before tracking. Native scale remains unverified.

## Previous handoff • E90

[Single-pair stereo](stereo.md) works on saved IR data. Verify a supervised stationary USB scan before moving to tracking. No laser, Wi-Fi geometry or firmware changes.

## Previous handoff • E89

[Studio](studio.md) starts the desktop app. Offline session review works. New Studio USB recording awaits live verification. Next build native single-pair stereo geometry.

## Previous handoff • E88

Calibration work is parked until scan app integration. Require 40/40 in each camera. See [UX handoff](calibration-ux.md). No pending calibration sweep. Preserve FAST.

## Previous handoff • E87

[C5 and C6](partial-board.md) passed offline checks. Windows and the Rust CLI saw no scanner via USB at preflight. Preserve FAST.

## Previous handoff • E86

[Steady white](steady-white.md) completed all 15 views in 84.111 s. Light off and quiet USB confirmed. Keep FAST. Improve partial-view feedback for the left tilt before retiming.

## Previous handoff • E85

Read [feedback and startup](calibration-feedback.md). E85 A completed 15 positions, five selected replacements and a local candidate in local/e85a. Hardware idle verified. Keep FAST active. Recheck stationary white illumination separately before considering it for sustained use.

## Previous handoff • E84

See [guided calibration](guided-calibration.md). E84 B captured all 15 positions in 20.799 s with distance rings in every quadrant and partial tracking. local/e84b contains private observations and a limited candidate. Keep the factory profile active. Automatic post-stop fit added afterward and checked offline. 76 tests passed. Continue physical validation before adoption.

## Previous handoff • E83

Read [guided calibration](guided-calibration.md). C3/C4 ambient USB guide completed 15 real poses under local/e83d. The resumed -UntilDone run stopped automatically. No camera profile was applied. Compare local/e83-full.json and local/e83-limit-full.json with scripts/calibration-compare.py. Keep the FAST seed active. Next verify new edge poses and independent dimensions before adoption. No reconstruction, laser calibration or firmware writes. 74 tests passed.

## Previous handoff • E82

Read [C1 and C2](board.md) for raw camera axes, board field comparison and the Rust 40-site detector. CLI only. Use complete static poses to prepare C3/C4. No vendor calibration writes. Do not infer measurement accuracy from repeatability. Keep motion work for future visual calibration. 69 tests passed.

## Previous handoff • E81

Read [unified recordings](sessions.md). Both transport paths passed three- and five-second ambient runs with complete motion coverage. Both LED tests produced visible changes. USB restored idle and quiet, scanner AP disconnected. 64 tests passed. Next use the time index for calibration and moving-board validation. Keep firmware calibration intact and respect skipped tests.

## Previous handoff • E80

Read [wireless sensor findings](wireless-sensors.md). 58 tests passed. USB restored to SuperSpeed channel 0 idle and quiet. Independent combined wireless capture and light tests passed. Indicator ACK without visible change. Next integrate mixed capture into continuous recording and visual calibration. No new battery, button or endurance trials.

## Previous handoff • E79

Read [Track A](wireless-results.md). Independent direct Wi-Fi control, cooling, two three-second ambient trials, compressed JPEG replay and loopback verified. 55 tests pass. Wi-Fi restored to disconnected. Check actual USB channel before any health query. No scene reconstruction, extra battery studies, endurance or button repeats. Continue with synchronized sensors and bounded JPEG acquisition.

## Previous handoff • E76–78

Read [SDK scope](sdk-review.md) and [wireless plan](wireless-plan.md) first. These supersede previous test backlog suggestions. 52 tests pass, live recording and offline replay verified. Start W0 offline before requesting cable changes. Separate board calibration with simultaneous IMU from wireless work. Endurance and battery studies removed. No further button or lighting repeats requested.

## Verified

Rust 1.95 on Windows 10 Pro x64. Twenty-eight offline tests passed. The saved keyboard scan audit matches EXStar metadata. USB configuration was readable with vendor apps running. Rust also claimed and released interface 2 three times with EXStar closed. After power cycling, three further claims succeeded at High speed with 512-byte packets. E06 repeated that result on the same cable and port with no later Windows arrival timestamp. In E07 EXStar opened on that same connection and confirmed USB 2.0. E08 restored SuperSpeed with 1024-byte packets despite a visible USB 2.0 warning. E09 confirmed USB 3.0 preview with negligible USB NCM and Wi-Fi traffic. E10 measured SnSyncService other I/O falling from 145.5 MB/s to 453 B/s after preview stopped on the same link. See [experiment history](experiments.md). E11 found no spontaneous bulk data or HID report with a button press. E12 verified direct status and camera limit queries, including a transient 0 → 1 → 0 state change. E13 matched 6,477 prior headers offline. E14 obtained live grayscale texture via Rust over USB with vendor services and processes absent. No depth yet. See [Track A and manufacturer inquiry](acquisition.md).

## Hardware first

E15 succeeded after power cycle without EXStar. E16–18 added physical key gestures, camera ranges, IMU switch, raw telemetry and a bounded monitor. USB re-open succeeded after manual disconnect. See [hardware inventory and acceptance criteria](hardware.md). Reconstruction is deferred by owner request.

E19–24 matched two EXStar battery and temperature readings, polled button and session state, verified Wi-Fi association, recorded 0x84 motion data and demonstrated texture light, interleaved UV color and IR speckles in both cameras. See [test procedures](hardware-trials.md) and [results](experiments.md). Use CLI only. The first texture plane was black in all 22 measured bursts. Watch for changed packet formats after laser mode. Flat mono data in E23 did not recur in the E25 ambient handoff. Require an image-based check even with a valid trigger ACK.

E26–30 added [ambient initialization checks](initialization.md). Cold, warm, USB reconnect, two controlled early stops and post-laser recovery passed. A post-IR texture timing anomaly failed the first check. Four later checks passed, including a repeated vendor handoff. Keep the strict check. E31 found that channel 1 persists after Wi-Fi. With wireless ownership ended, use the documented -ReturnFromWifi path on idle channel 1.

E32–34 cover [camera controls and cooling](camera.md). Fan target 102, actual field 255, no blockage reported. Airflow and RPM remain unverified. Keep emitters off until cooling is independently established.

1. E34 reproduced an initial texture interval of 514 with a phase change of 14. Check when settings take effect and preserve strict validation. Verify normal laser transport and paired stop separately. No custom blue laser activation implemented.
2. Check charging transitions, voltage and current units, thermal slots, sensor scale, long-duration capture and controlled recovery under normal operation. Keep protections intact.
3. Resolve wireless streaming and network modes separately from Wi-Fi association. Review unsupported items and evidence before reconstruction.

E35 · B1 [idle fan pulse](camera.md) gave three transient 102 → 127 → 102 readbacks and two reported pitch rises. Actual field remained 255. No sustained speed or airflow measurement. 29 offline tests passed. Continue monitoring stock cooling during ambient work.

E36–38 · B1.3–4 [procedure](camera.md). Target reversion consistent with periodic refresh. No direct fan commands in seven logged EXStar capture windows. Ambient runs passed through 8 s twice after improving USB handling, no speed change observed. Preserve firmware cooling. Airflow, sustained load and illuminated behavior remain open. 30 offline tests passed.

E39 · B1.4b [continuous streaming](camera.md) passed supervised ambient 15, 30 and 60 s profiles. Peak Windows working set below 48 MiB. 429 cooling samples, no fan target change or blockage. Final idle. 33 offline tests passed. No illuminated load characterization yet.

E40–41 · B1.5 short tests passed. EXStar reference and monitored Rust pulses documented in experiments.md. Use scripts/Test-MonitoredOptics.ps1 with operator present and the setup in camera.md. Sustained illuminated cooling remains unverified. 34 offline tests passed.

E42–44 · B2 ambient tests characterized exposure order, mono gain, phase shifts and mixed frame rates. See camera.md before Test-CameraSteps.ps1. Last split-reset passed. Next use a brighter steady target, then controlled reconnect and cold-start tests. 36 offline tests passed.

E45 · Chart detected on three cameras. Corrected 64-pixel mono wrap, re-decode old images before geometric comparison. Need wider framing for common outer patch coverage. Reference restored. No reconstruction.

E46 · Full chart visible. Stationary mono 8000/400 and brief white texture pulse improve corner repeatability under overhead LEDs. See camera.md for active white chart procedure. Reference restored, idle. White balance and texture exposure under the pulse remain open.

E47 · Printed 100 mm bar measured 100 mm. Reported chart distance 326 mm. Use trial 11 after small chart movement. All three views complete. Ambient only, idle.

E48 · At the 326 mm setup texture 2000 gave highest checker contrast twice. See camera.md for offline color-frame preview and supervised white chart syntax. Reference restored, idle. 38 offline tests passed. EXStar hardware white balance write logged historically. Readback, auto control, gamma and matching vendor output remain open.

E49 · Owner completed EXStar board and separate white balance calibration. See [calibration observations](calibration.md) before using cached files. Binary poses changed while readable files lagged. Next verify read-only gain retrieval after vendor release of USB. No independent device writes.

E50 · B2.6 direct in-stream read verified twice, 107/128/100 versus E49 immediate 113/128/105. Idle status 252. See camera.md. Owner power cycle verified. Four sessions returned identical RGB bytes on 20/20 live reads. Saved device calibration remains unverified. 39 offline tests passed. EXStar closed, camera stopped.

E51 · B2.7 verified saved gains, active read availability, live write and restore, image response and two trigger restarts. See calibration.md and camera.md. Recheck gains after START. One failed early trial recovered and retested. 41 offline tests passed. EXStar closed and device idle. No recalibration.

## E60 • Current handoff

45 tests, format, lint and release passed. USB idle and quiet, vendor apps closed during acquisition. See [SDK verification](sdk-verification.md) for E52–60 and [remaining tests](sdk-test-plan.md). Next H01 blind sound slots, H02 buttons and H03 LED observations. Reapply manual settings after AE. A single reset left the texture too bright. The README keyboard location changed format and the original audit cannot be reproduced there. Keep reconstruction deferred.

## E75 • Previous handoff

See [owner-assisted results](physical-tests.md) for E61–75. 47 tests pass. EXStar closed, Wi-Fi restored to disconnected, USB SuperSpeed channel 0 idle and quiet. Direct Wi-Fi dropped during walk. H13 deferred and H15 unavailable. Next prioritize the first texture interval anomaly, paired button semantics and offline USB recording reliability. No reconstruction, laser control or calibration writes. Keep the gates in the test plan.
