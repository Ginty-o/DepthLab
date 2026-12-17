# D6.2 and D7.1 · Tracked USB sweeps

For an operator-selected duration and one project rebuild see [Continuous USB scanning](continuous.md). The original short trials below still apply to their named profiles.

## Reproduce

Build the locked release workspace. Studio opens the latest preview recording first. Select a native IR recording and use **Track + mesh · GPU**. Replay runs at the nominal native cadence, then an offline pass uses every complete pair. A live preview drop does not discard the recorded input. Use a fresh stem for CLI replay.

~~~powershell
./target/release/depthlab-studio.exe --mesh local/preview-1797350459732.dlfr local/rebuild.ply
./target/release/depthlab-studio.exe --replay-depth local/preview-1797350459732.dlfr
~~~

For a new supervised scan, follow [Rapid](rapid.md) with the same four-second IR limit, fan checks, clear optical path and shutdown requirements. Check IR, Record + mesh, Short exposure 650 and the monitoring acknowledgement. Choose **Scan + mesh**. Hold a matte object with depth variation stationary, move the scanner slowly with overlap and return toward the last good view if lost. Esc stops acquisition. Wait for USB idle and offline processing. No need to start Hub. Allow 2 GB free per run. Use Refresh library to find the saved take.

- New Rapid DLFR0002 tags 3 and 4 encode USB reference and short exposure requests. Original 1 and 2 remain USB ambient and Wi-Fi. Old readers reject new tags. Native stereo and sparse texture, 800 Hz nominal raw motion and cooling blocks share the existing bounded writer and checksum. The publisher keeps a partial file on error. No commands for faster physical triggering.
- Review the frame CSV and poses.csv alongside the recording. Pose maps rectified left camera to the first accepted rectified camera using translation and quaternion xyzw. IMU bracket columns use native ticks. PLY vertices are transformed back into the original left camera basis. Replay requires the same local E49 after/FAST profile. The recording does not embed it. Weak means insufficient points. Lost means registration failed. Neither contributes geometry.
- Full PLY and PNG show all connected triangles. The largest.ply and largest.png companions use the largest component by face count, which can include background. Studio shows the full mesh with orbit, clipping and picking. Replay output names use the time of processing. Original scans stay unchanged.
- Projective point-to-plane ICP uses robust weighting, a weak previous-pose prior, normalized rotations, a keyframe at 12 native units or 0.065 radians, and rejection for poor conditioning, overlap, residual or excessive jumps. Motion sensors provide independent checks only. Fusion averages compatible depths in the first view, one vote per ray per accepted frame. It excludes large jumps and unsupported triangles. This is an open surface with holes. It cannot represent a backside behind a foreground sample or recover globally after loss. Scale and drift require independent measurements.

## E96 · Rate envelope

Seven E91 pairs cycled in RAM for three seconds per rate with slope matching. Before adding tracking, 40, 60, 75 and 90 Hz delivered 120, 180, 225 and 270 pairs without drops. At 90 Hz median/p95 latency was 15.72/31.29 ms. At 120 Hz 334/360 were processed. A second pass dropped 51 at 120. The current rate test includes tracking only at 40 Hz, measured 120/120 at 19.60/21.98 ms during development. The 90 Hz processing result excludes tracking and sensor I/O. At 90 Hz with one texture per 27 pairs the estimated payload is 361 MB/s. [D6.1](rapid.md) covers transport limits. No matching sensor or higher supported timing found in installed vendor text settings. Readout, exposure sequencing, trigger support and headroom above physical 40 Hz remain unresolved.

## E97 · Supervised moving capture and replay

One USB 650 requested exposure sweep. 962070578 bytes, 240 left, 239 right, nine color, 7470 IMU samples, 25 cooling reports. No uncovered timestamps, missing IDs, matched pair gaps or queue drops. Final unmatched left and 679936 partial bytes reported and excluded. Color spacing was six intervals of 6750 and two of 7000 ticks. Both observed spacings are recognized in Rapid only. CPU peaked at 37 C, target 102, fan feedback raw 255, IR off acknowledgement 4007 ms, verified idle. No follow-up emission.

First live attempt tracked 115 then lost 44. Iterated single precision quaternion composition accumulated norm error. Renormalizing each rotation restored 159/159 on saved inputs. A stronger prior degraded synthetic accuracy, so reduced to 0.00015 times correspondence count. Final replay tracked 1557–1715 consecutively, with 36 weak before and 44 after. Median plane RMS 0.347, maximum 0.553 native units. Pearson correlation of changes in quaternion y against mean raw axis3 over 31 non-overlapping five-frame intervals was 0.99984. This supports angular timing on one sweep only. Translation, absolute orientation, metric accuracy and a fresh live run remain unverified.

Studio replay and CLI gave identical SHA-256 hashes for full PLY and pose CSV. 152444 vertices and 285245 triangles, largest component 79739 and 156179. Checked finite coordinates, triangle indices and no orphan vertices. Synthetic curved surface recovered a known rigid transform within 0.2 units and 0.001 radian, rejected a plane, empty set and large jump, then recovered. Old stationary takes produced seven accepted frames each.

Next prioritize multi-view volumetric fusion, independent loop and drift checks, keyframe relocalization and a rolling map preview. Compare the corrected tracker on a new supervised target with relief before extending the active scan window. No change to calibration, firmware or optical protections.
