# Experiment log

## E01 · 2026-12-14 · Saved scan replay

**Question** — Can Rust recover all depth observations without a vendor library?

**Method** — Run the README audit and frame commands on the keyboard and desk recording from EXStar Hub 2.1.0-14. Compare XML Count and AllFrameVaildPointCount with the audit. Compare PNG hashes for frame 240 from the prototype and workspace builds.

**Results** — 1,626 frames. 179,910,244 positive finite samples, zero empty frames. Counts matched the saved metadata. PNG output was byte-identical. The prototype also read the last frame at index 1625.

**Observed format** — Single frame0 group, far mode. DepthImg_N.dat stores up to 500 frames each, 640 × 512 little-endian f32 samples per frame. Four chunks contained 500, 500, 500 and 126 frames. Finalized size is 1,310,720 bytes per frame. File preallocation during capture makes live file length unreliable.

**Limit** — One recording. The match establishes consistency. Units, pose availability, projection and tracking loss behavior remain unverified.

## E02 · 2026-12-14 · USB descriptor baseline

**Method** — Windows reported WinUSB present and healthy. EXStar Hub and scanservice were running. Ran the original and workspace release binaries with the usb command. No interface claims or vendor commands.

**Result** — Both reported product Einstar2, VID/PID 2207:2001, interface 2, class 0xff.

| Endpoint | Host direction | Transfer | Max packet |
| --- | --- | --- | --- |
| 0x83 | In | Bulk | 1024 bytes |
| 0x02 | Out | Bulk | 1024 bytes |
| 0x84 | In | Bulk | 1024 bytes |
| 0x03 | Out | Bulk | 1024 bytes |

Endpoint roles, exclusive access and independent capture are unknown. Repeat without vendor host processes.

## E03 · 2026-12-14 · Earlier wireless observations

Windows showed two TCP connections owned by SnSyncService. Short adapter-wide samples averaged roughly 169 Mbps inbound in preview and 56 Mbps during recording. These rates cannot establish encoding or where depth is computed. The [connection guide](https://docs.shining3d.com/exstar-hub/latest/einstar2/en-us/pc-match/) describes the scanner hotspot.

## New entries

Include ID, date, question, setup, versions, repeatable procedure, result, limitations and next check. Keep personal data outside Git.

## E04 · 2026-12-14 · Claim interface with EXStar closed

**Setup** — Same Windows PC and connected scanner as E02. EXStar closed without a power cycle. Windows process and service names, service display names and executable paths showed no matches for SHINING 3D, EINSTAR, EinScan, EXStar or known scanner helpers. Microsoft WinUSB reported OK.

**Method** — Run the release binary with `usb`, then `usb --check-claim` in three separate processes, then `usb` again. The explicit check matches one Einstar2 device, VID/PID 2207:2001 and vendor class interface 2. It opens the device, claims that interface and drops both handles. No endpoint transfers or proprietary commands.

**Result** — Three successes. All four descriptors matched E02 before and after. Windows still reported OK. This establishes repeatable host access in the current session. It does not show independent initialization or frame delivery. Repeat after a device power cycle with EXStar closed.

## E05 · 2026-12-14 · Cold-start USB access

**Setup** — User power cycled the scanner with EXStar closed. Windows reported a recent USB arrival, WinUSB healthy, and zero matching vendor processes or services in the E04 checks before and after testing. Vendor applications remain installed.

**Method and results** — Repeated E04 on the release executable. Three independent processes claimed and released interface 2 successfully. Both descriptor reads showed 2207:2001, class ff, bulk inputs 0x83 and 0x84 and outputs 0x02 and 0x03. All four reported 512-byte maximum packets compared with 1024 in E04. Added nusb link-speed reporting and rebuilt. The current connection reported High (480 Mbit/s nominal). E04 did not directly measure link speed.

**Interpretation** — Interface access survived a power cycle without opening EXStar. No vendor commands, image transfers or throughput tests. The cause of the link change is unknown. Compare with the supplied cable directly on a USB 3 port before acquisition benchmarks.

## E06 · 2026-12-14 · Same cable and port recheck

The user confirmed the same cable and port. At 15:51 local, the composite device and its interfaces still showed the E05 arrival timestamp (15:45:17). Count this as a follow-up observation, not an independently verified new enumeration.

Repeated E04 with no matching vendor processes or services detected. Three claims and releases succeeded. All descriptor checks reported High and 512-byte bulk packets. WinUSB status OK. The same composite device also exposed a USB NCM adapter reporting Up. Its role is unconfirmed. No scanner commands or throughput tests.

For a distinct trial, verify a newer arrival timestamp before comparing speeds. Record connector orientation and whether the scanner was powered throughout.

## E07 · 2026-12-14 · Start EXStar on the existing USB link

**Setup** — Same cable, port and powered device as E06. User launched EXStar Hub without replugging and saw a slow-port warning. Eight vendor processes were present. Read descriptors only, without claiming the interface.

**Evidence** — Windows last arrival remained 15:45:17. DepthLab still reported High and four 512-byte bulk endpoints. At 15:53:26 the vendor scanservice log explicitly identified USB 2.0. Later UI log entries reported "not wired". Wi-Fi was disconnected. No established EXStar TCP session was visible on the USB NCM adapter and its byte counters did not change across three observations. No preview or scan was tested.

**Conclusion** — Launching EXStar alone did not renegotiate this link. USB device detection succeeded but scan readiness was unconfirmed. No evidence here establishes the transport used during healthy wired capture. Next repeat after a cable reconnect with EXStar open as described in the [wired connection guide](https://docs.shining3d.com/exstar-hub/latest/einstar2/en-us/pc-match/).

## E08 · 2026-12-14 · Same-port reconnect while EXStar stayed open

User kept power on and reconnected the same cable to the same port. EXStar still displayed a USB 2.0 warning. The vendor service logged Disconnect at 15:56:07 and Connected at 15:56:13, bracketing Windows arrival at 15:56:12. Eight vendor processes were present. No interface claims or scanner commands from DepthLab.

Three release CLI usb inspections showed Super (nominal 5 Gbit/s) and 1024-byte bulk endpoints. The USB NCM adapter reported 3.8 Gbit/s versus 426 Mbit/s in E07. No established TCP connection on that adapter was observed. Wi-Fi was disconnected. No throughput measurement.

The last explicit scanservice USB 2.0 query seen was at 15:53:26, before reconnect. The UI log continued to report "not wired" after reconnect. A stale warning is plausible. Vendor scan readiness and transport remain unverified. Preserve this connection and check IR Rapid preview next. One successful reconnect cannot isolate whether launch order mattered.

## E09 · 2026-12-14 · IR Rapid preview on SuperSpeed

User reported live preview. EXStar scanservice logged capturePreview at 15:58:26 and a successful USB type query identifying USB 3.0 at 15:58:30. Same Windows arrival as E08. DepthLab reported Super and four 1024-byte bulk endpoints before and after sampling. Eight vendor processes running. Descriptor reads only, no claims or vendor commands from DepthLab.

**Method** — Compare per-adapter byte deltas over five intervals totaling 10.16 seconds, then repeat during five one-second Windows performance counter samples. Check EXStar-owned connections and loaded USB libraries.

**Results** — USB NCM received 342 bytes and sent zero in the first window, then zero both ways. Wi-Fi was up but received only 592 bytes and sent 157, then received 150 and sent zero. No scanner-network TCP session observed. Earlier E03 Wi-Fi preview was about 169 Mbit/s inbound. Both SnSyncService and scanservice loaded WinUSB. SnSyncService averaged 145.5 MB/s of process-wide IO Other Bytes/sec (141.8–148.5 MB/s). The USB bulk counter yielded no samples.

**Interpretation** — Neither network adapter carried a sustained preview stream. Direct USB is strongly favored. The process counter includes other operations and cannot establish wire throughput, endpoint roles or frame encoding. Compare SnSyncService idle versus preview on this same link, then verify independent acquisition separately.

## E10 · 2026-12-14 · Idle after USB IR Rapid preview

**Control** — User stopped preview with scanner powered, EXStar open and USB unchanged. Same Windows arrival (15:56:12), same EXStar Hub, scanservice and SnSyncService PIDs as E09. Before and after sampling DepthLab reported Super and all four 1024-byte bulk endpoints. No interface claim or vendor commands.

**Method and results** — Repeated E09 on the idle device. In 10.15 seconds USB NCM received 0 B and sent 167 B. Wi-Fi received 300 B and sent 56 B. CPU time deltas as a percentage of 24 logical processors rounded to 0.00% for scanservice and SnSyncService versus 12.24% and 0.73% in E09. In the following five one-second Windows IO Other Bytes/sec samples, SnSyncService averaged 453.3 B/s (452.6 to 454.3), down from 145.5 MB/s, and scanservice averaged 372.2 B/s. USB NCM was silent, Wi-Fi received 442 B and sent zero.

**Conclusion** — SnSyncService process I/O was about 321,000 times higher during preview on the same connection. Strong association with acquisition, consistent with direct USB. This counter cannot identify the endpoint, payload, wire rate or where depth is computed. No new scanner frames acquired by DepthLab.

## E11 · 2026-12-14 · Standalone USB input and button check

EXStar closed, no matching vendor processes or services at pre/post checks, SuperSpeed throughout. Active interfaces and procedure in [Track A](acquisition.md). The five-second idle check and follow-up 30-second reads returned no data. User reported flashing blue and no visible reaction. An initial HID attempt refused duplicate entries caused by double enumeration. Discard that HID trial.

After removing duplicate enumeration, the scanner-specific HID collection was confirmed open from 16:10:07 for 60.06 seconds alongside two consecutive 30-second bulk checks starting 16:10:08. User confirmed one brief button press during the window. Zero HID reports, zero completions or bytes on either bulk input, including shutdown. Device status OK and interface 2 could be reclaimed afterward. No vendor commands or payload storage.

The tested state does not provide a free-running or simple button-started stream on these inputs. A host startup exchange is plausible. No conclusion about command format, firmware capabilities in other states, or SDK availability follows from silence alone.

## E12 · 2026-12-14 · Vendor startup and direct Rust status

Launched EXStar normally over SuperSpeed. TX2 log showed HID open at 16:15:12.488, status query, channel open, camera properties, heartbeat thread, state machine and successful callback by 16:15:12.883. The user closed the app and restricted direct work to status. Zero vendor processes/services detected at test start. No camera trigger, illumination, channel setter or firmware actions.

The native Windows HID write completed with 255 bytes despite the vendor log showing 256 padded bytes. Adapted the buffer and required validated replies. Both camera maxima matched the vendor log (1536 × 1264 and 1920 × 1200). Paired TX2 log labels resolved field order before the final timing test.

Method in acquisition.md. Initial channel/state 0/0. Camera size queries followed by status samples at about 0, 0.5, 1, 2 and 3 seconds gave 0/1. At 4, 5, 6, 8, 10 and 12 seconds the values were 0/0. Reply times 1.4–3.7 ms in this run. Status polling alone did not sustain state 1. This is evidence of transient device state, not proof of readiness. No cold boot between vendor and Rust sessions.

## E13 · 2026-12-14 · Offline validation of earlier E09 TX2 headers

Run the release trace command against the 15:53:17 SnSyncService log. All 6,477 logged headers matched the type, sensor field, frame index and declared size labels. Type 0 accounted for 3,231 entries and type 7 for 3,246. No live frames were read. Healthy EXStar sessions showed 30 ScanIndication requests in a 30-second idle sample and 60 in a 60-second preview sample. These observations do not prove the heartbeat mechanism.

## E14 · 2026-12-14 · Direct ambient images

User authorized physical image trials aimed at a wall with a ledge. WinUSB SuperSpeed, zero vendor processes/services at checks. No power cycle between EXStar and these tests. No illumination enable, firmware, calibration or driver changes requested. Local trial directories wall01 through wall07 are ignored.

1. TX2 HID stop preflight, off requests, trigger ratio 1/1 and stop 0/0 acknowledged. No bulk completions at 850 ms or 2.6 s. Adding channel open, camera mode and period still yielded zero.
2. Local inspection of the installed TX2Plugin 2.4.1 wired connect and disconnect paths identified the paired 10-byte camera pipe operations on OUT 0x02 with a 100 ms pause after initial close. Adding them yielded 12,532,803 bytes on IN 0x83 in 88 ms. First pair ID 3298. No vendor binary loaded into DepthLab.
3. Set the two exposures observed in E09 (3000 and 2000). Trial 05 began with 1,096,769 fragment bytes before pair 3300. Later texture 3374 revealed the diagonal ledge. Trial 06 yielded 100,601,691 bytes in 698 ms. Even with state 0, subsequent reads drained queued bytes. The two type 0 planes were very dim.
4. Added bounded pre/post drains. Trial 07 drained zero before, recorded 100,601,691 bytes on 0x83 in 730.764 ms and zero on 0x84. Stop acknowledged. Drained 9,484,419 additional bytes, then observed state 0/0 and zero completions on both inputs over 2.02 s. Rendered texture 3405 and mean of 3400–3405. Distinct diagonal edges visible. No scene change test, depth, cold start, long session or clean-machine proof yet.

## E15 · 2026-12-14 · Cold startup

Owner power cycled scanner. Last USB arrival changed from 15:56:12 to 16:37:45. EXStar stayed closed, zero matching processes/services, SuperSpeed. E14 procedure into local/cold01. Status 0/0. First paired sensor ID 12 and texture ID 1. Read 100,601,691 bytes in 761.484 ms, drains 0/9,484,419. Stop acknowledged, status 0/0 and both inputs quiet over 2 seconds. Texture 13 and mean 8–13 show a shifted view of the ledge. One device and Windows installation with vendor software installed. No cold boot of the PC.

## E16 · 2026-12-14 · Fixed health and camera queries

Read-only inspection of TX2Plugin 2.4.1 identified health and key request constants and named reply field accesses. E09 startup labels supplied mode, switch and camera range requests. See hardware.md for offsets. Direct checksums and shapes passed. Health first returned level 54, current 890, voltage 3808, temperatures 35/28/33/33/0. Owner saw green battery and flashing blue connection light. Breathing vs steady unknown. No simultaneous UI value. Earlier scanservice callback had batteryPower 58 and chargeStatus 0. Values are time-separated. Raw ranges match prior vendor logs. No IMU or lighting enable sent.

## E17 · 2026-12-14 · Button polling and manual disconnect

EXStar closed. Two 60 s windows each yielded 1,153 samples. Owner clarified actual order minus, scan, plus for both. Tuples 001, 100, 010 then 001, 100, 030 with idle between. Plus hold persisted 1,979 ms. Third window idle. Final double taps Scan, plus, minus gave 200, 020, 002 at 29,633, 32,913 and 36,194 ms. Each returned idle by next sample. Manual unplug ended the query with Windows error 31. User confirmed reconnect. Arrival 16:43:09, SuperSpeed, no matching vendor processes/services. Fresh CLI handles returned idle keys, camera mode and IMU switch 0, level 52, channel/quality 255/255, init flags 15 vs earlier 27. No automatic restart tested.

## E18 · 2026-12-14 · Health monitoring

No vendor processes/services. Run usb --monitor then wait five seconds and query --status. Twelve CSV samples over 11,075 ms. First health read bracketed by state 0 then 1. Remaining samples stayed 1, final separate status 0. Compare E12 status alone. Level 52, charge code 0, voltage 3832–3835 and current 287–378 raw. Radio fields now 2 and 98–99. No inference of active WLAN connection. Local CSV excluded from Git.

## E19 · 2026-12-14 · External comparisons

Two associations using the saved scanner profile with idle Windows Wi-Fi. Each negotiated 802.11ax, channel 44, signal 100%, 1201 Mbps in each direction, preferred IPv4 /24. Released after each test, returned adapter to disconnected. USB health read channel 2 both times and quality 99 then 97. Do not label this as literal channel or Windows signal. Association does not test data throughput, independent wireless capture or home network mode.

16:52:42 DepthLab level 51, girder 29, CPU 36, charge and USB codes 0, quality 98. After Rust released USB, launched EXStar. Its scanservice callback reported 51, 29, 0, 0, quality 99. Owner read 51% and 29°C on screen and firmware 1.71. Post-close 51, girder 30. One numeric agreement supports the UI mapping but no charging transition or current calibration.

## E20 · 2026-12-14 · Vendor laser reference and handoff

Owner ran one Laser Scan preview. 16:55:20.023 first laser mode 1, 16:56:11.563 laser mode 0. Two enables inside one session are not two previews. Verified 4,734 headers with trace, including 4,638 kind 4 sensor 4, 88 kind 1 sensor 4, two kind 4 sensor 0 and six kind 0 sensor 16. PointLine ID warnings at 20.055 and 20.109 with 7292 → 7294 in the kind 4 sensor 4 sequence. No later such warnings. This verifies the host sequence and packet mode, not projected line visibility or standalone laser enablement.

First standalone ambient test after EXStar returned mixed packet formats, missing full mono pairs. The CLI test stopped at validation. Restoring E09 full-frame mode before triggering restored the expected strides. This setup is now explicit even for ambient. No changes to firmware or factory data.

## E21 · 2026-12-14 · IMU isolation

TX2 wired query thread references 0x84. With EXStar closed and switch off, baseline quiet for 250 ms. Two 2 s enable windows gave 161 × 228 bytes each, zero tail and off readback. Type 6 declares 164 bytes. Prefix 04 3d a0 00 then ten records of 16 bytes. Decode two LE words followed by signed LE accelerometer XYZ and gyro XYZ using plugin labels. The two words taken high then low step by 12 or 13. Saved envelope is host elapsed microseconds u64 LE and payload length u32 LE before each transfer. About 804 samples/s observed. No claim of calibrated units.

35 s run returned 28,160 samples, largely still. A five-second check caught state 1, later idle/quiet and IMU off. 75 s run returned 60,330 samples over 75.005 s with zero other counter steps. Owner tilted twice rapidly. First packet was already moving. Peak gyro norm 11,675 raw in first second vs 129 peak in first stationary test. Distinct gesture count not established. No tail, switch 0 and quiet after seven seconds.

## E22 · 2026-12-14 · State and indicator

Two repetitions each of keys, modes, health, limits and ranges from idle. Poll status with 500 ms sleep plus process overhead. All ten changed to state 1 and first returned 0 at 5.205–5.860 s after command exit. Sampling bounds include host delay. Earlier E12 was shorter. Two sequences of the same green ScanIndication used by EXStar, eight messages one second apart and eight seconds quiet, each ended in 1 then 0. Owner saw indicator change then resume flashing. Color unconfirmed.

## E23 · 2026-12-14 · Optical checks before reboot

See hardware-trials.md. With EXStar closed on SuperSpeed, optics02 distant ledge used no explicit texture level, no clear response. On closer case with the observed texture level and fixed gain, optics03 averaged 45.95 → 121.91 → 43.75 raw luma, optics04 43.07 → 118.63 → 44.89. Means use last four complete frames per condition. Exposure and gain moved after trigger for optics04. Case outline visible, banding remains. Luma brightness is not an absolute optical measurement.

IR response absent on case. Two further checks matched E09 duplicate speckle requests, both mono payloads still flat at 1. All 14 captures in optics02–04 and ircheck1–2 stopped and passed idle and quiet checks. Across 440 complete planes no in-stream ID breaks or counter steps outside 499–501. Every first luma plane was black. Skip for visualization. Inspect excludes partial final packets and trims one uncertain mono row. No long-duration camera claim.

## E24 · 2026-12-14 · Cold optical repeat

Restarted SuperSpeed 17:07:22, no vendor services. Case and orange pencil. Same build settings as final two pre-restart IR checks. The reboot coincided with a changed target, so the precise cause of earlier flat frames remains unresolved. Texture ID restarted at 1. Two four-burst series passed idle and quiet. No reconstruction. Observed means below use the last four complete planes per stream. Only the first 1,263 full mono rows after the header are used.

| Trial | Luma ambient / lit / final | Mono 0 ambient / IR / final | Mono 16 ambient / IR / final |
| --- | --- | --- | --- |
| optics05 | 6.10 / 78.56 / 5.94 | 0.88 / 11.93 / 0.87 | 0.86 / 12.53 / 0.85 |
| optics06 | 5.61 / 78.20 / 5.68 | 0.87 / 12.02 / 0.88 | 0.85 / 12.69 / 0.84 |

The projected speckle pattern is visible on both views. During IR, luma stayed near 5.8. During texture strobe, both mono means stayed below 1. Host read intervals were about 450 ms for illuminated tests. Green and blue indicator behavior should be evaluated separately from imaging illumination.

Both texture tests rendered the known orange pencil correctly as 1920 × 1200 Y followed by interleaved UV at half width and height. VU made it blue. Full-range BT.601 is a provisional display transform. Last extra byte and mono framing still unresolved. A staggered start can yield an extra texture or mono frame. Match only complete pairs by ID and counter. Across E23–24, 699 complete planes in 22 bursts, no intra-stream ID breaks or counter jumps outside 499–501. All 22 first luma planes were zero. These statistics exclude unknown strides, boundary fragments and the initial format mismatch.

At 17:10:32 before the second vendor launch, DepthLab read level 54, girder 30, CPU 36, charge code 0, radio code 3 and quality 100. EXStar startup callback gave 54, 30, 0, 3 and 99 respectively for its matching fields. Windows observed channel 48 at radio code 3. Earlier 44 at code 2. Do not assume a linear conversion from two pairs.

## E25 · 2026-12-14 · Second EXStar laser reference

Owner confirmed 54% and 30°C and observed laser on and off. Logged mode enabled 17:11:32.966 and disabled 17:11:36.986. 385 headers including 360 kind 4 sensor 4, 23 kind 1 sensor 4 and two kind 4 sensor 0. Main declared sizes 256–157436, mean 149892.36 vs 256 on the first target. Mode alone does not determine payload length. PointLine warnings at 17:11:34.654 and 17:11:36.966 correspond to 508 → 510 and 716 → 718 in kind 4 sensor 4. These are gaps in a logged sequence, not proof of where frames went missing. Two user-observed vendor sessions now logged. Blue laser verification remains vendor-dependent.

After EXStar exited normally, repeated ambient capture on the new setup returned full mono packets immediately (ID 744) and texture (101), 100,601,691 bytes, nonflat final mono peaks 13 and 7. Idle and quiet verified. The earlier persistent flat signal is not an inevitable consequence of laser preview. Do not attribute it to a single cause.

## E26–28 · 2026-12-14 · Ambient initialization and recovery

See [procedure and acceptance criteria](initialization.md). Stock USB SuperSpeed, static target, no active vendor processes or services during Rust checks. Each normal run here delivered 100,601,691 bytes, 14 matched mono pairs and 13 textures. Each first texture was black. Pre-drain was empty, post-drain 9,484,419 bytes. All runs returned idle with both inputs quiet.

- E26 warm after health query. Waited 4,169 ms for idle. First mono/texture IDs 779/116, then interrupted after 262,144 bytes, drained 7,076,930 and restarted at 835/132.
- E27 owner power cycle, Windows arrival 17:22:15. First IDs 32/1, same controlled interruption and drain, restart 88/17.
- E28 owner unplugged USB while idle at 17:23:23. Absent CLI check exited 1 with no matching interface. Same port and cable reappeared at 17:23:34, scanner still powered. Starts 123/32 and 158/47. Script separately refused to start while EXStar was open.

Saved optics replay accepted 12 bursts from 02, 05 and 06. It rejected all eight flat mono bursts in 03 and 04 and the incompatible layout in 01. Earlier cold and post-laser files also passed. These tests measure stream integrity only.

## E29 · Wired laser handoff

EXStar reported successful preview start and stop. 929 trigger mode 1 headers, laser disable logged 17:25:48.700. No saved points required. After normal exit, two independent ambient checks passed without power cycling. First mono/texture IDs 1133/62 and 1168/77, same counts and drains as E26. This qualifies recovery from vendor preview only.

## E30 · Wired IR Rapid handoff

EXStar logged 238 trigger mode 2 headers (IDs 1203–1440), start and stop returned zero. It also reported a failed color exposure setting of 3000, seen in E09 too. First ambient check failed on texture IDs 92 to 93. Consecutive IDs imply a counter step outside 499–501. Cleanup checks passed before validation. The original diagnostic did not retain the delta. Two follow-up probes without reboot passed at 1497/107 and 1532/122. Added exact delta, stream start and count to discontinuity errors and first texture interval to success output. No attribution to the vendor warning.

The computer-controlled repeat used the latest IR project. UI showed medium and large objects, markers, no texture, 0.50 mm, distance 160–450, quality indicator enabled and auto cutting plane disabled. Brightness was about a quarter of slider travel. Scanner read 54% and 30°C with a recalibration reminder. Live speckles and the case and pencil were visible, 38 fps at one sample, zero recorded frames. The square control was labeled Generate Point Clouds and did not stop preview. Exit confirmation ended the preview after 32.7 s (1,309 mode 2 headers). Avoid this route for timed tests unless the stop action is established.

Vendor log again reported color exposure 3000 failed. Raw selector 08 period changed 50000 → 25000, exposure 2000 → 650 and gain request 400. These are requests, not independent sensor readbacks. No texture was selected, so the warning alone cannot diagnose a color fault. Two independent Rust starts passed with first texture steps of 500, initial IDs 2897/137 and 2932/152. The original anomaly remains unresolved and the threshold remains unchanged.

## E31 · Wireless control session to USB

With USB absent, Windows joined the previously saved scanner access point on 802.11ax channel 48 at 97% signal. Windows reported 1201 Mbps in both directions as link rates only. EXStar still showed disconnected until selecting the last device. Its network channel opened successfully at 17:32:06, connection type 1, error 0. Two established service TCP connections used the Wi-Fi adapter. No preview over Wi-Fi. Closed EXStar normally, waited for service exit and restored the originally disconnected adapter. No profile changes requested.

USB returned at SuperSpeed at 17:32:55. Normal startup refused the retained channel before triggering. Status was channel 1 state 0 even though Wi-Fi was disconnected. A health query failed with device status 246 and temporarily raised state to 1. After idle returned, sending the existing wired selection request alone yielded channel 0 state 0 immediately. Health then passed. A 4,774 ms idle wait preceded the first capture. Both ambient checks passed with first IDs 2967/167 and 3002/182, 500 initial texture ticks. Independent final status 0/0 and quiet inputs. No EXStar or reboot required for USB recovery.

Repeat at 17:35:31 confirmed a second wireless session with two TCP connections. USB reappeared at 17:36:02, again channel 1 state 0. The guarded -ReturnFromWifi -FromQuery run returned 0/0 without a preceding health failure. Health passed after selection. Waited 5,788 ms and then 128 ms for the two successful starts (3037/197 and 3072/212). Both showed 500 initial texture ticks. Final channel and state zero, one second with no completions or tail bytes on either input, Windows Wi-Fi disconnected. The two trials establish recovery after ending an idle vendor wireless control session. Streaming over wireless remains untested by DepthLab.

## E32 · 2026-12-14 · EXStar settings and fan diagnostics

EXStar 2.1.0-14 showed 53% and 30°C matching Rust power size and girder. IR marker project, no texture, working distance 160–450, resolution 0.50 mm, quality indicator enabled, auto plane off. Auto-exposure false in app log. Changed idle brightness 5 → 10 → 5 via EXStar and confirmed restoration in log. No matching exposure or gain writes during idle adjustment. Compared the eight EXStar startup replies for both selectors with independent Rust sizes and ranges. Both agreed on 1536×1264 and 1920×1200, exposure 100–8300 and 1000–3008, gain 0–2380 and 0–4761. Both period replies contained four 100 values. Do not treat those as validated period bounds. Used E30 for level 5 live preview settings. No new illuminated preview because fan speed telemetry remained ambiguous.

## E33 · 2026-12-14 · Ambient response

See [camera procedure](camera.md). USB SuperSpeed, vendor software closed. Owner heard rotation with no obvious airflow and requested direct monitoring. Stock fan controls, all emitters commanded off. Case and pencil. Five starts, 14 matched pairs and 13 texture planes each. First texture black. Summary of last four complete frames on an 8-bit scale follows.

| Profile | Mono 0 | Mono 16 | Texture Y |
|---|---:|---:|---:|
| Reference | 0.874 | 0.864 | 5.980 |
| Mono 650 | 0.776 | 0.793 | 6.300 |
| Gain 0 | 0.871 | 0.846 | 6.131 |
| Texture 1000 | 0.880 | 0.873 | 3.022 |
| Reference | 0.880 | 0.864 | 6.274 |

All 25 samples including 15 during transfer showed target 102, actual field 255, blockage 0. No measurement of fan RPM. Near-black mono images limit interpretation of gain. Saved aggregate evidence only.

## E34 · 2026-12-14 · White paper, unchanged room light

Eight more ambient probes. The table includes E33 for comparison. Offsets are nearest texture minus mono 0 in device ticks. First is the initial texture-to-texture interval. No offset logging in E33.

| Run | Scene | Profile | Mono 0 | Mono 16 | Y | Offset | First | Check |
|---:|---|---|---:|---:|---:|---:|---:|---|
| 1 | Case | reference | 0.87360 | 0.86417 | 5.98042 | — | 500 | Pass |
| 2 | Case | mono650 | 0.77566 | 0.79334 | 6.29972 | — | 500 | Pass |
| 3 | Case | gain0 | 0.87133 | 0.84619 | 6.13092 | — | 500 | Pass |
| 4 | Case | color1000 | 0.87968 | 0.87294 | 3.02151 | — | 500 | Pass |
| 5 | Case | reference | 0.87978 | 0.86432 | 6.27397 | — | 500 | Pass |
| 6 | Paper | reference | 0.87663 | 0.85488 | 6.28192 | 20 | 500 | Pass |
| 7 | Paper | mono650 | 0.78243 | 0.79363 | 6.09252 | 7 | 500 | Pass |
| 8 | Paper | gain1200 | 0.99549 | 0.92899 | 6.46437 | 6 to 20 | 514 | Reject |
| 9 | Paper | gain1200 | 0.98961 | 0.90879 | 6.45137 | 20 | 500 | Pass |
| 10 | Paper | mono4000 | 1.03277 | 0.98232 | 6.10749 | 40 | 500 | Pass |
| 11 | Paper | reference | 0.88153 | 0.86970 | 6.27909 | 20 | 500 | Pass |
| 12 | Paper | color1000 | 0.87788 | 0.87158 | 3.01090 | -480 to 20 | 500 | Pass |
| 13 | Paper | reference | 0.88590 | 0.86907 | 6.29702 | 20 | 500 | Pass |

At mono exposures 650, 2000 and 4000, settled offsets were 7, 20 and 40 ticks respectively. An offline header check of prior optics files found 218 nearest comparisons within half a frame, all +20. Do not infer physical timing units. Run 8 changed from +6 to +20 between texture IDs 335 and 336, yielding 514 ticks against steady 500 mono intervals. Strict validation stopped the script. Run 9 repeated the profile successfully. This is consistent with settings applied after trigger and could explain E30. Run 12 had a leading texture without a matching mono frame, hence −480 followed by +20. The first interval remained 500.

All 65 cooling records across 13 probes (39 active) returned 102/255 and no blockage. CPU 35–37, girder 28–30, mono 34/33, color field 0. No active illumination. Returned to reference profile and independently checked idle and both endpoints quiet. No calibration change. Still open: actual fan rotation, brighter scene, live slider mapping, auto-exposure and white balance, color gain, period changes, settings persistence and transfer-boundary timing.

## E35 · 2026-12-14 · Idle fan response

Windows SuperSpeed USB, EXStar and services absent, cameras and emitters idle. Used the installed TX2 setter format with the owner listening. Three individual 102 → 127 requests received valid acknowledgments. Each target reverted to 102 before cleanup without a second write. Times below are elapsed host milliseconds from first 127 readback, bounded by last 127 and first following 102. These intervals describe target readback, not motor spin time.

| Trial | Last 127 | First 102 | Physical observation |
|---|---:|---:|---|
| 1 | 507 | 1013 | Brief pitch rise and fall |
| 2 | 212 | 318 | One rise lasting roughly a second across trials 2 and 3 combined |
| 3 | 850 | 956 | Consistent with the longer change, attribution uncertain |

Trial 1 sampled every 500 ms and initially flagged early return as unexpected. Updated the diagnostic to recognize early reversion, sample at 100 ms plus I/O and reject a missing rise. The last rejection check was added after the trials. A retry four seconds after trial 2 exited on non-idle state before writing. Wait for idle between runs. All 29 samples showed actual 255, blockage 0, CPU 35, girder 28–29 and mono 34/33. Final target 102 and independent channel/state 0/0. No sustained override, RPM, airflow, automatic control algorithm or thermal performance established.

## E36 · 2026-12-14 · Fan reset timing

Operator present, clear vents, vendor software absent, SuperSpeed and idle. Five isolated 102 → 127 requests, one per invocation. Four observed increases followed by spontaneous return. Bounds in ms from first high read to last high and first baseline were 212–319, 850–956, 531–638 and 318–425. Request two was acknowledged but 102 was already back on the first sample, so the probe correctly failed. Verified idle before continuing. All ended at 102, feedback 255, blockage 0. No explicit restoration needed.

On a shared host clock with arbitrary origin, four returns fell in 3551–3658, 51757–51863, 67823–67930 and 83825–83932 ms. One possible periodic fit is 3640 + 1003 × k ms for k = 0, 48, 64, 80. Variable persistence favors a periodic refresh over a fixed hold. Sparse observations cannot identify the timer or prove the firmware algorithm.

## E37 · 2026-12-14 · EXStar fan command audit

Read existing logs, no new EXStar launch. The earlier wireless capture ran 14:28:29–14:32:42 with scanservice startScan at 14:31:11. Matched extended TCP commands during actual recording. Repeated 0x30 writes match the E22-style indicator payload. Across 13 service files there were 5251 HID and 5679 TCP sends including 781 in seven paired capture windows (313 wireless, 468 wired). Recognized 34 camera writes file-wide. No logged direct 0x50/51 reads or writes. A synthetic fixture with both TCP variants, HID, an unrelated indicator command and a write after endScan yielded three fan writes, two during capture, and one read. See camera.md for scope.

## E38 · 2026-12-14 · Supervised ambient load

SuperSpeed, EXStar and helpers absent, stock cooling, emitters off. Six acquisitions. Initial one-second test passed with 18 pairs and 18 texture planes. Three seconds failed a texture gap 494 → 496 with 1000 ticks. Increasing queued reads from 4 to 32 per endpoint gave continuous frames but failed the expected count at three seconds (exact count unavailable). Added count to error output and polled the quiet second endpoint without waiting for load profiles. Same validation. Three seconds passed with 59 pairs and 59 texture planes. Eight seconds passed twice with 159 pairs each and 158 then 159 texture planes. Only complete planes counted. First texture black in all passing runs. All shutdown checks passed. Final state channel 0, idle 0.

Across 122 samples including 104 active, target 102, feedback 255, blockage and MIPI zero. CPU 35–37, girder 28, mono 33–34 and 32–33, color 0, current raw 2–4 and voltage raw 3831–3832. CPU back to 35 at the last after sample. No demonstrated change in cooling demand or RPM. No long-duration or illuminated thermal result implied. No raw images saved.

## E39 · 2026-12-14 · B1.4b ambient streaming

Windows, SuperSpeed wired channel 0, EXStar and helpers absent. Monitored reference settings, stock cooling, no fan writes or emitters. One run per duration in ascending order. All three passed live continuity, stereo and image checks, final counts and idle/quiet shutdown. Data counted in decimal bytes. Peak working set from the Windows process counter includes queues and overhead.

| Seconds | Bytes | Matched pairs | Complete texture | Peak working set bytes | CPU range |
|---:|---:|---:|---:|---:|---:|
| 15 | 2194383126 | 299 | 298 | 49909760 | 35–37 |
| 30 | 4398988910 | 599 | 599 | 49922048 | 35–38 |
| 60 | 8799549726 | 1199 | 1198 | 49926144 | 35–38 |

Decoder buffer capacity 9902209 bytes after warmup. The last packet needs a following header for confirmation. Boundary differences of one texture plane were accepted, no interior discontinuity detected. No image files. Times exclude setup and recovery. See camera.md for profiles and tests.

429 samples including 420 active, maximum interval between active sample starts 252 ms. Fan 102/255, blockage and MIPI 0 throughout. Girder 28–29, mono 33–34 and 33, color field 0, current raw 2–4, voltage raw 3831–3832. At the last after sample CPU 36, girder 28. Later standalone check CPU 35 and girder 28. Final idle channel/state 0/0. No fan curve, actual RPM, long-term thermal equilibrium or illuminated performance established.

## E40 · 2026-12-14 · B1.5a stock IR reference

Operator confirmed stationary matte scene, clear vents and usual fan sound. EXStar Hub 2.1.0-14, wired IR, markers, 0.50 mm, no texture, manual exposure. UI 53% and 28°C. Started preview only, closed via normal exit prompt. 282 mode 2 headers. IR enable to disable about 7.05 s. 37 commands during capture, no direct fan reads or writes. No audible rise reported. EXStar used mono exposure 650, gain 400, period 25000 after startup. ColorSensor 3000 failed again with texture disabled. Initial IR level field 300 then 650. Stock app owned USB exclusively. No independent speed samples during preview.

A separate EXStar session reopened with two additional captures. The Rust wrapper refused to proceed while it owned USB. After user closure, counted 100 further in-window commands without fan operations. No blue laser command issued by DepthLab. Audit only closed log files. Added terminating error handling after a sharing violation produced an invalid empty row on the first read. Recomputed all counts after exit.

## E41 · 2026-12-14 · B1.5b–c texture and IR pulses

SuperSpeed USB with EXStar and helpers absent. One three-second monitored reference run per light, existing fixed settings, unchanged scene. No blue laser activation. Time from first enable sequence to off acknowledgment 411 ms texture and 408 ms IR. Command timing includes device latency. Frame mean brightness below in 8-bit units.

| Light | Camera | Before | Peak in transition | After | Bright frames |
|---|---|---:|---:|---:|---:|
| Texture | Luma | 5.964 | 98.833 | 6.224 | 8 |
| Texture | Mono 0 | 0.887 | 0.900 | 0.877 | 0 |
| Texture | Mono 16 | 0.869 | 0.876 | 0.864 | 0 |
| IR | Mono 0 | 0.878 | 11.921 | 0.888 | 7 |
| IR | Mono 16 | 0.868 | 14.045 | 0.867 | 7 |
| IR | Luma | 6.129 | 6.392 | 6.410 | 0 |

IR adjacent pixel differences rose 0.309 → 2.691 → 0.286 and 0.255 → 2.864 → 0.264. Consistent with added spatial contrast. Texture test validated 59 pairs / 59 luma, IR 60 / 59. No interior timing gap. Operator saw illumination and reported no audible pitch change. Across 30 Rust readings, 24 active and four within pulse windows, target 102, feedback 255, blockage and MIPI zero. CPU 35–36 texture, 35–37 IR, girder 28–29 overall, mono 34/33. Both after samples CPU 35. Idle and both inputs quiet after each. The pulses establish optical response and recovery only for these settings. Sustained illuminated load, RPM and temperature-dependent fan response remain open.

## E42 · 2026-12-14 · Live camera changes

Wired SuperSpeed, EXStar and helpers absent, stationary paper under existing room light, firmware cooling, all emitters off. See camera.md for plans. Runs 03–05 applied changes at 775 ms then every 700 ms. Last seven frame means of each plateau, 8-bit scale.

* 03 texture exposure 3000 → 1000 → 2000 → 3000 → 1000 → 3000 gave luma 7.66 → 3.38 → 5.89 → 7.94 → 3.44 → 7.94. Both mono streams remained near 0.9.
* 04 mono gain 400 → 0 → 1200 → 0 → 1200 → 400 gave left 0.909 → 0.877 → 1.062 → 0.881 → 1.055 → 0.906 and right 0.891 → 0.855 → 0.995 → 0.862 → 0.981 → 0.890. Response repeatable but too dark to infer gain scale or analog vs digital implementation.
* 05 mono exposure 2000 → 650 → 4000 → 2000 → 650 gave left 0.912 → 0.796 → 1.073 → 0.907 → 0.796 and right 0.899 → 0.804 → 1.017 → 0.886 → 0.809. Texture offset from mono changed 20 → 7 → 40 → 20 → 7. At texture indices 16, 30, 44 and 58, intervals were 487, 533, 480 and 487. Each equals 500 plus the phase change. No skipped IDs. Strict check failed as designed. This supports the E34 timing explanation without proving physical shutter timing.

For all five texture exposure changes, the first texture packet starting at or after the logged write offset still resembled the old level. The second showed the change. The same packet relationship held for the four mono-induced phase shifts. Do not infer universal latency from this one command schedule.

## E43 · 2026-12-14 · Startup order and retention

01 pre and 02 inherit had 6–7 tick offsets consistent with mono 650. Luma 7.47 and 7.57 despite pre-trigger texture request 1000. 06 short gave luma 3.64 and 07 inherit gave 7.60. Mono phase stayed 6–7. Standard setup includes mode, period, dark commands and pipe cycling, so this is retention across that sequence only. 09 split gave luma 3.42 and phase 7, 10 split-reset gave 7.53 and phase 20. Both passed first texture interval 500. Timing and brightness support setting mono before trigger and texture afterward. No direct camera setting readback. First texture frame black.

## E44 · 2026-12-14 · Period and recovery

08 and 11 fast requested 25000 using the E40 period packet. Two seconds per run. Left/right complete planes 79/78 and 80/79. Each showed 250 ticks between successive mono frames. Both had only three confirmed texture frames with consecutive IDs and 6750 ticks between them, a ratio of 27 mono intervals to one texture interval. Both failed full-frame validation. This establishes the observed cadence for this mode, not a limit of the sensor. Request 50000 restored after drain. Final run 12 split-reset returned to 99 matched pairs and 99 complete texture frames, luma 7.51, phase 20. Final channel and state 0/0.

All twelve tests had idle and quiet shutdown. Nine passed ordinary checks, one failed strict timing and two failed texture counts. All 3254 within-stream ID steps across 3290 planes were consecutive. 252 cooling samples, target 102, feedback 255, blockage and MIPI 0, CPU 35–37, girder 28–29, mono 33–34 and 33. No direct fan writes. No firmware, calibration or driver changes. Texture gain baseline unknown. No writes to that control or white balance. Prior vendor logs show manual exposure. Automatic behavior, gain type, independent mono addressing, true optical synchrony and persistence after cable or power loss remain open.

## E45 · 2026-12-14 · Printed B2 chart under overhead LEDs

SuperSpeed wired, EXStar absent, stock cooling, no illumination. Six five-second trials in order 01 split-reset, 02 color, 03 gain, 04 bracket, 05 bright-gain, 06 split-reset. The fourth failed strict luma timing at deliberate mono changes as in E42. Intervals 486, 514, 520, 540, 440 ticks with contiguous IDs and offsets 6, 20, 40, 80, 20. Five ordinary passes, six idle and quiet stops. Last restored reference with 99 pairs and 98 texture frames. Across 138 samples target 102, feedback 255, blockage and MIPI 0, CPU 34–36, girder 28. Raw captures private in local, 4.36 GB total.

Both mono views showed a vertical seam at upright x=64. The edges joined across the apparent frame. Accounting for row zero occupied in part by metadata by starting pixels at packet offset 1536 resolved wrapping at both edges. Expose 1536 × 1263, texture unchanged. Charts 01–05 were re-decoded for region analysis. Historical whole-plane means and earlier images used the old origin. Packet IDs and counters unchanged.

In upright views rotated 180 degrees, OpenCV findChessboardCornersSB on the normalized last 16 averaged frames found all 54 internal corners in all three cameras. Trial 01 mean planar fit residuals 0.35 / 0.44 / 0.47 pixels, mono vertical offset −23.25 to −5.01 px. Final detection drift up to 1.01 px. One pose does not establish camera calibration. Both mono views clip opposite chart edges. Bright glare near top. Texture had a warm cast. Printed scale unverified.

Used 01 plane fits to sample square interiors near chart coordinates (108.5,80) white and (97.5,80) black in nominal mm. Seven frames per plateau at zero-based starts 6,20,34,48,62,76. At mono gain 400, exposure 650/2000/4000/8000 gave white 1.16/2.25/3.84/7.06 on mono0 and 1.14/2.25/3.83/7.02 on mono16. At 8000, gain 400/1200/2000 gave mono0 white 7.21/13.74/33.38 with mean per-pixel temporal SD 0.88/1.65/4.05. Temporal variation includes lighting. Texture exposure 1000/2000/3000 gave white luma 17.44/32.31/42.99. All 11 texture gray patch centers increase in reference 01. Relative readings only. No white balance or automatic exposure changes.

## E46 · 2026-12-14 · Wider framing and monitored white light

Owner moved back about six inches. Same overhead LEDs. USB SuperSpeed, vendor apps and services absent. Run camera.md chart procedures with 07 split-reset, 08 bright-gain, 09 supervised white-pulse-chart and 10 split-reset. All passed idle and quiet, 100/99/60/99 pairs. 84 samples with target 102, actual field 255, blockage and MIPI zero, CPU 35–37, girder 28–30, mono 34/33. Usual fan confirmed by operator. No IR or laser. Reference restored.

E45 method on 07 gave 54 corners in all three views, mean fit errors 0.17/0.24/0.24 px, full chart visible. Glint above paper. For individual frames crop the 07 corner bounds plus 95 px on each side, map percentiles 2–98 to 0–240, clip to byte and use findChessboardCornersSB with normalization. All seven frames per group detected all corners. Mean sample SD across individual x and y coordinates in pixels follows. Measures repeatability at this pose only.

- Mono0/16 at reference 07 start index 6 gave 0.198/0.181. Trial 08 exposure 8000 with gain 400/1200/2000 at starts 34/48/62 gave 0.145/0.133, 0.145/0.140 and 0.152/0.148. Mono0 E45 white patch mean rose 8.11 to 15.53 to 37.70 with temporal SD 0.92/1.66/4.26. Prefer 8000/400 for stationary detection. Averaged tilted edge near chart y 60–85, row gradient fit and quarter pixel bins gave approximate 90–10 percent widths 2.25/2.0 mono pixels at 8000/400. Includes print effects.
- Trial 09 texture pulse start 850 ms, off ACK 1253 ms. Eight bright frames 17–24. Full luma before/peak/after 27.506/161.771/27.502. Starts 6 and 18 gave texture corner SD 0.102 and 0.046. Checker black/white means 6.33/47.38 to 122.24/227.84. Brighter blacks and top gray patch reversal preclude claiming tonal fidelity. Mono0 white 2.52 both times, mono16 2.50 to 2.51. Trial 10 start 6 corner SD 0.188/0.182/0.105. No metric scale or calibration inferred.

## E47 · 2026-12-14 · Scale and pose after ruler check

Owner measured the printed 100 mm bar at 100 mm and reported 326 mm scanner to chart after a small bump. Treat as a bench distance with unspecified reference point and tolerance. Horizontal print scale supported, vertical scale assumed. No optical-center distance or depth accuracy inferred.

SuperSpeed USB, EXStar processes and services absent. Trial 11 ambient split-reset per camera.md with stock cooling, no illumination. 99 pairs and 98 texture frames, idle and quiet, channel/state 0. E45 detection on final 16 averaged frames of 10 and 11 found all 54 corners per view. Mean / maximum Euclidean corner shift in upright pixels for mono0, mono16 and luma respectively 0.74/1.88, 1.05/1.75 and 0.90/1.77. Full chart visible. Use 11 fits for subsequent sampling. Mean row lengths between outer internal corners divided by nominal 88 mm give 3.91, 3.85 and 4.49 px/mm at the checkerboard for this pose.

## E48 · 2026-12-14 · B2.4–5 color sweep and reference transfer

E47 pose, owner cleared supervised tests, overhead LEDs, USB SuperSpeed, vendor apps and services absent. See camera.md. Trial 12 ambient color, 13–16 separate white-pulse-chart requests 1000/2000/3000/2000, 17 ambient split-reset. All passed, idle and quiet. 106 cooling samples, target 102, actual 255 unresolved, no blockage or MIPI failures, CPU 36–37, girder 30, mono 35/34. Each pulse produced eight bright frames with off ACK after 403–404 ms. Bright indices 17–24, 18–25, 17–24, 17–24 respectively. Detect by image response each time. No IR or laser.

E45 square centers projected with E47 fit. Seven-frame mean luma. Ambient 12 starts 6/20/34/48/62/76 gave white 47.8/20.2/37.0/48.9/20.6/49.2. Pulse indices 18–24 inclusive follow. Overflow is percent of projected 250 x 182 mm chart area with any RGB over 255 after averaging YUV, provisional full-range 601 conversion and planar resampling at 4 px/mm before clipping. This is a preview metric, not sensor saturation.

| Trial | Exposure | Black | White | Difference | RGB overflow |
|---|---:|---:|---:|---:|---:|
| 13 | 1000 | 65.37 | 175.17 | 109.80 | 0.000% |
| 14 | 2000 | 99.03 | 219.60 | 120.57 | 0.098% |
| 15 | 3000 | 122.92 | 227.74 | 104.82 | 0.842% |
| 16 | 2000 | 98.57 | 219.07 | 120.49 | 0.094% |

Prefer 2000 for this chart contrast and 1000 for extra highlight margin. In 14 gray 240/255 read 189.4/188.7. Patch illumination varies spatially. These data cannot isolate gamma. UV in 16 gave red, green and blue patch means (201,106,102), (97,177,102), (79,117,186), supporting channel order. Trial 14 white reference applied offline to 16 texture index 21 changed white (210.6,221.8,225.1) to (208.6,208.8,209.2), gray 128 (132.9,143.3,144.5) to (131.9,135.0,134.4). Single pose display check only.

Historical EXStar sync log at 15:53:17 session shows WhiteBalanceGain R 1.79878, both greens 1, B 1.64933 followed by TX2 RWColorCameraRGBChannel W 115 128 105 and HID send success. Transmission alone cannot establish application, scaling, persistence or current values. Later logs include RWAutoExposureSwitch errcode 252. No vendor session, device white balance writes or automatic control changes in E48.

## E49 · 2026-12-14 · Owner-operated EXStar calibration over USB

See [passive comparison](calibration.md). Private before/after snapshots and sampled metadata under local/e49. EXStar 2.1.0-14 owned USB, no DepthLab device operations. Operator confirmed separate white stage and no numeric UI result. Initial temperature field 30, continuous fan and temperature data unavailable. Vendor cooling retained. All times local.

- 19:14:55 connection rewrote balanceGain.txt and CalibFile/board.txt timestamps only. All 69 file hashes matched.
- 19:16:15–19:18:11 BaseCalibrate. Approximately 20 Hz image uploads, pose estimation with accepted and rejected frames. 60 begin-save events (10 type 1, 50 type 4). Small-board laser calibration success and calibration result true at 19:18:17. Board and calibration identifier writes reported successful. 33 files changed before white balance.
- 19:18:32 CALIB_WHITEBALANCE, separate capture 19:18:35–42. Old gain set/read followed by new set/read and successful writeWhiteBalanceGain at 19:18:40.816. File R/GR/GB/B 1.79878/1/1/1.64933 to 1.76858/1/1/1.64936. Live readback 1.79688/1/1/1.64063 to 1.76563/1/1/1.64063. Completion prompt logged, endScan code 0. An image-count error at teardown and earlier auto-exposure error 252 did not prevent reported completion.
- Final 34 content changes, 12 timestamp-only, 23 untouched. Changed balanceGain, caliConfig and four copies each of BaseLine, parallel7, left/right normal and ROI binary CCF, texture and sampled texture binary CCF. Left/right/texture binary first ten doubles unchanged, right and texture poses changed. Derived stereo separation 96.72182911 to 96.71636585 in native units. BaseLine text 96.70422029 to 96.72182911. Separate plain CCF still gives 96.70422029. Avoid treating these as a single consistent generation. No calibration files edited or restored by DepthLab.

## E50 · 2026-12-14 · B2.6 direct white balance read

Closed EXStar normally after E49. Vendor processes and services absent, USB SuperSpeed. Windows still showed the same device arrival. The fixed camera selector 10 hex read from E49 returned status 252 twice outside a stream. Observed temporary state 1 then idle. Use the white-balance procedure in camera.md. No RGB, exposure, gain or calibration writes. No illumination or raw recordings.

Before reboot, separate Rust processes wb01 and wb02 returned 107/128/100 on all ten in-stream reads. First trial 100 mono pairs and 99 texture frames, second 99/98. Both idle and quiet. This differs from EXStar immediately after applying 113/128/105. The calibration file still held 1.76858/1/1/1.64936. The intervening stop, mode setup and restart prevent assigning a cause to the difference.

Owner confirmed power cycle. Windows arrival changed from 18:46:26 to 19:27:26 local and first captured texture ID dropped from 8116 to 1. No vendor relaunch. wb03 and wb04 returned the same 107/128/100 on 10/10 reads, 99/98 and 99/99 pairs/texture frames respectively. A subsequent stopped query returned 252 again. Final idle channel 0 state 0. Across four runs 92 samples target 102, feedback 255 unresolved, blockage and MIPI 0, CPU 36–38, girder 30. The same standalone initialization produced the same live values across a reboot. This cannot establish which saved calibration is stored on device or when live gains change.

## E51 · B2.7 saved white balance and reversible live gains

See camera.md for fixed plans. Same scanner as E49, USB SuperSpeed, no EXStar during Rust sessions. Saved read before any live writes after E50 power cycle gave 1.7685848/1/1/1.6493558. An initial diagnostic build intentionally stopped after reporting raw response for format inspection. Final typed reads matched this result before and after trials. No nonvolatile writes, recalibration or active illumination.

- wb05 and wb10 wb-stages returned 252 at every nonstream checkpoint and 107/128/100 on 10/10 streaming reads. Fresh EXStar startup between wb09 and wb10 read 1.76858/1/1/1.64936 in scanservice. Startup log shows the same fixed record request, no live RGB setter observed. Closed Hub normally. All 69 E49 snapshot hashes matched, two timestamps changed. No vendor preview in this comparison.
- wb06 and chart 18/19 wb-trial each verified 107/128/100 then 113/128/105 then 107/128/100. All passed timing and shutdown. Ambient chart detected in both texture views. Fit the E45 grid independently, average 14 YUV frames per plateau starting at 12/42/76. Provisional full-range 601 conversion with interpolated chroma, 18 by 18 patch at chart (108.5,80). R/G before, during, restored 1.483/1.570/1.475 and 1.483/1.558/1.480. B/G 0.576/0.619/0.574 and 0.581/0.617/0.581. Relative response only. Warm room illumination differs from E49 white reference conditions.
- wb07 failed initial restart timing. STOP and START consumed about 2.43 and 1.33 seconds inside the original five-second budget. Drop guard restored and verified 107/128/100, idle returned but queued data remained. Bounded listen drained residual 83 input, then two quiet checks passed. Corrected active-time budget to exclude those blocking calls, sample health at ACK, always stop and drain on incomplete sequence.
- wb08 and wb09 passed both independently validated segments, 48 then 45 pairs each. Stop/start latencies 1968/1334 and 2039/1317 ms. First live read after trigger restart without intervening RGB write was 107/128/100 both times despite verified 113/128/105 before stop. Explicit restore and verify followed. The stop/start sequence suffices to reset this setting. We cannot separate the exact instant of reset with the register unavailable during stop.
- Across eight sessions 178 samples target 102 feedback 255 unresolved, blockage and MIPI zero, CPU 37–38. Firmware cooling retained, sampling interrupted by synchronous control operations. Final status channel 0 state 0 and both endpoints zero bytes. Saved gains unchanged.

## E52–60 • Autonomous SDK checks

See [measurements and reproduction](sdk-verification.md) and [test inventory](sdk-test-plan.md). E52 five-minute ambient stream, E53 CCF and held-out projection, E54 saved timestamp, E55 independent texture gain response, E56 AE recovery, E57 sound and archived motion/optics, E58 sidecar index, E59 session and fixture regression, E60 clean reference restart. Owner clarified the four-cue sequence seemed consistent, with one sound omitted from the first report. No new optical activation or recalibration.

## E61–75 • Physical verification

See [owner-assisted results](physical-tests.md) for audio, keys, indicators, disconnect, sleep, lighting, timing, board, white reference, Hub preview, motion, power, range, USB recovery and short cancellation. H13 endurance deferred. H15 unavailable.

## E76–78 • SDK and evidence review

See [recording and replay, Hub timing and offline calibration](sdk-review.md). E76a supervised ambient, E76b raw import, E77 stopped UI and archive analysis, E78 board and white-reference replay.

## E79 • Independent wireless control and images

See [results](wireless-results.md) for the control protocol, first stop timeout, repeat captures, TCP loopback and reconnect.

## E80 • Wireless sensors

See [comparison, cues, illumination and mixed captures](wireless-sensors.md). Both wired handoffs passed. Preserve the failed LED observation and initial mixed boundary failure.

## E81 • 2026-12-14 • Combined recording

See [four sessions and LED repeat](sessions.md). 319 complete groups, 24,470 motion samples, 79 cooling reads. No internal loss detected. Both LED paths observed. Ended on idle USB with no traffic.

## E82 • 2026-12-14 • C1 and C2

See [camera geometry and 40-site board](board.md). Metadata reference e82ref matched e80usb. E70 A/B plus E82 C complete, D/E clipped and excluded per operator. Three supervised ambient motion-chart USB runs with board stationary, stock cooling and no vendor software. Each returned 99 pairs, texture counts 99/98/98, black first texture frame then 500-tick first interval. Successful stops, idle channel 0 and zero completions on both inputs after each. No illumination or calibration writes. Prior README EXStar audit known incompatible. 69 tests, format, strict Clippy, release, synthetic import and board and white-reference checks passed.

## E83 • Guided calibration and joint fit

See [procedure, evidence and commands](guided-calibration.md). With EXStar closed, SuperSpeed USB attached and stock cooling enabled, A and C each streamed 60 s with 1199 pairs and 1199 textures, yielding zero then one pose. B supplied a five-second stationary recording. D saved three flat views in the first 60 s and 12 after validated resume, then auto-stopped at 299.412 s. The owner removed the board during the first transition. No illumination. Channel 0 idle and both inputs quiet after closing. Changed the reversed tilt prompt after the trial. Retain local/e83d, e83-full.json and e83-limit-full.json privately. The unconstrained lens fit generalized poorly. Holding k2/k3 at the seed restored older-pose performance. No profile applied. Format, strict Clippy, 74 tests, release build, simulations, 16 stationary windows, eight negatives, synthetic import and five-fold comparison passed.

## E84 • Free-order sweeps

Supervised USB ambient with EXStar closed. A took 31.611 s. B took 20.799 s with all rings, 21/22 sampled display poses, 84 cooling checks, no blockage or interface faults. Both returned to quiet idle. See guided-calibration.md for scores and limitations. Format, strict Clippy, 76 tests, locked release, raster simulation, OpenCV comparison and five-fold evaluation passed.

## E85 • Guide feedback

E85 A ran with vendor processes absent, SuperSpeed USB, monitored cooling, 15 poses, 5 cue ACKs and idle channel 0 followed by quiet inputs. See calibration-feedback.md for timing and quality. Offline normal and uneven lighting simulations passed. No device profile writes.

## E86 · [Steady white](steady-white.md)

E86 A used USB with EXStar closed. 15/15 in 84.111 s, normal white shutdown confirmed, both inputs quiet. See the linked report for commands, temperatures and holdouts.

## E87 · [Partial boards](partial-board.md)

Offline C5/C6 passed three raster sweeps, four real replays including two clipped boards, and the masked E86 solve. No USB device at initial preflight. See the report for evidence and reproduction.

## E88 · [Full-board calibration](calibration-ux.md)

Offline workspace tests, Clippy and release build passed. E82 C and E83 B returned full poses. E82 D and E rejected clipped boards while retaining guidance. Two complete raster sweeps passed and all 15 partial views were preview-only. No new hardware run.

## E89 · [DepthLab Studio](studio.md)

Replayed six existing recordings in Studio covering DLFR0001 and USB and direct Wi-Fi DLFR0002. Observed camera switching and playback on E81 W2. No scanner operation or firmware changes. Live Studio recording awaits verification.

## E90 · [Stationary stereo](stereo.md)

Used E86 poses for alignment and two independent saved IR bursts for dense reconstruction. Inspected the Studio cloud, reduced periodic depth artifacts, verified blank rejection. Offline checks and reproduction are in the stereo notes.

## E91 - First supervised Studio IR scan

[Studio USB IR](stereo.md) captured 59 stereo pairs with seven illuminated. Reconstructed each independently. Camera and IR stopped, idle and quiet confirmed.

## E92–93 · [Stationary and live depth](live-depth.md)

E92 repeated the seven-pair export with identical PLY hashes. E93 passed paced replay on three recordings and a live SuperSpeed USB stop test with 165 ambient pairs. One supervised IR pulse gave 7 usable clouds in 59 pairs. Both returned idle and quiet. See the linked results for limitations.

## E94-95 - [IR Rapid](rapid.md)

Repeated host rate tests at 40 and 90 Hz. Four 40 Hz physical trials passed with 159 usable clouds each. Moving repeat had a 55.52-unit median depth excursion. See linked results and restrictions.


## E96-97 - [Tracked mesh](tracked-mesh.md)

Host rate sweep, one moving capture and offline correction for quaternion drift. Studio and CLI reproduced a 285245 triangle surface on 159 accepted frames.


## E98-E100

E98 synthetic volume and split replay passed. E99 recorded one IR sweep. E100 offline replay tracked 159 useful frames. See the linked reproduction commands, counts and evidence limits. See [volume projects](volume.md).


## E101

Paced GPU replay lost 75 frames before the gap correction and nine intentional blanks afterward in two runs. Original E99 PLY hash matched. See reproduction steps and limitations. See [scan sessions](volume.md).


## E102

The 30 s recording verified continuous stereo across a frozen display. Project alignment failed between the initial two takes. See [E102](volume.md) for timing, optical evidence, real-data replay and limits.

## E103 � Preview, relocalization and can test

See [measurements](volume.md). Replayed E102 extended take with --replay-depth at 40 Hz. 1199 accepted, zero dropped or lost, live fusion 300 integrations, 61 revisions, zero skipped, 96390 triangles. --stress-scan on E103 processed 1200 paced pairs, 1190 tracked, 9 injected losses, 3 returns, no drops, p95 23.75 ms. Synthetic pose projection checked upright pixels after rotation and translation. Independent synthetic diameter 46 recovered within 0.00001. Release build, format, strict workspace Clippy and 108 workspace tests passed. Physical button pause and revised live projection still need supervised validation.

## E104 - Synthetic and replay checks

No hardware access. See [volume](volume.md) for the can fixture. Run cargo test -p depthlab-stereo --locked detailed_recovers -- --ignored --nocapture on the GPU test host. Dim stereo produced 37994 of 37994 correct within half a disparity pixel. Blank images produced zero points. Alternating sampling on the compressed synthetic plane defeated the first neighborhood test (2219 of 3002 correct). Comparing same-phase neighbors recovered 19597 of 20380 within a pixel. Remaining outliers mean this is not a per-point accuracy guarantee.

Synthetic TSDF test with known translations and a radius-30 cylinder gave 0.00673 native radial p95 error and preserved a deliberately missing strip. Reverse-order voting and unrelated held-out depths are covered by tests. Clean E102 replay at 40 Hz gave 1199 accepted, 0 dropped, 300 integrated, 150 revisions, 96476 triangles, no skipped jobs. Last mesh CPU raster median 11.53 ms, p95 12.59 ms. Stress with E103 real data plus three simulated interruptions recovered all three, 1190 tracked of 1200, 9 blank frames lost, zero drops, processing p95 24.96 ms. Not an end-to-end display benchmark.

## E105 - D10.5 Test A, new can sweep

One prepared 12 s take using E104 release, factory geometry, 1-unit voxels and far 550. 560 pairs at 40 Hz, 21 texture frames, 13830 IMU samples. Zero queue drops, gaps and unmatched pairs. Live p95 25.69 ms, peak 43.8 ms. 477 live accepted and 0 lost, 120 integrations and 60 mesh updates. Full rebuild 477 ok, 80 control, 2 weak, 1 lost at index 48 with the next pair accepted. 408822 vertices and 786824 triangles.

Texture indices 2 and 18 show a higher angle at finish with the top visible, not a repeat of the start. Native estimated trajectory spans about 340 horizontally and ends at (9,151,68). Different initial range and pose invalidate the fixed E103 coverage grid. Use scripts/fit-cylinder.py on the new mesh with bounds -30 48 -47 -10 252 293 for the lower body. Fitted diameter 68.81, 3859 of 4467 supported, 0.21 median residual. CPU --cloud at index 55 gives 67.96 on a much shorter arc. Lower band -47..-25 gives 68.56, middle and upper fits rejected. Rough label and shoulder remain. Do not infer repeatable sub-mm accuracy from E104. No paper trial yet.

## E106 - Static scale and sampling

See [board diagnostics](board.md). The 5 by 10 sticker sheet gave 44 accepted stereo positions and 50 right and texture candidates assigned by layout. Stereo median pitch 12.002 and 12.020 native units, actual sticker dimensions unknown. A portrait board clipped the top. Wide pose clipped the left camera and was rejected even by the new fallback. Centered landscape yielded 40/40 on all three cameras using clustered thresholds. --board-check vertical RMS 0.040 rectified px, peak 0.086. Median depth 307.11. Assuming nominal pitch 32, 60 adjacent distances averaged 31.986, range 31.342 to 32.566, 28 outside +/-0.1. Five full spans averaged 192.027, range 191.716 to 192.429. Plane RMS 0.049. No evidence for a large uniform scale correction. Marker centroid agreement cannot establish dense surface accuracy.

Test A crop median unique triangle edge 0.994 over 49787 edges. Live fusion uses 2.5 and final used 1.0. The 660 px rectified focal length and every second row imply 0.465 by 0.931 sampling around depth 307. Native mono at 1318 px focal length gives about 0.233 per pixel. See https://www.einstar.com/pages/einstar-2-specs for published IR Rapid and Laser HD ranges.

## E107 - D10.6 through D10.8 native detail

[Procedure](native.md). Saved recordings only. No device access. Full stereo and fixed-pose fusion on the local GPU. Test A accepted 477 views, first can accepted 479. Crop bounds below are X, Y, Z pairs. Timings include replay through mesh extraction, excluding initial setup and export.

| Take and pitch | Bounds | seconds | triangles | median edge | fitted diameter | median radial residual |
|---|---|---:|---:|---:|---:|---:|
| Test A previous 1 | prior can crop | — | 32075 | 0.9943 | 68.81 | 0.21 |
| Test A 0.50 | -30 48 -50 70 252 296 | 19.48 | 90544 | 0.5000 | 69.18 | 0.14 |
| Test A 0.20 | same | 19.91 | 748780 | 0.1902 | 68.93 | 0.15 |
| Test A patch 0.10 | -4 24 -46 -26 257 271 | 19.53 | 190708 | 0.1001 | — | — |
| First previous 1 | prior can crop | — | 28877 | 1.0000 | 66.47 | 0.09 |
| First 0.25 | -16 66 -49 68 205 279 | 19.69 | 335942 | 0.2409 | 66.53 | 0.07 |

Use scripts/mesh-spacing.py and scripts/fit-cylinder.py with -30 48 -47 -10 252 293 for A or -15 64 -47 -10 210 250 for first. Different arcs and support bias the comparison. No measured diameter. scripts/can-coverage.py for first only shows 1151/1260 previous, 1025/1260 fine. Test A 0.20 has 71412 open edges and 11899 edges incident to more than two faces. First accepted pair had 60164 coarse vs 478188 refined matches across the view. A mismatched pose file failed before publication. Stride 25 published 20 of 477 accepted views. Studio interaction itself remains untested.

Initial quadratic subpixel fitting gave 0.0346 on the ideal 0.1 step. Revised peak model and narrower vertical support gave 0.0999. Eight ideal and eight blurred translated synthetic pairs via --detail-bench. Median/p95 absolute interior step errors 0.0041/0.0181 ideal and 0.0046/0.0915 blurred. Measured heights for 0.6 relief at widths 0.2, 0.4, 0.8, 1.6, 3.2 respectively were missing, missing, 0.5987, 0.5985, 0.5987 ideal and -0.1171, 0.1382, 0.3400, 0.5048, 0.5880 blurred. Narrowest blurred pattern inverted. Both negative blank strips stayed empty. Regression limits cover broad steps and wider stripes only. Check physical relief independently.

## E108 - Experimental 50 µm sampling

Offline only. Same E105 can poses and crop as E107 patch, pitch 0.05, 512 MiB budget. Use scripts/patch-depth.py -4 24 -46 -26 0.2 followed by the mesh paths. Count XY cells with more than 0.5 between minimum and maximum vertex depth. This flags possible extra surfaces on this nearly frontal patch only. The 0.1 result had 1250 such cells. Halving pitch alone produced 8033, keeping the physical fusion band produced 2404, and additionally increasing support reduced that to 166 with 13974/14000 occupied. Final 477 views in 19.89 seconds through extraction, 364051 vertices and 727640 faces. Median unique edge 0.0500. 4969 open edges, 2316 shared by more than two faces.

Make two private copies of the source pose CSV. Alternately retain even or odd zero-based ok rows and mark excluded ok rows weak without changing IDs or other data. Replay with stride one and compare median depth per 0.2 XY cell between subsets. 239 vs 238 views, absolute delta median 0.0328, p95 0.1263, 9596/13900 within 0.05. Shared poses and interleaved observations cannot detect common bias. This is internal consistency only.

Synthetic --detail-bench 0.05 steps over 0 to 0.2. Median adjacent rises 0.0490–0.0511 ideal, 0.0490–0.0523 with blur and known motion. Vertex error p95 0.0243 and 0.1176 respectively. The widened band alone failed the ideal p95 check at 0.0538 before support filtering. Both GPU regressions and 113 workspace tests passed. Studio controls compiled but were not manually exercised.

## E109 - Offline pose and subpixel refinement

Offline only. See [D11](refinement.md). E107 bounds, poses, pitch and fitting scripts. No scanner or vendor software access. GUI controls compiled, not exercised interactively. Two repeat runs of --optimize produced byte-identical pose tables on both fixtures.

| Measurement | Test A | First can |
|---|---:|---:|
| Accepted poses / keys | 477 / 45 | 479 / 45 |
| Geometric edges including revisits | 46 | 60 |
| Accepted / proposed revisit constraints | 12/18 | 9/31 |
| Selection score before / after | 0.766236 / 0.759085 | 0.605906 / 0.599514 |
| Fitted diameter before / graph / graph plus adaptive | 68.93 / 68.76 / 68.69 | 66.53 / 66.75 / 66.77 |
| Median radial error, same order | 0.15 / 0.14 / 0.13 | 0.07 / 0.06 / 0.07 |
| Combined triangles / seconds excluding initialization and export | 715648 / 20.14 | 340578 / 19.78 |

First can coverage 1025/1260 before and 1030/1260 combined. Diameter difference persists. E108 Test A patch with optimized poses and --refine at 1024 MiB, 755232 triangles in 20.19 seconds, median edge 0.0491, 10911 open edges and 1923 edges shared by more than two faces. Clipped scatter 0.10528. XY coverage 13736/14000 vs 13974/14000 baseline. Depth spans over 0.5 in 92 vs 166 cells. Repeat E108 split with optimized pose copies and --refine. Median/p95 absolute disagreement 0.0283/0.1040 vs 0.0328/0.1263. 10195/13651 vs 9596/13900 common cells within 0.05. Different support and shared poses preclude an accuracy claim.

--marker-track every tenth pair of E106 grid, center and wide gave six locks each including seed. Following samples matched 31–38 sites with RMS 0.0621–0.1345. Apparent translation up to 0.4004 on stationary captures. --board-motion E86a fit 32 markers per pose relative to first and evaluated 104 held-out distances, median 0.0933 p95 0.2928. Pose 13 rejected, peak vertical disagreement 1.317. E87 partial-board set correctly rejected. Synthetic images shifted five pixels recovered one native unit. Outlier and collinear tests passed.

Synthetic out-and-back relief test recovered one loop, score 0.228187 to 0.007936. Injected inconsistent edge downweighted. GPU fusion-only synthetic 0.32-period relief, amplitude 0.065, 16 observations, ordinary moving RMS 0.02965, adaptive moving 0.01792, adaptive stationary 0.04727 at 150/150 columns. A kernel floor restored stationary coverage from 74/150. End-to-end blurred synthetic 0.05 stair rises 0.0493–0.0529 with adaptive p95 0.0441 vs 0.1176 baseline, with fewer supported vertices. Workspace 117 passed plus three explicit GPU tests.

## E110 - Ambient marker movement and recovery

EXStar and vendor services absent, Studio open but scanner idle. SuperSpeed, firmware cooling and ambient only. Initial three-second capture 59 stereo pairs, two triangulated marks. After more dots, 59/59 locked. Stationary median marker-fit RMS 0.0554 and p95 0.1001. Translation deviation from median pose translation median 0.288 and p95 0.725 native units. This limits metrology.

Operator completed the slide, roll and partial pan with delays. 26 seconds, 519 pairs, 519 color, 23880 IMU, 107 cooling samples, no missing, timing outliers or IMU gaps. Partial transport tail 1572864 bytes, no unpaired left. CPU peak 39, support 30, mono 36/35, target 102 feedback raw 255, no blockage or MIPI fault. Channel 0 idle and both input endpoints quiet afterward.

Window detector and local seed alone tracked frames 0–277. Replaying with fixed reference and geometry recovery locked 487/519. Only frame 279 and 450–480 lacked five stereo candidates. Next valid poses at 280 and 481. Median/p95 accepted marker fit RMS 0.0603/0.1007 native. Right slide about 21.5 in negative camera X. Final translation norm 8.24 from starting pose with no physical fixture or known endpoint. Roll peak ~24.0 degrees, single-axis gyro estimate ~24.5. Pan out of frame near 34.6 gyro degrees. Correlations on locked frames 0.9988 roll and 0.9969 pan. See refinement.md for reproduction. No marker-only extrapolation or live fusion. Active optics tests remain separate.

## E111 - Marker assist

Offline only. Verified [marker assist](hybrid.md) with stationary E110 (59/59) and movement (487/519, one unseeded recovery, 489 gyro hints and four prediction-only frames). Marker fit RMS changed from 0.064815 to 0.049215 and from 0.065965 to 0.050643 respectively. The motion acceptance count equalled E110. No traceable accuracy claim. Two original can takes (560 and 559 pairs) gave zero locks and byte-identical input/output pose tables. Detailed single-take Finish on the first gave 477 tracked, one lost, 82 excluded, 786824 triangles.

Synthetic stress check on a private copy only. Inserted stationary 80 by 80 native patches around each E110 A1b first-frame ring candidate in both views of the first can take for zero-based pairs 37–65. Left all timing and control inputs unchanged. This composite deliberately contradicts physical motion. IR clutter initially displaced the rings from the 64 verification windows. Ranking bright apertures and bright backing over a dark annulus recovered six dots in all 29 pairs. Full-rate rebuild accepted 14 and kept geometry on 15 conflicts. Marker fit RMS fell from 0.165191 to 0.154876. Reintegrated 478 poses, 775404 triangles. In a separate geometry CSV marked rows at pair indices 41, 42, 43 and 120 lost. Six dots restored the first three, while 120 stayed lost. Composites change stereo evidence and cannot establish a tracking improvement on real scenes.

Paced replay on RTX 5070 Ti at 40 Hz processed all 560 pairs with zero drops in both the original and composite, 478 accepted preview poses each. Of 120 samples the composite saw 42 candidates, three locks and four conflicts. Peak latency was 60.3 ms composite, 51.1 ms original with assist and 35.1 ms original without assist. Original assisted and baseline both integrated 120 live views with 71734 final preview triangles. Checked annotation projection in a unit test and exercised the inset producer in replay. No interactive desktop or physical test. Formatting, strict workspace Clippy, locked release build, 125 ordinary tests and three explicitly enabled GPU tests passed.

## E112 · Test B

Supervised 12 s RapidFill with 1 mm grid, far 550, gyro and marker assist. First arm blocked by older Studio, closed idle instance and retried. One physical take. User observed a mesh extending below objects despite apparent tracking. USB idle, lights-off ACK 12017 ms, CPU peak 38 C, target 102. 2085 ms preparation, 2317 ms trigger to pose. 559 stereo pairs at 40 Hz, 21 color, 13430 IMU samples, 57 cooling samples, no drops, gaps or unmatched pairs. One final texture interval 8250 ticks and 1835008 partial tail bytes. Mono means 1.790/1.685 to 23.567/19.285 back to 1.812/1.872. Live 476 tracked, one lost. Finish 479 tracked, one lost, 79 excluded, zero marker locks.

Offline native-gain fix produced 92 combined poses and 230 conflicts against baseline. Marker-only retained 337 views with six landmarks, 0.149965 to 0.125915 nominal mm internal fit RMS. Largest unsupported run between accepted poses 99 pairs. Original geometry missed pair 35. Restrict both tables to the 336 common poses including alignment at pair 36. At 368 vertical displacement 118.73 versus 270.29 mm. Identical depth recomputation yielded 830726 geometry and 566618 marker triangles. Within 0<X<110 and 310<=Z<345 native left camera coordinates, percentile 1 to 99 of vertex Y changed from [-189.69,152.36] to [-61.34,121.33]. This is a reconstructed span proxy only. Observed spurious extension below shelf gone with marker solution. Dark foreground object incomplete. E110 motion unchanged at 487/519, previous can control byte-identical poses. 126 workspace tests and strict Clippy passed.

## E113 · Adaptive tracking and tabletop replay

D12.1–9 offline. No hardware access. See adaptive.md. Original Test B 559 pairs, 480 mapping. Marker-only E112 337 poses with longest gap 99. Binary ellipse moments gave 380. Weighted moments reached 414 and a looser threshold regressed to 359, so keep weighted moments and stricter ring checks. Map grew from 7 to 12. Live replay 414 accepted, 66 lost, 14 returns, 401 raw geometry conflicts, 115 live TSDF updates offered and integrated, 40 Hz, no drops or sequence gaps, peak 44.1 ms. Two unmarked can replays sustained 40 Hz and zero queue drops. The older can recording retains one unmatched boundary. Both geometry CSVs were byte-identical after assisted offline processing. E110 ambient movement retained 487/519.

Ordinary assisted Finish processed all 480 mapping pairs. 414 integrated, 66 withheld, 79 other pairs excluded. 392 pose conflicts, 470 gyro hints, 40 prediction-only cases. Pre/post marker fit 0.230880/0.217584 nominal mm. The older 337-pose set fit more tightly at 0.125915. Different support and geometry mean these cannot certify accuracy. Normal Finish mesh 666466 triangles. Slice 1st–99th percentiles -63.65 to 121.35, span 185 mm, frame 340 vertical 223.60 vs 94.40 baseline. Longest gap 28 pairs. Final rerun of the assisted pose solver on the same geometry gave identical CSV bytes.

Shadow mode used the identical 414 poses. In the fixed native region X 0–110, Y -50–20, Z 250–315, occupied integer XY cells rose from 1892 to 1935. Vertex counts 4088 to 4160. The isolated mesh contains 7523 triangles with substantial missing dark material. Synthetic faint plane recovered 32489 of 32489 returned points within 0.5 disparity and zero unrelated matches. Blank test empty. 133 workspace tests and four GPU checks passed. New buttons and live operation need physical verification.

## E114 · D12.10 supervised PCB sweep

EXStar closed, no matching Shining process observed on retry check. USB Studio RapidFill, 30 seconds IR and white, gyro and marker assist, voxel 1 and far 550. First attempt preview-1797362670989.partial stopped at 7446 to 7448 over 500 ticks after 57 pairs. Operator confirmed lights off. Channel 0 idle. Preserve incomplete recording separately. No diagnosis of where that frame was lost.

Retry preview-1797362763773.dlfr. Prepare 1946 ms, trigger to first pair 1375 ms, first pose 2299 ms. Lights off ACK at 30011 ms, peak CPU sensor 40 C. Channel 0 state 0 and passive listen 1 s quiet on both inputs. sensor-replay returned 1279 pairs, 47 texture frames, 28280 IMU samples and 129 cooling samples. No missing frames, timing outliers, motion gaps or unpaired data. 40 Hz and no queue drops. Live 1014 tracked, 182 lost, 29 returns. Overlay showed yellow markers, red conflict, weak Y, tracking pause then recovery. Owner reported frequent loss.

Offline geometry 1198 ok. Assisted poses 1018 ok, 181 lost, 1 weak and 79 controls. 13 landmarks, 798 conflicts. Median accepted marker RMS 0.233 nominal mm. 148 lost with zero inliers, 33 with at least five. Longest gap 30 pairs at mapping time 13.45 s. First and last camera views differ. No drift or absolute accuracy claim. --mesh-poses reproduced the Studio PLY hash with 588204 triangles. --shadow-mesh same poses 588982. Tabletop extraction via CLI 68392 and 68740 triangles respectively. UI export button untested. Support box front is real. Extraction removed box and suspicious near patch above PCB, retained backdrop with tape and PCB.

Owner reports 71 x 71 mm. Private e114-pcb-region.ply keeps original detailed triangles entirely within -135 < X < -53, -52 < Y < 2 and abs(Z + 0.226 X - 1.07 Y - 306.63) < 9. 5930 vertices and 10542 triangles. Before face filtering both meshes occupy 3262 floor-binned 1 mm cells projected on normalized (-1,0,0.226) and unit plane normal (-0.226,1.07,-1) cross that axis. Scene-specific approximation, incomplete edges, possible neighbors. No rescaling. See local/D12-10-report.html.

## E115 · D13 replay and recovery

D13.1–10 offline, no device operation. Procedures in recovery.md. E114 PCB 1,200 mapping frames. Primary loss counts 181 lost, one weak, 79 separate controls. At 13.725 s pair 8074 gave zero original stereo dots and six usable secondary matches. First bracketed pass recovered 74, robust translation pass 131 and saturated-center pass 172. All 172 final recoveries were mapped. Six translation conflicts, two insufficient matches and one unbounded loss remained. Original 1018 accepted poses unchanged. Longest withheld run 30 to 4 frames. Automatic Finish and standalone recovery have identical pose CSV hashes. Standard Finish 598814 triangles. Replay of prior Test B d12finish improved from 414 to 430, including 46 remaining endpoint conflicts.

Sensitivity check on E114 copies only. Hide accepted rows where zero-based CSV line number including header modulo 100 starts at 35 for lengths 1,4,10,24 cycling by hundreds. Clear support, RMS and transform, mark lost and retain geometry and landmarks. Of 99 hidden estimates, 55 recovered. At [60,40,320] the median/p95/max displacement of inverse(reference) times recovered was 0.163/0.561/1.020 nominal mm. Median translation and rotation differences 2.03 mm and 0.40 degrees. This is internal agreement with a shared map, not independent accuracy. The independent older sweep and synthetic tests give additional checks. With 47 keys the graph verified two of two revisit candidates. Capped depth residual 0.813769 to 0.628917 unrestricted, but the transform moved a sample scene point as much as 1.31 mm. Anchored graph 0.787022. Keep graph outputs separate.

Paced live worker on saved data, no hardware. Secondary-only 1087 accepted and 30 returns. With bounded causal recovery 1156 accepted, 43 lost, 21 returns and 308 TSDF integrations. E114 physical baseline 1014 accepted and 29 returns. Prior Test B paced replay 423 accepted and 12 returns vs 414 and 14. Both 40 Hz, no queue drops, gaps or unmatched pairs. These rates do not include fresh USB acquisition. Trigger latency unchanged and not retested.

Matched 1190 poses at 1 mm. Standard vs optional filtered mesh 598814 vs 434214 triangles, 38749 vs 6212 vertices in the suspicious foreground region and 3367 vs 3023 occupied PCB-region cells. Residual specks and missing dark surfaces persist. Native 0.25 mm crop at stride six 318986 triangles. Central 0.1 mm subcrop stride eight 1925046 triangles. Oriented 0.1 slab stride ten 3527118 triangles, 119 observations, clipped scatter 0.15932. Board edges fail the outline test. No physical dimension or accuracy claim.

140 workspace tests, four release GPU checks and the release missing-pair recording check passed. Injected omission at zero-based 57, 1278 complete pairs remaining plus 47 texture frames. Original recording unchanged. Format, Clippy, CLI release and separate Studio release passed. Existing Studio was open, so cargo rustc used --emit=link=local/DepthLab-D13.exe. Private report local/D13-report.html. New hardware validation pending.

## E116 · D13.11 physical evaluation

USB RapidFill 30 seconds, marker assist, gyro hints, 1 mm, far 550. Prior Studio idle, no EXStar or Shining process detected. D13 with per-frame diagnostic fields only. PCB centered against marked upright board, different scene from E114. User observed jumps and right-front false geometry. Lights-off ACK 30009 ms, peak reported 39 C. Post-check channel 0 state 0 and no bytes on either input for 1 second. No additional physical tests.

Private preview-1797364548804. 39.97 Hz, 1278 stereo pairs, 47 texture frames, 27890 motion samples, 129 cooling records, zero queue drops or unmatched pairs. Missing stereo ID 8861 at pair index 51 with a 500-tick jump. The new recovery path kept both neighbors tracked. One texture timing outlier and 524288 trailing bytes reported by replay. Session passed RapidFill verification. Live summary 759 tracked / 437 lost / 102 returns. Paced replay 759 tracked / 439 lost / 102 returns. The active window differs by two frames from the offline window.

Run python scripts/score-tracking.py local/preview-1797364548804. Score all 1200 nominal slots from first ID plus 35, counting skipped acquisition and weak or unassigned frames as misses. 1199 required. Live 759, 63.25%, longest gap 37 slots at 7.925 s. Geometry alone 489, ends at 12.275 s. Marker-assisted 698, recovered Finish 798, 66.5%, longest gap 49 slots at 7.625 s. Recovery audit 302 no geometry, 49 long gap, 43 endpoint conflicts, 3 unbounded, 2 insufficient matches, 1 marker conflict, 100 mapped. 321 offline frames saw at least five candidates but zero matches. Of 742 jointly accepted frames, a point at [60,40,320] transformed by inverse(live) times Finish moved at most 0.582 nominal mm. Shared estimates are not ground truth. The same point moved 36.92 nominal mm across the longest live gap including hand motion.

Standard 825536 triangles vs e116-filter.ply via --consistent-mesh using identical 798 poses, 561304 triangles. Native open box X -90 to -30, Y 0 to 120, Z 170 to 340 contained 25950 vs 3519 vertices. Occupied floor XY cells in X 0 to 90, Y -48 to 0, Z 270 to 355 fell from 2290 to 2147. Residual suspect surfaces remain. See local/D13-11-report.html and e116-stereo.png. Studio tests 12 passed and Studio Clippy clean.

## E117 · D14.1–10 · 2026-12-15

Offline only. Inputs in docs/d14.md in order E116, E114 and Test B. Paced output stems z140, z141 and z142. Finish tables f140.poses, f141.recovered and g142.poses. The two PCB Finish jobs preceded the last two-marker fallback, which had no unresolved eligible frames in those takes. The later replay queue and PNG display changes do not enter pose solving. All results stay private under local.

* E116 initial feedback 875 tracked, combined primary and oblique recovery 1167, trimmed fitting with patch search 1195, final 1198/1200 both paths. Opening pair 8845 gave zero preview points and 33 detailed, then ID 8861 was absent. Pose continuity recovered past 12.275 seconds. Zero processed-frame losses among 1198 usable. The 321 previous association failures motivated the recovery pass. No claim that every correspondence is correct.
* E114 both 1198/1200. First and last scheduled pairs had zero usable depth. Test B 480/480 both. Test B benefited from measured marker initialization, image recovery and one gyro-checked dual-marker corroboration at ID 7224. This branch was added after analyzing that failure.
* Combined 2876/2880, 99.8611%. Both PCB windows fail the per-take gate by one pose each. Maximum scheduled gaps 1, 1, 0. An intermediate Test B replay hit 158.3 ms peak and three queue drops. Increased capacity from three to eight pairs, and fixed replay indexing to count pairs before queuing. Final runs 39.97, 40.00, 40.00 Hz, zero queue drops, peaks 44.1, 46.5, 92.1 ms. This does not guarantee bounded latency in future runs.
* Maximum adjacent movement at [60,40,320] in paced replay 5.633, 4.208, 5.700 nominal mm including intentional motion. Max disagreement with Finish 0.740, 0.821, 0.956 mm. Gyro comparison median rotation discrepancy 0.189, 0.238, 0.262 degrees per adjacent 5+ match pair, best lag +3, 0, +2 ms. Signed median residuals in degrees/second [-0.263,0.049,-0.292], [-0.345,-0.051,-0.330], [-0.147,0.039,-0.406]. No independent trajectory reference.
* E116 fixed 798 D13 poses, visibility pass d14vis left 3/25950 suspect vertices, 2119/2290 PCB cells. With D14 poses f140 and f140.consistent, 32770 to 256 suspect vertices (99.219% reduction), 2393 to 2237 PCB cells (93.481% retained), 879622 to 460460 triangles. Full mesh still exhibits the artifact. See local/D14-comparison.html. Counts are regional proxies. Data and threshold selection overlap.
* Workspace formatting, strict Clippy and default release build passed. Studio release built with a separate link name to leave the open app alone. 147 workspace tests, four separate GPU tests and the separately enabled USB omitted-pair fixture passed. No physical commands. D14.11 open.

## E118 · D14.11 physical validation

D14.11 supervised USB RapidFill, preview-1797366252373. 30 s unpaused, gyro and Marker assist on, preview off, 550 far, 1 mm. 1279 pairs and 47 color, 40 Hz, 0 drops, gaps or unmatched. 1941 ms prepare, 2302 ms trigger to pose. CPU peak 40 C, lights off ACK 30009 ms, USB idle. Owner reported much better tracking with a little false geometry. Return to original pose unconfirmed. First vs last pose differs about 172 nominal mm and 20 degrees, so this is not a closed-loop accuracy test.

Use scripts/regress-tracking.py 1200 local/preview-1797366252373.csv --physical --finish local/preview-1797366252373.poses.csv --take local/preview-1797366252373.dlfr. Host active indices 33 through 1232 vs nominal 35 through 1234 inclusive. First slot 0 live / 31 detailed points. Last two slots 63725 and 63130 preview points with active false. Live 1197 consecutive poses, 99.75%, longest gap 50 ms. All middle phases continuous. 190 conflicts flagged, no tracker returns. Live vs detailed common scene point p95 0.110 and max 0.748 nominal mm. Pre-correction ICP 950 poses, Finish and e118-replay.csv each 1199, 99.9167%, single opening miss. Do not retroactively score the new live logic as passed.

Full vs consistent mesh 1014678 vs 511833 triangles. Registered 16 corresponding marker centers to E117 f140 via rigid fit in native axes. Max marker discrepancy 1.71 nominal mm. See private local/e118-align.py and D14-11-aligned.html. Prior suspect box vertices 8943 to 0, PCB XY cells 2271 to 2099. Regional proxies only. Genuine holes remain. Built separate e118 executable after the test. Studio 13 tests, workspace strict Clippy and formatting passed.

## E119 - PCB inspection

D15.1-10 offline on E118 only. See [D15](d15.md) for method, settings and limits. Private local/board15 and component15 plus D15-inspect.html. Disjoint subsets dense15even/odd median absolute height difference 0.0721 mm, p95 0.3145. Color resolves leads missing in depth. Release final15.csv passed 1199/1200, suspect preview vertices 89 to zero and 598/615 PCB cells retained. Workspace, four GPU tests, strict Clippy, builds, numeric scripts and Edge viewer checked.

## E120 - D16 PCB and STEP comparison

E118 offline only. See [D16](d16.md) for tests and settings. Local D16-Inspection.html, D16-heights.png, verified16.photo.ply and fused16.png. Full 0.05 grid 1082815 vertices. Shield absolute median discrepancy 0.108 mm, 25.44% within 0.05. Four hole residuals 0.77 to 1.06. Replay final16.csv 1199/1200. Workspace 153 tests plus five explicit GPU tests passed. No physical operation.

## E121 - Markerless IR tracking

Offline only, using --score-markerless. No sticker matches or visual patch assistance. With dots physically present in the E118 images, mlbase had 444/1200 scheduled poses, then 755 losses. ml4b had 1199/1200 (all usable) at 40 Hz with no queue drops. ml4hold E116 had 1198/1200 (one absent, one weak), ml4pre before stickers 1199/1200, ml4can 478/480. All four had poses for every usable frame. Coverage across the four was 4074/4080, below 99.9%. Do not infer motion accuracy from acceptance.

E118 ml4b compared with prior marker-assisted Finish, evaluated only after solving. Disagreement at camera point (60,40,320) mm median/p95/max 1.192/3.623/5.439 mm. E116 vs recovered on only 798 overlapping accepted frames p95 5.078 mm and 5.804 degrees. Older tracking had jumps. Neither reference is truth. With detailed tracking ml4finish p95 live disagreement 4.667 mm. Matching live stereo for pose and detailed stereo for fusion in ml6finish reduced this to 1.675 mm, still 5.42 mm max. Same 1199 poses accepted and 1061136 triangles. Residual discrepancies need investigation including preroll sample availability.

155 workspace tests, strict clippy, formatting, release builds and six explicit release tests passed. Synthetic markerless sweep 1200/1200, p95 scene point error about 0.054 mm under simulated noise, occlusion and intermittent gyro. Flat surface and unsupported-motion controls included. Synthetic results are not hardware accuracy. Private artifacts under local/.

## E122 - D17.6 markerless physical sweep

Studio e8f7a0a markerless, direct 30 s guided RapidFill, USB SuperSpeed, no EXStar process or matching vendor service detected. Operator supplied marker-free scene and reported loss without recovery. Firmware cooling monitored, CPU peak observed 41 C, lights-off ACK 30010 ms, USB idle. Local preview-1797370411454, raw 1279 pairs at 40 Hz, 47 texture frames (one timing outlier), 27980 motion samples without gaps. No queue drops, missing packets or unmatched pairs reported. No marker or patch assistance.

Live and --mesh on the saved project each tracked 480/1200 scheduled (40%), one weak initial slot and 719 consecutive losses. Last accepted ID 14609, 10908 points, support 120. ID 14610 at 12.025 s had 10619 points. --texture-view indices 18 and 19 bracket the transition from PCB plus printed carton to mostly carton. Peak angular speed about 45 deg/s in 11.5-12.2 s. Suspect poor geometric constraints, exact rejection cause unproven. Index 44 shows PCB again. Median depth count 74917 in final second, still no recovery. Local d176.ply partial 491080 triangles. scripts/regress-tracking.py 1200 with --physical --finish local/d176.poses.csv and markerless-report.py agree on common poses. No closure or dimensional claim. Test natural features and earlier-view retrieval with independent depth checks, reject ambiguous planes and retain E121 controls.

## E123 - D17.7 through D17.15

[D17](d17.md) covers the methods and residuals. E122 original live and local/d17suite, d17fs and d17fg dropout traces, d17cm and d17ch Auto, d17af.poses.csv baseline, d17model.csv refined and d17verified.ply. Local D17-Tracking.html displays the paired traces. Offline only. One timing goal and the pooled availability target still miss. 159 workspace tests and six explicit release tests passed including synthetic visual return and known-motion controls. No scanner access.

## E124 - D17.16 A and optional smooth mesh

Supervised D17 USB RapidFill, no EXStar process or matching service observed, direct SuperSpeed. User confirmed marker-free setup and observed relocalization and roughness. USB idle, lights-off ACK 30015 ms, peak displayed CPU 41 C. Trigger to pose 2401 ms. Capture preview-1797371716512, 1279 pairs at 40 Hz, 47 color with one timing outlier, 27990 continuous IMU samples. No USB gaps or queue drops. 987/1200 scheduled, 1176 usable. One weak initial frame plus interruptions [15.750,15.800), [19.375,21.575), [26.700,29.750) seconds including 23 weak frames in the last interval. 2 long returns plus one two-frame interruption. Poses at endpoints differ by 128.3 mm and 16.77 deg, no confirmed physical stop. First and near-last texture views show different framing. Do not label this drift. Live vs d1716a.poses.csv 987 common poses, p95/max scene point difference rounds to zero. Largest raw gyro vs solved angular difference across the two long gaps about 4.06 degrees. No accuracy claim.

d1716a.ply 859052 triangles. Reintegrated first 629 accepted poses separately (a16first) and found the floating fragment and ripples already present. Optimized a16model with 18/38 model corrections and five loop edges. a16clean consistency filtering leaves 431686 triangles with missing box surfaces. Compare -fair derivatives only. Earlier -smooth files used a looser displacement limit. Final full mesh median adjacent angle 4.921 to 2.104 deg, p95 49.936 to 50.378. Largest connected component 280424 triangles, median 2.801 to 1.166, p95 30.972 to 29.614, p95 vertex motion 0.134 mm. Multi-view filtered median 3.406 to 1.152. These are roughness proxies. No new data gained. Local D1716-A.html uses sibling PNG and PLY files.

## E125 - D18 mesh quality and CAD verification

[D18](d18.md) records E124 quality fusion and E118 fixed CAD comparison. Shared-cell roughness median 0.0951 to 0.0506 mm with less area. Board 68.645% and shield 26.773% within 0.05 of nominal height. Small packages still underestimated. Standard and dense stress each processed 1200 with zero drops. Formatting, strict Clippy, workspace 164, release ignored 6, release CLI and Studio builds, synthetic relief and topology checks passed. Offline only.

## E126 - D19 sensor and view evidence

See [D19](d19.md) for E91 repeatability, E118 per-view registration, E122 and E124 consistency, three texture masks, synthetic laser noise and vendor comparison. Workspace 167 passed, six additional release tests passed. Strict Clippy, formatting, release builds, local and standard GPU benchmarks, Python synthetic precision checks and viewer script syntax passed. No Hub execution or hardware. Physical control remains open.

## E127 - D20 tracking and dimensions

[D20](d20.md) records the six-take paced experiment, E124 recovery ablation, graph checks, two mesh weighting trials and matched step protocol. No physical operation or vendor execution. Workspace 172 passed and six extra release tests passed, including a 1200-frame synthetic sweep with median/p95/max world-point error 0.031/0.054/0.061 mm. Strict Clippy, formatting, release builds, Python synthetic checks and viewer script syntax passed. No physical accuracy claim.

## E128 - D21 revisit and dimensional checks

[D21](d21.md) E128 recorded six paced takes and native-resolution CAD, board, gyro and synthetic checks. 174 workspace tests and six additional release tests passed. Formatting, strict Clippy and release build passed. Synthetic rigid correction p50/p95 0.016/0.029 mm with known correspondences and injected outliers. Node syntax checks passed on both HTML viewers. No physical UI, hardware or vendor test.

## E129 - D22 drift and accuracy

[D22](d22.md) records native trajectory optimization, two detector families, five-fold validation, reversible snapshots, simulated motion and paired step checks, full-resolution stereo and two CAD variants. No hardware access. The six-take suite measures availability separately from alignment. Formatting, strict Clippy, 176 default workspace tests, six explicit release stereo tests and release build passed. The D22 comparison viewer passed Node syntax checking.

## E130 - Physical validation and replay

Stationary and guided USB checks, offline replay, six color exposures per stationary pose, 162 held-out links and mesh comparison in [D22.11](d22-11.md). Segment wrapper reproduced the independent fit table byte-for-byte. Injected interior gap, wrong tick and nonzero lost boundary were rejected. Repeated edge sensitivity tests. No Rust changes or workspace rebuild.

## E131 - [EXStar detail](exstar-detail.md)

Compared native crops, front consensus, quality and saved vendor cloud. Synthetic step and missing strip passed. No Rust edits or hardware access.

## E132 - [D23 performance and observations](d23.md)

E130 B paced, burst and actual host timing replay with concurrent disk mirror and raster. Primary traces agree except time. A2 short check and 3.91M row native history passed. Formatting, strict workspace Clippy, 178 default tests, six explicit release stereo tests, release builds and diff checks passed. No hardware access.

## E133 - [D23 supervised USB sweep](d23.md)

1199/1200 live and offline, zero dropped pairs. Same non-timing replay trace. Full and withheld native closure abstained. Hardware, timing and mesh details in D23.

## E134 - Offline finishing

[D23 patch experiments](d23.md#e134--offline-native-front-patch) on E133. Saved data only. Workspace tests, clippy, release build, six prior explicit GPU tests, new compact GPU regression and synthetic Python patch checks passed. No changes to the vendor project or device.

## E135 - D24 offline HQ

[D24 experiments and reproduction](d24.md) with the D23 take, STEP, EXStar cache and synthetic geometry. Workspace tests, clippy, fmt, release build, nine explicit GPU tests and CLI replay passed. Windows held the running executable during a build. Rebuilt after replay and verified final binary on v24check, 100 views, 124876 vertices, 236960 faces. No GUI interaction, no hardware or vendor changes.

## E136 · Offline stereo sweeps, laser evidence and sparse meshing

See [D25–27](d25-27.md) for replay, ablations, synthetic checks and quantitative comparison. At matching 600 views sparse projected triangle coverage improved 71.60% to 78.23% with more tears and substrate outliers. The .10 mm sweep was less repeatable. No scanner operation. Workspace tests 182 passed plus nine release GPU checks. Studio built and CLI exercised, GUI controls not tested interactively.

## E137 · D28

[E137](d28.md) verified the EXStar Group_1 mesh and evaluated stereo cost volumes, alignment, angular voting and bounded patch updates on E133. Coverage 91.83% vs 97.79% Hub, relief correlation .325 on common columns. No new scan or laser activation.

## [E138 · D29.1](d29.md)

Two supervised guided captures, verified shutdown, 2398 poses, weak Arc endpoint consistency. Studio tests 18 passed, clippy and release build passed.

## E139 - [D29.2 through 12](d29.md)

Offline pose fits, point modes, stereo rescoring and metrology. 38 selected views. Revised coverage 92.33%. Fine relief unchanged. Synthetic D25, D28, D29, fmt, 18 Studio tests and Studio clippy passed. Repeated stereo PLY byte-identical.

## E140 - [D30](d30.md)

Offline 239 observations plus 39 oblique depth patches from overlapping data. Supported coverage 92.57%, illustrative 97.62%. DX12 raw winner agreement 99.648%. Physical accuracy unverified. D25/D28/D29/D30 synthetic checks passed, 86 Rust tests passed, 9 ignored, fmt and clippy clean.

## E141 - [D31](d31.md)

Four brief ambient USB checks. A/B clipped and C occluded. D passed all 120 sites and USB returned idle. Stationary two-window median rigid difference .01834 mm. Stereo bundle, continuous DX12 interpolation, split sampling and weighted fusion evaluated. 183 Rust tests passed, 10 ignored. D25 and D28 through D31 synthetic checks passed.

## E142 - [Active stereo research](reconstruction-research.md)

Replayed E130 stationary raw recordings and E141 splits. Among 293,414 shared sites, 11.19% differ by over 0.5 mm. The first split’s exposure flags separate 19.49% from 10.32% large disagreements. Verified independent labels, shifted proxy, synthetic edge and threshold controls, and the offline HTML view. Rust workspace tests passed 183 with 10 ignored. Formatting, Clippy, release build and Ruff passed. No device access.

## E143 - [D32](d32.md)

Four guarded SuperSpeed IR bursts, 238 matched pairs, 28 lit, one excluded terminal mono0, idle and quiet after each. Fitted and tested two angular layers, real estimated ranges 275–414 mm. On D, 9 px stereo-only and locally gated pattern checks gave 230 and 279 of 288 within one disparity pixel of the same-take plane. Fails to generalize to 180 mm. No device writes to calibration.

## E144 - [D33](d33.md)

Two archived ambient timing tests, four fixed IR replays and equal-budget simulations. At simulated 315 mm moving, 79.83% of flat sites within 0.05 mm mixed vs 53.21% best fixed. Only 16.08% of edges met that threshold. No live HDR. Seven deterministic tests passed, 183 Rust tests passed and 10 ignored. Formatting, Clippy, release build and Ruff verified.

## E145 - [D33 physical](d33-physical.md)

SuperSpeed, EXStar and services absent. Short, reference and long camera settings each returned 59 matched pairs and seven lit. Stationary then moving 40 Hz returned 239 complete pairs each. All 16 changes visible in both eyes at requested completed count + 2 zero-based. Stationary full crop repeat within 0.05 mm was 40.83% short vs 38.78% mixed. No independent dimension proof. Every run ended idle and quiet.

## E146 - [D34](d34.md)

Registered 119/124 eligible views. Two independent processing runs on the same recording reproduced the height grid. Separate 400 ms blocks gave 84.15% overlap and 63.29% of full crop within 0.05 mm. Frame estimates miss the caliper target. Combined projected coverage 92.52% vs EXStar 97.79%. See D34 for the corrected axial export, data paths and limitations. 185 Rust tests passed and 10 ignored. D31 numerical checks and 17 D32–34 tests passed with warnings as errors. Release build, Clippy, Rust formatting, Ruff and exported triangle indices verified.

## E147 - [D35](d35.md)

Replayed 119 moving pairs and reconstructed ten groups spanning 358 stereo views. Pooled full-crop repeat within 0.05 mm rose from 63.29% to 68.63%, 68.20% with separate refinement. The corrected comparison covers 93.24% vs 97.79% EXStar. Caliper and rendered stereo tests still expose substantial edge biases and missing saturated surfaces. See D35 for the common-site comparison, exposure evidence, synthetic and learned trials, negative results, mesh audit and command sequence. No new hardware tests.

E147 verification passed. Cargo format, workspace Clippy with warnings denied, workspace tests (185 passed, 10 ignored), locked release build, D31 numerical audit, 30 D32/D34/D35 unit tests with Python warnings as errors, rendered D35 reference and six mesh audits. Ruff checked the 17 new scripts. Regenerate large transient stereo costs with groups35 when needed. Original captures and private results remain outside Git.

## E148 - [D36](d36.md)

Offline D36.1–10. 209 stereo pairs produced 16,707,772 repeated observations for the volume experiments. The separate 119-view moving replay yielded 70.35% of all sites within 0.05 mm across time blocks. Prefer the 69.46% unchanged-footprint variant vs 68.20% D35 because it reduced large disagreements. The stricter comparison gained just 55 cells with cross-session evidence, 93.27% projected coverage vs 97.79% EXStar. D36 frame estimates miss calipers by 0.156–1.098 mm. Four archived planes and 72 synthetic scenes exposed a conflict between lower noise and preserved relief. Read-only log study observed 634 speckle exchanges near mono exposure requests. No live activity.

Verified six final PLYs, cache lengths, fusion masks, exact model retraining and exact per-frame recovery on three sampled groups. Cargo fmt, workspace Clippy, workspace tests (185 passed and 10 ignored), locked release build, D31 numerical audit, 46 offline Python unit tests across D32/D34/D35/D36 and Ruff passed. See D36 for reproducible commands, negative controls and scope.

## E149 - [D36.11](d36-physical.md)

Six supervised IR-only stationary checks and a 40 Hz bracketed sweep completed with USB idle and quiet, cooling active and vendor processes absent for DepthLab. All seven acknowledged IR off. A separate owner-operated IR scan yielded a verified 3,944,045-point ASC and 5,167,686-triangle EXStar PLY. 123 usable DepthLab pairs gave 78 aligned views. Hub and wide central face coverage reached 72.66% and 99.94%, with measured steps of 2.111 and 2.139 mm against 2.00 mm thickness. Gaps preclude outside mesh dimensions. See the report for selection, operator sequence, settings, private paths, hashes and limitations.

Cargo formatting, locked workspace Clippy with warnings denied, workspace tests (185 passed, 10 ignored), locked release build, 16 D36 and 13 D36.11 Python tests with warnings denied, Ruff and mesh checks passed. Repeated wide fusion gave a byte-identical PLY.

## E150 - [Continuous USB scanning](continuous.md)

Two separate monitored 30 s Shift and Arc USB passes completed with EXStar closed. Each returned 1,279 stereo pairs and 47 color images, with zero gaps, confirmed light shutdown and USB idle. Arc raised ten drift alerts. The owner requested continuous support before further experiments. Re-audited both takes and verified an injected one-pair gap on Shift. An opt-in 125 s paced disk exercise using repeated images wrote 20,380,157,464 bytes with 5,000 mapping pairs and 101,580 generated motion samples. A separate hour-long simulated index test crossed tick rollover. The locked workspace suite passed 195 tests with 11 ignored, including the two opt-in cases run separately. Formatting, Clippy with warnings denied, locked CLI and workspace release builds, the synthetic import audit and diff checks passed. See the report for repro commands and limitations.

## E151 - [Continuous PCB replay](continuous-pcb.md)

The scanner completed one 120 s supervised USB RapidFill take with EXStar closed. Verified 4,877 complete stereo pairs, 178 color frames, 100,730 motion samples, dark shutdown and idle. Offline rebuild tracked 4,796 frames, lost zero and generated 1,516,358 triangles. There were 13 live drift warnings. A side-view audit found 48,615 single-frame cells among 148,825. The diagnostic retained 68,796 points. See the report for provenance and false rejection. Repeated local registration and fusion reproduced all eight patch meshes. Locked workspace tests passed 197 with 11 ignored. Eight hardware-free Python controls, Ruff, formatting, locked Clippy, CLI release, all other workspace packages and a separate release Studio executable passed. Left the running GUI undisturbed.

## E152 - [D37.1 through D37.10 and D38](d37-38.md)

Replayed the existing continuous take, Shift, Arc and can with the point cache. Upper and lower window counts went from 7055 / 11195 to 131 / 4650 with corrected poses. Verified three corrected trajectories and rejection of the weak can take. Held-out RGB p90 fell from 16.731 to 0.538 mm and IR from 13.986 to 1.044 on the 120 s take. Reintegrated 4796 accepted poses using standard and adaptive fusion, compared five local variants to a prior EXStar mesh and STEP and tested a known curved synthetic target. The RGB and stereo pose checks share observations. No new physical measurements. Timed preview dropped frames on both versions under GPU contention. Locked tests passed 199 with 11 ignored. Explicitly ran all nine ignored stereo tests in release, including GPU, phase and markerless checks. Seventeen Python tests, Ruff on D38 scripts, formatting, Clippy and release builds passed. Studio linked separately as depthlab-studio-e152.exe. No scanner or EXStar operation.

## E153 - [D39.1 through D39.10 and D40](d39-40.md)

Offline replay of the long PCB, Shift, Arc and weak can. Eleven gross IR pair conflicts omitted, four on held edges. Remaining maximum PCB discrepancy against earlier local fits 3.309 mm. Rebuilt 96, 191 and 400-view volumes, checked 17,844 common cells against the saved EXStar surface, and compared a separate 78-view SD adapter test to calipers and EXStar. The 400-view export reproduced byte for byte after parallelization. Combined RGB-D and motion extraction reproduced the earlier Arc correction, maps and mesh. Final combined Shift worker used 100 views. Recorded Shift pressure reached 40 Hz with zero queue drops. No sensor or vendor interaction. Locked Rust tests passed 203 with 11 ignored. The nine ignored stereo tests passed separately in release. Python controls total 41 across test39, test38, test3611 and test151. Clippy, release builds, formatting, Ruff and whitespace checks passed.

## E154 / D41 and Studio controls

See [D41](d41.md) for hardware conditions, offline commands, mesh scoring and limitations. The vendor guard initially blocked Studio with Hub open. After normal closure, the hardware ran at SuperSpeed and returned idle. Replayed the saved button take with sensor-replay. Studio displayed the 6,573,799-triangle PCB mesh, then the actual 24-second scan completed standard and detail processing. The final build opened the saved pair, zoomed in, switched to standard and back at matching framing. Physical start and exposure commands observed. The timer ended the take. A separate early-stop confirmation is outstanding. Auto metering has only synthetic coverage.

## E155 / Studio UI1 through UI8 and saved mesh orbit

[Offline steps](ui.md) use the E154 button recording and a private project copy. No hardware commands or vendor interaction. Playback reported 1,037 pairs, 38 color frames, 39.96 Hz, zero queue drops, one recorded gap and zero unmatched. Observed sensor panels, browsed saved surfaces and exercised measurement and section tools during processing. Cancelled once in standard integration and once in detail. History recorded both cancellations. The second kept the completed standard result. A fresh rebuild completed in 139 s with 955 tracked, one lost and 81 excluded. The 634,628-face standard and 1,991,332-face detail PLYs each matched their E154 SHA-256 exactly.

The RTX 5070 Ti passed four real GL framebuffer checks, swapping near and far selection and viewing an asymmetric landmark from front and back. The first version of the probe uncovered a stale color clear between test draws. Clear both attachments per draw. Verified the saved adapter orientation against the recorded texture view. Opened the separate E153 PCB mesh with 3,361,305 vertices and 6,573,799 triangles. Orbit drags through oblique and rear views preserved the triangle count. Rear status turned amber. Front restored the upright fitted view. No incorrect overlap seen in the inspected views. A box picked 15,309 faces and Undo cleared the highlight and count. Holes in reconstructed surfaces remain holes.

Locked workspace tests passed 220 with 11 ignored, including 38 Studio passes. All nine ignored stereo tests passed separately in release with one test thread. The long USB writer and USB omission fixture checks were skipped. The latter needs a gap-free source. Formatting, workspace Clippy with warnings denied, locked release builds of CLI and Studio, Ruff on pipeline40.py and whitespace checks passed. Physical center early stop, the new pause and resume workflow and opt-in Auto remain unverified.

## E156 / Home, saved-surface alignment and retention

2026-12-18. Used [Home](home.md) on Windows. An isolated named project opened two copies of the 634,628-face E154 standard mesh. Clicked three matching points on each, previewed and saved. The identity control matched 7,909 of 7,909 samples with 0.000 mm displayed RMS. The 1,269,256-face assembly reopened in the GPU viewer. The logo returned to Home from the viewer and calibration setup. Opened connection setup without polling. The release Home page listed 29 real recipes. A read-only review found 5,131,969,420 bytes referenced by two recipes with three validated surfaces. Backed out with no deletion. Removal tests used disposable fixtures only.

Used the owner's EXStar IR adapter STL with 189,207 triangles and the E154 detail mesh with 1,991,332. Computed candidate paired vertices using compare41 local and button_scene around the adapter. Used six points around and across the step, separately testing the two possible in-plane orientations. The wrong orientation still aligned part of the flat backing. Dense nearest-neighbor coverage within 2 mm was about 49% versus almost 100%. Chose the orientation with more whole-scene agreement. Studio reported landmark RMS 0.241 mm, 7,449 of 7,449 sampled source vertices within 2 mm and sampled match RMS 0.339 mm after two refinement iterations. Reopened the 2,180,539-face output. This is a registration experiment between two IR acquisitions with related landmark selection. It does not establish absolute accuracy, seam fusion or laser performance.

Repeat with DL_REFERENCE set to a DepthLab PLY, DL_MOVING to the mm STL, DL_PAIR_OUT to a private output folder and DL_LANDMARKS to whitespace rows of moving XYZ followed by reference XYZ. Run cargo test --release --locked -p depthlab-studio paired_surfaces -- --ignored --nocapture. The separate check_completed_take test uses DL_REVIEW_RAW and calls review only. Synthetic checks cover partial overlap, noisy seeds, degeneracy, proper rotation, disjoint surfaces, mixed folders, malformed STL, non-overwrite, cancellation, shared-take and changed-file refusal. Locked workspace tests passed 225 with 13 ignored. Both private tests and all nine ignored stereo tests passed separately. Skipped the long USB writer and omission fixture. Formatting, Clippy with warnings denied, release CLI and Studio builds and whitespace checks passed. No scanner, vendor process or live calibration test was needed.

## E157 / Untimed Studio, surveyed markers and mesh review

2026-12-18. Software only. See [Studio](studio.md) and [Home](home.md). Ran the locked workspace suite (230 passed, 13 ignored), formatting, Clippy on all targets with warnings denied, and release builds. Separately ran nine ignored stereo checks including the GPU paths, and two ignored Studio checks. Paired geometry retained 7,449 of 7,449 samples within 2 mm, RMS 0.339 mm. Read-only storage review validated one surface and 5,130,133,686 recorded bytes. A twelfth optional test passed after omitting one stereo pair in memory while reading an intact RapidFill recording. Skipped the separate 25 GiB duration fixture. No live USB, sound, light or calibration commands.

Derived a 12-center reference from an earlier marked E112 recording, then rebuilt a copy twice with DLPROJECT5. Second survey translated all centers +32 mm along X. Of 559 pairs, 480 were in the mapping interval. Both solves accepted the same 433 frames and held out 47. The maximum discrepancy of the accepted translation differences from the prescribed shift was under 0.0002 mm. Median mesh coordinates moved by about (32, 0, 0.001) mm. This checks coordinate propagation only. The survey came from the same recording and there was no independent accuracy reference. Fixed recipe playback processed 559 pairs at 40 Hz with no drops, gaps or unmatched inputs, 433 accepted, 47 lost and 21 returns. Live TSDF integrated 125 updates and ended with 159,508 preview triangles. Synthetic cases exercise loss, reordered points, reacquisition, ambiguous surveys and recipe independence.

Windows UI checks used a disposable named project and a copy of a standard scan. Selected and framed 149,152 of 634,628 triangles, kept that component and saved a new layer. Selecting the component again did not mark the copy dirty. The original stayed available. Initial review clipped the upper edge of the copy due to percentile bounds. Switched the GPU mesh viewer to full extents and verified reopening the copy showed the entire part. On the regular library, 29 loose recipes opened under Earlier scans. Switched a paired scan from 2,780,646 detail faces to 606,354 standard faces and back at the same viewpoint. Clicking the logo returned to Projects. Scanner sounds and physical stop still need an operator check during sustained acquisition.

## E158 / Standard replay, dense GPU stereo and partial recovery

Offline only, no scanner, illumination or vendor operation. Reproduce with [the release commands and tests](dense-stereo.md). Private inputs stay outside Git. The failed continuous RapidFill take was 23.79 GB with 5,930 stereo pairs at 40 Hz, 218 texture images and zero queue drops, missing pairs or unmatched images. Its standard history reported 5,278 tracked, 572 lost and 80 control pairs. Original preparation and standard output timestamps were 298 s apart. The pipelined --mesh command took 171.40 s on the same recording. Both the PLY (1,471,690 triangles) and poses CSV had identical SHA-256 to the originals.

The failed detail job computed 440 coarse maps and 1,114 infrared links. The color graph had 132 linked nodes, dropping to 131 of 197 after the independent split, below the required 134. Twenty-four of those 197 synchronized exposures had lost poses. The failure occurred at verify39 before native matching. Gaps of 233 and 221 missing poses also exceeded the four-second limit. The dominant interval was frames 87 through 4502 with 4,415 of 5,278 tracked pairs. Later intervals had 633 and 230. This is time coverage, not measured surface coverage.

For this interval compare 368 identical rectified pairs. CPU OpenCV native processing took 100.93 s with its coarse maps already computed. Rust computed both scales in 3.99 and 4.12 s on the RTX 5070 Ti, including map writes in the timed loop. The two DLMATCH1 files had identical SHA-256. Device-wide utilization samples during matching were 66 to 76 percent with lower startup values. These are stage timings with different algorithms. Across 23 equally spaced views, median per-view nonzero native counts were 102.9% of the CPU reference, overlap covered 81.6% of reference pixels and median per-view absolute difference at shared pixels was 0.232 mm (median of p90 values 0.724 mm). Differences from a reference algorithm cannot establish the accuracy of either implementation.

The automatic partial job linked 120 of 143 color views after withholding and accepted 1,106 of 1,119 IR revisits. Held-out median and p90 registration residuals in mm changed from 1.422 / 3.763 to 0.294 / 0.751 for color and 0.783 / 1.703 to 0.567 / 1.024 for IR. Single-pass input extraction took 30 s. GPU matching overlapped color feature processing. The verified volume was ready at 59.67 s. Extraction exceeded six million edges at 0.38 mm. The 0.48 mm fallback finished at 88.95 s, producing 2,666,240 vertices and 5,047,529 faces. Direct 0.48 mm processing took 74.30 s and matched the automatic result byte for byte. These times start from existing poses. The recovery is a separate layer sharing the original recording.

A second recording with 100 selected views completed full detail at 0.38 mm in 23.31 s. It retained 33 of 44 color views and 550 of 557 IR links. It generated 3,155,804 faces compared with the earlier 2,780,646. Held-out color median / p90 were 0.141 / 0.399 mm and IR 0.334 / 0.787 mm. The synthetic plane with 400 px native disparity retained every tested interior pixel and rejected the nonoverlap region and a subsequent entirely blank pair. Median synthetic depth errors were 0.020 and 0.010 mm at the coarse and native scales. Ideal pixels do not establish 0.05 mm physical accuracy.

Final release repeat took 101.36 s in a separate run with overlapping local test activity, logged the exact edge limit, removed temporary matched.bin and produced the same SHA-256 mesh. The Rust workspace passed 232 tests. All ten opt-in stereo tests passed separately in release mode, including the 1,200-frame synthetic sweep. The 45 Python checks, Ruff, formatting, Clippy, CLI and Studio release builds passed. Skipped separate private alignment, retirement, acquisition gap and 25 GiB duration fixtures and live UI operation. No changes to capture or on-device settings.

## E159 / Checked streaming, faster geometry and Studio navigation

Use [E159](e159.md) for replay commands, experimental switches and remaining physical checks. No scanner connection or acquisition was attempted. Compared release builds on the same computer and the same two private Rapid recordings. Timings are wall times for individual runs, sensitive to OS file caching and concurrent load. Detail timings start with the pose table already present.

| Measurement | E158 | E159 | Geometry |
| --- | --- | --- | --- |
| Long standard replay | 171.40 s from previous run | 151.66 s standalone | SHA-256 identical PLY with 1,471,690 faces and identical pose CSV |
| Short automatic detail, 100 pairs | 28.41 s | 20.20 s and 16.76 s final | Identical depth volume and 3,155,804-face PLY at 0.38 mm |
| Long automatic detail, 368 pairs | 103.06 s | 62.87 s before Rust graph, 51.58 s final | Same verified depth volume. Old capacity retry at 0.48 mm had 5,047,529 faces. New 0.38 mm output has 4,441,894 vertices and 8,396,835 faces. |
| Long fixed 0.48 mm extraction | Automatic fallback reference | 10.58 s from volume | 5,047,529 faces and byte-identical PLY |

The first combined standard experiment took 192.33 s during other work. Avoid treating any one speed ratio as typical. The final long run completed the input plus GPU depth stage in 12.10 s and produced verified depth.vol by 34.71 s. The old input stage alone took 34.97 s. The accepted window remains partial, 4,415 of 5,278 tracked pairs from 5,850 total. Verified support remained 120 of 143 color views and 1,106 of 1,119 IR revisits. Median and p90 held-out residuals match E158 at 0.2944 and 0.7514 mm color, 0.5673 and 1.024 mm IR. The short replay retained 33 of 44 color views and 550 of 557 infrared links. Neither timing nor equal output demonstrates 0.05 mm physical accuracy.

The initial GPU rectifier changed 25 luma pixels and 8,574 depths on 100 pairs. Constraining interpolation rounding removed all observed changes. On the short volume, experimental GPU voting produced 3,155,796 faces versus 3,155,804 reference. Symmetric nearest vertex distances had median and p99 zero, but 80 and 84 vertices respectively exceeded 0.05 mm. Maxima were approximately 0.50 and 0.33 mm. Retain CPU voting. The acquisition worker cached one of twelve candidates at unrestricted offline reader speed. With nominal 40 Hz pacing and one deliberate backlog it cached nine, then ten on repeat. Reused results matched fresh GPU calculations. The final repeat additionally checked native CPU rectification and the original matcher. Corrupted or stale scratch inputs fell back to fresh work in tests.

A detached GUI rebuild saved standard but failed at worker launch with Windows error 50. A minimal detached-console reproduction separately gave error 6 with inherited input and succeeded with null input. The GUI retry using null input finished in 201 seconds from Reprocess through both outputs. The saved detail matched the independent release rebuild exactly. The first test duplicate was archived outside the project. Reopening the 0.38 mm layer displayed all triangles. A fast box drag selected 176,083 faces. Cube drag and a right-face snap retained that selection. Tests cover right-button orbit, middle pan, fast press and release, and loss of focus. No trim was saved.

239 workspace tests, ten opt-in release stereo regressions, the paced GPU recording test, 49 Python checks with native workers, synthetic import audit, Ruff on the modified worker modules, formatting, Clippy and release builds passed. The legacy stereo sweep script was exercised by the format tests. Other opt-in hardware and private fixtures were skipped.

## E160 / Closed output during replay

Two offline rebuild histories stopped at 103 and 102 seconds with the old generic panic message. Both referenced the same recording as a successful build. Neither created a pose table, standard PLY or detail directory. Those histories did not retain the panic payload. These failures occurred upstream of E159's Python child launch.

A Windows console check showed that FreeConsole left the previous numeric stdout handle in place. After opening read-only files, a print on the detached process panicked with access denied. As a separate controlled test, run the E159 release with --mesh, the failed recipe and a fresh output path. Redirect stdout to a pipe, close its read end immediately and collect stderr. On the original recording, the build exited with code 101 after 102.69 seconds. The Rust trace shows a print failure in scan::replay_with_stages (Windows 232). The session report goes to stdout just after decode and before creating the pose table. This reproduces timing and missing files. The precise historical handle error is unknown.

The same closed-pipe test with E160 exited successfully after 105.52 seconds. The standard mesh (1,471,690 triangles) and pose CSV matched the earlier successful run by SHA-256. Raw data, projects and previous output layers were read only. No device access.

The new poses fed --finish-detail with automatic spacing and the same closed stdout condition. The 53.64 second result matched the successful detailed PLY byte for byte, with 8,396,835 triangles at 0.380 mm. As before, the verified segment used 4,415 of 5,278 tracked pairs. These timings are separate command runs, excluding GUI review. Removed temporary duplicate geometry and frame caches.

Formatting, warning-denying workspace Clippy, both release builds, 241 Rust tests and 49 Python tests passed. Fifteen opt-in Rust tests remained ignored. Synthetic regressions include closed, denied and unsupported diagnostic writes plus stage and panic text recovery. During diagnosis, Windows Defender quarantined an instrumented test executable and its copy. The detection became inactive. No exclusions were used. The before and after measurements above used the regular release builds.

## E161 / Continuation, deletion, marker matching and export

All runs offline, using disposable outputs. No scanner commands, illumination or user project changes.

- Rebuild the two D22.11 stationary clips as separate local takes and as one two-take markerless recovery recipe with the release --mesh command. The first pass contributed 160 poses, the second 159, from 320 mapping pairs. First alone gave 55,736 triangles, combined 112,180. The board was moved between takes, so compare ingestion and pose coverage only. Never treat this as a check of shape, registration accuracy or added resolution.
- Negative replays of three historical recipes (two markerless, one assisted) could not establish a lock on pass two. The combined mesh was withheld in all three. The three-take recipe stopped before pass three. A physical continuation with fresh overlapping views remains unverified.
- Replay the same archived marker clip twice under distinct names to exercise clock resets and duplicate timestamps. Assisted fusion accepted 480 and 479 poses from 960 mapping pairs, yielding 788,526 triangles. With an earlier fixed reference, 433 and 433 were accepted. The review GUI prepared pass three using Marker assist without arming. Actions exported the 11 measured centers with identical IDs and values. Using that exported coordinate table in a new fixed recipe yielded 402 and 402 poses and 783,398 triangles. These repeated frames test persistence and interchange, not independent observations.
- Synthetic tests cover 80 image rings, identity retention after growth to 360 markers, visible subsets of 5, 17 and 80 in a 520-point survey, rejection of a distant identical pattern, and a 600-row fixed survey, recipe and estimate export round trip above the former CSV limit. Temporary project tests check continuation settings, refusal after deletion, preservation of shared raw data, hidden standard and detail meshes, saved copies and restore.
- Release workspace built. Formatting, warning-denying workspace Clippy and 248 Rust tests passed. The 15 opt-in tests were not part of the default suite. Removed duplicated raw and mesh files from the disposable replay directories.

## E162 / Permanent scan deletion

Run `cargo test --locked -p depthlab-studio trash::` with no scanner. Eleven deletion and legacy tests passed. Disposable projects exercised complete scan removal down to the folder marker, interrupted detail cache cleanup, export and saved-copy preservation, shared continuations, batch counting, legacy restore, retirement notes, changed inputs, invalid paths and damaged recipes. On Windows, a recording held without delete sharing stopped execution before any mesh was removed. Retrying after releasing the handle succeeded. A differently capitalized reference retained its raw file.

For a read-only check set `DEPTHLAB_REVIEW_DELETED` to a project folder with legacy entries. Run `cargo test --locked -p depthlab-studio trash::purge::tests::inventory_only -- --ignored --nocapture`. A six-version project had a single shared take. The combined review matched a separate file count and byte sum for all 1,725 files excluding the project marker. No existing scan was modified.

Workspace formatting, Clippy with warnings denied, all 258 default tests and the optimized workspace build passed. Sixteen tests were opt-in, including the inventory check run separately. No hardware or destructive UI checks were run.

## E163 / Markerless tracking, recorded exposure changes and capture diagnostics

Follow [the offline reproduction instructions](e163.md). Tests used one interrupted private RapidFill take and synthetic fixtures. No scanner, EXStar process, calibration writes, light commands or live exposure adjustments were needed. The original remained 8,795,014,661 bytes. The diagnostic test read 2,195 stereo pairs, 78 color frames, 46,800 IMU samples and the expected missing footer. Mapping covers 2,115 pairs at 40 Hz. No missing stereo IDs or cadence gaps in that window. The last run used the RTX 5070 Ti.

| Mode | Accepted | First pair | Sustained losses | Longest gap | Final lock | Pose solve median / p95, ms |
| --- | ---: | ---: | ---: | ---: | --- | ---: |
| Pre-E163 default | 261 (12.34%) | 257 | 1 | 1,632 | No | 1.00 / 4.84 |
| Prior sparse option | 1,530 (72.34%) | 257 | 3 | 146 | Yes | 3.41 / 6.51 |
| Adaptive | 2,000 (94.56%) | 35 | 1 | 115 | Yes | 3.66 / 6.34 |

The former default spends much of its time lost. These pose timings exclude stereo, rendering and fusion. The shared read and stereo pipeline with three tracking paths and diagnostics ran in 68.16 seconds. Stereo preparation through cloud generation took 17.86 / 34.13 ms median / p95. These timings do not establish live throughput.

The first failed exposure transition at pair 518 (12.075 s) passed in both recovery policies. Normalization alone lost the return. Keeping native descriptors and adding normalized alternatives plus the sparse initial fit reached 1,796. Fitting the previous cloud into newly visible surfaces and using gyro-consistent fast turns reached 1,898. Additional corroboration for distant geometry reached 2,000, reproduced on three evaluations. The last evaluation kept all 1,530 sparse successes, with 12 recent-view or short-gap bridges, one reverse fit and one relocation. The 36 brightness detections are observations. No complete command history survived for the old take.

Pairs 1720 through 1834 were withheld. The first 80 had 2 to 2,413 points, below even tentative support. Normal depth became available at pair 1800. The return at 1835 followed another 35 pairs. Heading disagreement with the integrated gyro across the gap was 1.89 degrees. No consecutive-pose jumps exceeded the diagnostic bounds. Neither the gyro nor an adjacent depth check proves global correctness.

On the common 1,530 poses the sparse/adaptive median point-to-plane fit residuals were 0.746/0.771 mm and p95 was 0.938/0.937 mm. Across all accepted adjacent pairs, sampled projected absolute depth differences were 0.471/0.473 mm median and 2.555/2.580 mm p95. Occlusion and different coverage affect these values. The synthetic known-motion sweep measured 1,200/1,200 in both modes with point displacement median 0.031 mm, p95 0.054 mm, maximum 0.061 mm. The first adaptive bootstrap was slightly worse. Keeping conventional initialization when supported restored parity. This measures simulated motion error, not physical object dimensions.

The old return-to-ambient check fails on the recorded final right mean of 2.468 at baseline 1.114. A synthetic like-for-like tail passes. Split lit response from dark-tail diagnostics. Tested invalid exposure metadata, command restoration, stuck-bright frames, failed-session flush, diagnostic collisions, repeated visual patterns, unrelated depth, sparse runs, light changes and gyro availability. The workspace suite passed 269 tests with 18 opt-in tests excluded from the default command. The two long motion tests and the hardware-free private regression were run separately. Formatting, warning-denying Clippy and release builds passed. Hardware shutdown at a changed shutter still needs E163.11.

## E164 / Markerless return across the scan

[Algorithm, limitations and reproduction](e164.md). Offline only. A 40 Hz Rapid recording contained 3,822 stereo pairs, 138 color frames and 79,410 motion samples. Mapping covered pairs 35 through 3776 inclusive. Exposure stayed fixed and no stereo pairs dropped. DLPROJECT6 reproduced the exact history of 1,503 accepted pairs followed by 2,239 misses starting at pair 1538. Even the least populated mapping pair had 4,039 depth points. The previous measured step crossed the 10 mm prediction cutoff before loss. Keeping translation prediction through the 14 mm measured bound avoided the loss on this recording.

| Replay check | Adaptive | Map |
| --- | ---: | ---: |
| Accepted mapping pairs | 1,503 / 3,742 | 3,742 / 3,742 |
| First-frame returns to earlier recorded views without gyro | 1 / 9 | 9 / 9 |
| Recovery within 20 input frames after simulated gaps | 0 / 3 | 3 / 3 |

Both trackers processed the same first 1,503 mapping pairs. Clone their states and supply 40 missing frames with no gyro before independently presenting recorded views 35, 190, 353, 617, 844, 1008, 1154, 1275 and 1495. Eight returns used the new geometry search. The origin used a pre-existing path. Camera translation differed by up to 4.02 mm and orientation by up to 1.12 degrees from uninterrupted replay. These are reused frames. They do not represent a new physical approach or an independent accuracy measurement.

For a moving return, hide 8, 38 or 120 consecutive pairs starting at 1538 and preserve their measured gyro increments. The new geometry path recovered on the first available frame in all three trials. The next 20 frames in each trial all tracked. Translation and angle differences relative to uninterrupted replay were 2.65 mm and 0.40 degrees, 2.27 mm and 0.36 degrees, and 2.92 mm and 0.23 degrees. No uninterrupted step exceeded 14 mm or disagreed with gyro by over one degree. The last comparison measured median / p95 / p99 uninterrupted pose time of 4.30 / 8.83 / 12.22 ms. The nine individual cold return calls took 14 to 93 ms, including the first map lookup. First-frame recovery can therefore take longer than one camera interval.

An initial small archive with raw overlap retrieval returned some views several degrees away. Independently searching the five-level occupancy index, retaining 96 diverse views and applying the short gyro veto to every return path improved agreement. The separate standard mesh rebuild yielded 2,523,946 triangles against 1,085,722 previously. The rebuild ran during the 64-view iteration. All 3,742 uninterrupted poses and residuals matched the final 96-view replay exactly. Neither uninterrupted run exercised the new global fallback. The extra surface remains rough and incomplete in places.

The E163 exposure regression retained 2,000 of 2,115 with the same 115-pair gap and no consecutive jumps. The synthetic motion test measured all 1,200 poses in each of the three tested modes. Median / p95 / max test-point displacement was 0.031 / 0.054 / 0.061 mm. Synthetic tests cover recovery without image or motion clues, bad held-out rays, conflicting locations, featureless planes, stale gyro and archive eviction. The workspace suite passed 274 tests with 21 opt-in tests skipped by default. Ran the explicit sweeps, both recorded regressions and the separate rebuild. No camera, scanner illumination or vendor application was operated.

## E165 / Isolated pair loss in continuous scanning

A failed 12,742,061,729-byte USB recording contained two single-exposure jumps. Stereo IDs went from 18627 to 18629 near 62.1 seconds, then from 19321 to 19323 near 79.4 seconds. Both intervals were 500 device ticks (50 ms). The first was followed by 692 clean transitions. Both eyes' headers agree at the second gap, though the final right payload is truncated. No drop was recorded in the Studio pose queue. The disk worker returned success. These logs locate the missing camera IDs before the Studio processing queue. They cannot distinguish scanner production from transfer loss.

- Replayed the original 56,106 checked blocks through the old one-gap policy and the continuous decoder. The first reproduced the exact second-gap failure on the left. Continuous consumed the available transfers without that error. There were 3,176 complete pairs, 117 color frames and one extra left frame.
- A generated continuous session exercised two gaps, device counter and tick wrap, an exposure change, 3,480 motion samples, 18 cooling samples, an explicit pause and a measured synthetic return to dark. Live validation and both readers passed. Each reader reported 172 stereo pairs, seven texture images, two missing frames per eye, zero motion gaps, zero uncovered images and end ordinal 128. Separate tests cover minimum spacing, bursts, timing, one-eye mismatch and the timed policy.
- The fixture-specific offline mesh test matched all complete pairs by ID and tick to the live trace. It used the 3,094 accepted poses and the standard 1 mm volume and 550 mm far limit. The separate unverified PLY has 1,009,799 vertices and 1,850,483 triangles. A second read confirmed finite positions, valid indices and no zero-area faces. The preview still contains holes and rough edges. The original partial has no stop marker, full dark tail or completion footer. No synthetic data was added to that recording.

Use a new output folder and the original private prefix with its adjacent pose CSV. The first test command also runs a temporary generated recording of about 690 MB.

~~~powershell
$env:DEPTHLAB_GAP_PREFIX = (Resolve-Path -LiteralPath $partial).Path
$env:DEPTHLAB_GAP_DIR = Join-Path (Resolve-Path local) "prefix-$([guid]::NewGuid())"
cargo test --release --locked -p depthlab-usb gap_fixture -- --ignored --nocapture --test-threads=1
cargo test --release --locked -p depthlab-studio interrupted_pair_mesh -- --ignored --nocapture
~~~

Workspace formatting, Clippy, 277 default tests, locked workspace release build and synthetic import audit passed. Of 24 opt-in tests, the three E165 tests above ran explicitly. The normal Studio executable was rebuilt after the user closed it. No scanner or vendor application was operated.

## E166 / Interrupted recordings, reconnect boundaries and stereo fallback

See [observations, scope and limits](e166.md). Run the default workspace checks and synthetic import audit. Use private paths locally for the opt-in tests. The recovery job writes a new recipe and mesh in its input project. Use a disposable project containing unclaimed recordings and keep the originals. The following variable names accept semicolon-separated Windows paths except DEPTHLAB_GAP_PREFIX, which takes the one E165 file.

~~~powershell
cargo test --release --locked -p depthlab-usb gap_fixture -- --ignored --nocapture --test-threads=1
cargo test --release --locked -p depthlab-usb inspect_interruption -- --ignored --nocapture
cargo test --release --locked -p depthlab-studio recover_interrupted_project -- --ignored --nocapture
cargo test --release --locked -p depthlab-studio continue_across_two_interruptions -- --ignored --nocapture
cargo test --release --locked -p depthlab-studio check_saved_surfaces -- --ignored --nocapture
.\target\release\depthlab-studio.exe --finish-detail $take $poses $freshDirectory auto
~~~

The first and fourth commands use DEPTHLAB_GAP_PREFIX. Set DEPTHLAB_INTERRUPTED, DEPTHLAB_RECOVERY_INPUT and DEPTHLAB_SURFACES for the second, third and fifth respectively. The surface check expects a local project and available input recordings. The synthetic wire test covers truncation inside the right eye, missing footer, pause and dark tail, changed bounds, checksum corruption and a valid but discontinuous stream. The first shorter combined replay fixture contained just 22 accepted poses in its first segment, below the initial 25-pose check. The longer test now requires at least 50 in each and compares repeated camera translations. The workspace passed 281 ordinary tests. Six opt-in checks ran. The native-only finish used an isolated process with Python absent from PATH. No hardware commands were sent.


## E167 / Interrupted PCB replay

Four standard builds were byte-identical. On 258 sampled views the return pass median discrepancy on 3,855 common board cells fell from 2.07 to 0.26 mm. Fold density in the inspected region fell from 28.58 to 13.84 per thousand two-face edges. The released reader reopened 6,227,472 triangles. The original standard layer remained unchanged. Multiple surface hits still exceed the standard result. [Methods, variants and reproduction](e167.md). Synthetic coverage includes rigid offsets, already aligned and disconnected views, cancellation, regression vetoes, missing depths and occlusion. No hardware was operated.


## E168 / Failure injection and replay

Run cargo test --locked -p depthlab-studio detail::attempts. All five tests passed. An invalid header and a truncated second volume failed independently, then a six-view synthetic plane passed extraction with the expected height. The private E167 recording produced the same mesh bytes after E168 in a second fresh directory. The original standard mesh checksum stayed unchanged. See [limits](e167.md#e168--automatic-retries).


## E169 / Resumed builds, return accuracy and synthetic relief

The fresh Studio build and resume harness produced byte-identical standard and detail meshes, poses and confidence. The coarse-grid test exposed missing support at lattice-aligned planes. The repaired 0.48 mm path retained 15,760 of 18,496 PCB rays with 12.94 folds per thousand edges. Actual median return disagreement was 0.251 mm across eligible cells. The 0.020 mm synthetic step error excludes camera and tracking error. 299 enabled Rust tests and 70 Python tests passed. Verified the Confidence overlay in the release viewer. [Setup, controls, rejected alternatives and limitations](e169.md).

## E170 / Live detail and preparation during capture

Replayed 560 recorded pairs at 40 Hz with gyro, exposure history and markerless tracking. Compared frame latency, geometry, cache hits and coverage. Verified identical standard mesh geometry after reusing integration with fixed poses. A two-layer OpenGL readback verified occlusion. Synthetic stepped surfaces isolate the reconstruction from sensor errors. See [E170](e170.md) for results and physical verification still needed.

## E171 / Markerless alignment warning

Two 40 Hz replays accepted 3,781 poses without a reported loss. The new independent check confirmed 22.4 mm at 4.125 s and 142.7 mm at 75.8 s. A separate two-section diagnostic reduced median mismatch from 140.19 to 2.80 mm on 220 held-out IR matches. Residual error rules out an automatic rigid repair. See [E171](e171.md).

## E172 / Guarded markerless tracking

An 85.375 s recovered take yielded 3,164 admitted poses, 97 fewer than the original. All 174 scored RootSIFT view pairs remained available. Disagreements above 5 mm fell from 66 to one. Two synthetic gaps rejoined after 100 and 675 ms of returned data. A 40 Hz isolated replay had zero queue drops and matched the rebuilt trajectory. A concurrent test run dropped six preview pairs. No scanner operation or external ground truth. See [E172](e172.md).

## E173 / Native surface matching

Two release replays of the same 4,687-pair recording with Python off PATH produced byte-identical 0.48 mm meshes, support and pitch in 48.717 and 47.512 seconds. The final solution met IR coverage exactly. The synthetic image test and real calibration fixture test passed. Raw IR outliers persist. For commands, thresholds and limitations see the replay notes. See [E173](e173.md).

## E174 / Fixed-pitch reconstruction

Tiled 0.48 mm control matched the previous mesh and support exactly. At 0.20 mm, restoring the 0.48 mm depth scale raised projected PCB crop coverage from 68.49% to 87.50%. Both dense variants had greater roughness than the original. See the replay commands and validation results. See [E174](e174.md).

## E175 / RAM-first recording and fine meshes

A full 18.80 GB RAM round trip used about 10.18 GB for payload. Forced spill, interrupted capture and direct recording replay passed offline. The real High reconstruction produced 59,785,995 triangles. Adaptive reduced projected PCB overlap from 7.23% to 5.42% with less coverage. A saved EXStar comparison still shows a flatter rim. No new hardware trial. See [E175](e175.md).

## E176 / Room depth and hallway flash

Stationary center medians were 2.782 and 3.082 m after the reported 12 inch move. The hallway yielded 43,554 repeating points, including 1269 beyond 6 m. Only 30 of those had additional difference-image support. Synthetic motion passed. Moving capture remains unverified. See [E176](e176.md).

## E177 / Color hallway replay

The all-ray field held 426,641 points. A second checked row set increased the count from 51,867 to 104,459. 376,683 candidates projected to the color camera. Repeated exports matched, and the original checked fields survived unchanged. No new device activity. See [E177](e177.md).

## E177 follow-up / IR on and off, same stationary view

Replayed three recorded E176 flashes. In the hallway 84,035 lit and 44,194 ambient rays survived the shared disparity and 50 mm spread tests. Direct pattern agreement supported 40,019 lit points. No new device use. See [IR comparison](e177-ir.md).

## E178 / Room registration and camera review

The operator ran Test / Scan 03. The recording was complete. From a baseline of 1/1703 accepted mapping frames, provisional startup retained 822. Two-view depth and continuous gyro corroboration after a flat interval restored another 755. Final preview and offline mapping agreed on 1577 pose IDs and translations. The recovered surface contains 151026 faces and 81713/83579 camera-colored vertices. No ground truth for motion, dimensions or closure. Verified Studio controls and RGB shading, 349 default tests, release builds, clippy, GPU room sweep, room preview and rebuild plus real object standard and detail color replays. See [E178](e178.md).

## E179 / Room finish and measured sections

Scan 03 retained 1577/1703 mapping frames. Six revisit links, 3386 unused patch comparisons, mean 2.648 to 1.956 mm. On 67 non-key frames the capped depth difference fell from 17.054 to 15.027 mm. Synthetic endpoint error fell from 24.062 to 0.987 mm. A flat control admitted no links. Verified 357 default tests, release builds, clippy, stored Room reconstruction, independent odd-row audit, hallway burst, floor plan and portable RGB geometry. A real measured loop remains open. See [E179](e179.md).

## E180 / 20 m Room trial

Native synthetic 20 m wall medians were 20.035 and 20.054 m. Hallway replay produced 569 repeated distant cells and 202 points beyond 6 m in the best stop. Moving Room 03 retained 1577/1703 mapping poses and identical pose, RGB and mesh outputs. No physical 20 m test yet. See [E180](e180.md).

## E181 / Room light response

On the interrupted 75-pair Room scan the previous detector failed throughout. The updated detector passed at pair 55. Both detectors passed the complete 1,783-pair control at pair 56. Identical noise in both eyes initially fooled the candidate. Adding a local variation floor rejected that case and retained both replay results. No live trial. See [evidence and reproduction](e181.md).

## E182 / Weak Room startup response

The second Room attempt had no missing pairs. IR rose by about 51 and 46 percent. The adjusted detector accepted all 39 lit pairs and passed at pair 55. The full control recording passed at 56. Both independent IR windows passed seven out of seven lit pairs and rejected a simulated start in the dark tail. Offline only. See [E182](e182.md).

## E183 / Moving Room views

At 40 Hz the interrupted recording had 911 complete stereo pairs, 34 RGB frames and no missing pairs. The two final RGB frames failed the global test but retained over 98 percent of matched patch brightness. The longest interval between confirmations fell below 0.78 s. Replay increased accepted poses from 638 to 874 of 876. Capped depth discrepancy fell from 15.032 to 14.442 mm on shared rays. The complete control retained 1,577 poses with a change from 15.008 to 14.127 mm. No live capture. See [E183](e183.md).

## E184 / Room tracking through a turn

Two interrupted chair and wall passes reproduced brightness timeouts. Simulated fallback succeeded on each. Paced preview changed from 116 and 127 to 573 and 406 tracked frames. Independent depth consistency on common rays declined slightly. The combined build registered 851 frames, including 278 from the continuation. No hardware commands. See [E184](e184.md).

## E185 / Room illumination and gravity

Replayed the 4,479-pair Room prefix, reproduced the earlier light cutoff, verified the warning policy and compared two chair revisits with within-visit controls. Gravity locked within 0.60 degrees of the saved result. Auto brightness changed median displayed vertex luma from 49 to 118. No physical capture or source project changes. See [E185](e185.md).

## E186 / Studio wireless scanning

With USB attached, the supervised 4 s physical trigger over Wi-Fi captured 127 pairs and 127 RGB frames at 20 Hz. No missing IDs. Both off commands acknowledged. Room rebuilt 77/80 mapping poses, 3,906 triangles, 2,807 colored vertices. A later start discarded useful pairs. Tested private endpoint selection on the same network. Real router coverage remains open. See [E186](e186.md).

## E187 / Wi-Fi camera profiles

At 25 Hz cropped, 79/79 ambient and 147/147 stereo/color in a four-second supervised Room trial including baseline and tail. Zero missing IDs. Mapping accepted 99/100 with 18,682 triangles on rebuild. Measured 30 Hz cropped with color off only, and about 20 Hz on 40 Hz requests. Physical moving test skipped by owner. See [E187](e187.md).

## E188 / Untethered Room walk

Direct Wi-Fi logged 3,555 consecutive pairs and RGB frames. The 140.32 s mapping interval exposed sparse turns and a 40 Hz assumption in the tracking guard. Correcting the clock alone was insufficient. The final 25 Hz paced replay cut withheld positions from 337 to 162 and increased completed preview updates from 534 to 1,479. Private separate rebuild verified the same acceptance mask. See [E188](e188.md) for exclusions and mixed alignment results.

## E189 / Room tracking and point preview

The 623.35 s full-view walk improved from 10,060 to 11,968 placed frames. The earlier paced crop replay placed 3,461 of 3,508. Both stationary recordings passed mesh build and color review. [E189](e189.md) records a rejected three-minute loss, the revised range check and the remaining gaps. No new hardware session.


## E190 / Room alignment

Replayed the verified Wi-Fi recovery prefix and rebuilt the same 15 mm Room project separately. Long-return median disagreement fell from 278 to 80 mm across 50 image pairs. A late desk return remains visibly displaced. Workspace tests passed with 402 active and 72 ignored. The accelerated replay and isolated rebuild ran separately. No scanner commands. See [E190](e190.md).


## E191 / Room tracking and measured surfaces

The accelerated 25 Hz Room 02 replay placed 4,419 of 4,662 mapping frames. Rebuilt with 2,367 verified training links and 592 check links. On 190 shared long returns, landmark disagreement fell from 307 to 18 mm median. The depth audit improved from 25.399 to 19.652 mm capped mean over 8,431,498 common rays. The worst RGB pair worsened to 438 mm. Recovered 276,271 repeated cells. Reviewed paired old and new survey inputs. The legacy 20 Hz replay placed 4,672 frames. Format, Clippy, workspace tests (408 passed, 74 ignored), both release builds and import script passed. [Tests, experiments and caveats](e191.md).

## E192 / Room coverage investigation

Replayed 2,989 Wi-Fi pairs. On 230 returns median landmark disagreement went from 30.47 to 22.67 mm after correction. A uniform padded input produced about 3,200 phantom stereo matches. Four offline fusions with the saved poses tested border masking, complementary rows and voxel pitch. No production changes or hardware tests. [Evidence](e192.md).

## E193 to E195 / Room replay

Rebuilt the saved cropped Room walk separately. On the same 230 landmark pairs, final p90 disagreement fell from 87.37 to 42.30 mm. Seventeen pairs above 100 mm fell to zero. Repeated distant cells increased from zero to 2,553. Near-only coverage and the number of placed frames dropped. See [protocol and limitations](e195.md). No hardware operation.

## E196 / Direct Wi-Fi blue laser and stationary IR

[Bench record and offline reproduction](e196.md). Two dark runs returned 51 empty groups. One supervised pulse with vendor applications absent produced five populated stereo groups and corresponding mono signal. Shutdown acknowledged at 256 ms, idle independently checked. Fitted centre depth 2.995 m, 6,707 repeated points. The first plane predicted later matched points with p90 residual 20.91 mm within a 2.5 px gate. Seven-frame IR averages improved patch consistency at both positions. No tape reference or handheld laser test.

## E197 and E198 / Full Room replay and fixed laser reference

[Reproduction and limitations](e197-198.md). Rust recovered 6,707 connected repeated samples from the saved burst. Both dark captures were empty. Two externally stationary IR groups gave 38 and 32 supported wall samples. Rebuilt Room Scan 02 in separate private folders. The long 274-frame loss disappeared. Common revisit median went from 76.64 to 23.26 mm. Repeated near cells went from 159,539 to 211,701. The same poses with fewer rows and time samples yielded 144,179 cells. No verified floor or ceiling. No hardware operations. Workspace validation passed 434 tests, 77 skipped. The legacy audit still rejects the nine-frame IR project described in E196.
