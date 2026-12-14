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
