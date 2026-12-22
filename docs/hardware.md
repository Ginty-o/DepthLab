# EINSTAR 2 host interface

[E150](continuous.md) adds a supervised continuous USB recording option in Studio. Timed 30 s dual-light operation has hardware evidence. The longer path has offline evidence only. Preserve explicit attendance, thermal and brightness monitoring and independent lights-off and idle checks.

Hardware characterization precedes reconstruction. Maintain this inventory for each firmware and transport. A vendor label establishes intent, a reply establishes communication and a controlled observation establishes behavior. Track these separately. This is a working inventory, not a complete SDK.

See [CLI validation procedures](hardware-trials.md) and [E19 onward](experiments.md) for live evidence and remaining limits.

## Reproduce on Windows

One scanner, EXStar and helpers closed. Use the release binary from the repository root. These diagnostics do not enable cameras or lighting. Polls can affect session state and consume button events. Use one command at a time. Allow at least seven seconds after polling, then verify idle with --status. A hot unplug invalidates every prior sample. Reopen explicitly after re-enumeration.

~~~powershell
$d = '.\target\release\depthlab.exe'
& $d usb
& $d usb --status
& $d usb --health
& $d usb --monitor
& $d usb --modes
& $d usb --camera-limits
& $d usb --ranges
& $d usb --keys
& $d usb --watch-keys
~~~

Monitor prints 12 CSV samples roughly one second apart. Each row brackets the health request with connection reads. Times are host elapsed milliseconds. Watch-keys polls with a 50 ms delay for 60 seconds and prints changes. It can miss repeated identical values without an intervening idle sample. The older --check-button passively counts unsolicited reports only. See [active ambient capture](acquisition.md#e14--ambient-usb-burst) for a separate, state-changing operation.

## Coverage and acceptance

| Function | Evidence | Remaining checks before completion |
| --- | --- | --- |
| USB lifecycle | SuperSpeed cold start E15, manual disconnect and reopen E17. E05 high speed claim | Repeated cold and warm sessions, USB 2 fallback, busy device, interruption during read, timeout and suspended host. No automatic camera restart |
| Session and lights | E22 measured timeout after five queries and two indication cycles | Separate heartbeat, online state, connection LED, distance display and battery indicator behavior. Compare idle and preview. Determine which indications are host-controlled |
| Physical controls | E17 three keys, tap and double tap, plus hold | Repeat long press for minus, distinguish release, simultaneous presses, idle vs active, hardware power behavior. Do not bind UI actions inside driver |
| Battery and power | Read E16–18. EXStar comparison E19 and E24 matched level and support temperature | Compare with EXStar percentage at adjacent times and LED bands. Check external power, normal charging, unplug and full charge. Validate units, current sign, absent readings and fault codes without inducing faults |
| Temperatures and diagnostics | Five temperature slots, init bits, fan, gauge and MIPI codes. E32–34 fan reads 0x50 and 0x51, actual rate unresolved | Compare normal warmup traces with UI or independent references. Identify stale and unavailable values. No deliberate overheating, fan blockage or protection changes |
| Cameras | Mode, dimensions and limits read. Fixed ambient exposures and period acknowledged. Fresh texture E15. [Ambient control trials](camera.md) E32–34 | Independently measure exposure, gain, white balance, auto behavior, synchronization, frame ID gaps, missing rows, clock rollover and restoration |
| Laser lines | [Vendor scan modes](https://docs.shining3d.com/exstar-hub/1.2.0/einstar2/en-us/pc-scan-mode/) describe 17 parallel lines. E20/E25 measured vendor start, frame types and stop | Document vendor UI states, requests, timing, transitions, matching images and stop behavior before any separate active test. Individual line selection is unknown |
| Infrared and strobes | E09 logs distinguish infrared mode, speckle switch, luminance, strobe selectors and auto exposure. E24 demonstrated two independent texture and IR changes | Establish which lamps the selectors address, permitted combinations, status feedback, synchronization and shutdown. Check repeatability after vendor laser mode |
| Motion | E21 samples on 0x84, six signed channels, mobile and stationary windows | Verify clock units, physical orientation, scale, bias and packet loss under camera load |
| Transport and identity | Bulk image input 0x83, camera pipe control 0x02, HID interface 3. 0x84 IMU. E09 little NCM traffic, E19 repeated saved Wi-Fi association | Identify 0x03, NCM role, version compatibility, Wi-Fi session and home network support. Do not infer radio connectivity from health bytes |
| Maintenance and faults | Stock firmware retained. Plugin contains update and calibration functions | Record version and read-only capabilities, recovery boundaries, factory data provenance and fault handling. Keep firmware, calibration and protection writes outside routine diagnostics |

For every control record direction, preconditions, default, units, valid values, side effects, readback, timing, disconnect, recovery and reproducible evidence. Explicitly record unsupported functions. Review open questions with the owner before starting reconstruction. Preserve the [manufacturer's device guidance](https://docs.shining3d.com/exstar-hub/1.2.0/einstar2/en-us/device/) for all physical tests. Never infer optical output from a successful write alone.

## USB request map

Fixed reads use report ID 0x30, family 03 03, operation, length, optional selector and wrapping sum. Response data begins after the result byte. Validate the sum and length before decoding. Hex operation numbers below. The typed client rejects undocumented shapes.

| Op | Reply data | Evidence |
| --- | --- | --- |
| 04 | 25 bytes below | TX2Plugin 2.4.1 health field assignments and E16 |
| 05 | State then channel | E12, E31. State 0 can coexist with channel 1 after Wi-Fi. See [USB selection and verification](initialization.md) |
| 07 | Scan, plus, minus | E17 |
| 14 / 33 | One byte camera mode / IMU switch respectively | E09 logs and E17 |
| 16 | Selector then two big-endian max/min pairs, USB and Wi-Fi | Both 100..100. E14 used 50000 in a different write. Relationship unresolved. Never use these as trigger bounds |
| 17 / 18 | Selector then big-endian maximum and minimum, exposure / gain | 08 exposure 100–8300, gain 0–2380. 10 exposure 1000–3008, gain 0–4761. Raw units |
| 19 | Selector then width and height, big-endian | 08 = 1536 × 1264, 10 = 1920 × 1200. Control selectors differ from image header IDs |
| 81 | Selector 10 then raw R/G/B bytes in reply | E49�50. Read during active texture capture. Idle status 252 observed. Distinct from saved floating-point gains |

Button data codes observed were 0 idle, 1 tap, 2 double tap and 3 sustained plus hold. Preserve other codes. A one-sample pulse does not measure finger contact time. The vendor application assigns different functions by context.

## Health data offsets

Offsets are zero-based after removing the five reply bytes preceding the data, excluding any report ID. Names follow the installed plugin. All units and enums remain provisional.

| Offset | Format | Field and caveat |
| --- | --- | --- |
| 0 | bits | Camera init, DDR init, sync trigger in bits 0, 1 and 2. Preserve remaining bits |
| 1–4 / 5–8 | little-endian 32 | Battery current interpreted signed, voltage unsigned. Magnitudes consistent with mA/mV, unverified |
| 9–13 | signed bytes | CPU, girder, mono 0, mono 1, color. Color zero may mean unavailable |
| 14–16 | bytes | Connection, battery status, Type-C polarity. Separate from operation 05 |
| 17–19 | bytes | Power size (EXStar battery percentage match in E19), charge status, USB type. USB type 0 during SuperSpeed. Use actual Windows link speed |
| 20–21 | bytes | Wi-Fi channel and quality. 255/255 transiently after reconnect. Code 2 correlated with channel 44 and 3 with 48. Do not assume a universal mapping |
| 22–24 | bytes | Fan blocked, MIPI error, battery gauge status. Zero observed, fault meanings unverified |

[Device manual](https://docs.shining3d.com/exstar-hub/1.2.0/einstar2/en-us/device/) gives green above 50%, yellow above 10% through 50%, red at 10% or below, breathing during charging. Flashing red has distinct warning meanings. Do not use a raw byte as a safety decision. Queue and frame ID counters in the plugin also reference host memory, so do not assign them extra offsets in this packet.

## Later SDK evidence

See [E52–60](sdk-verification.md) for stock fan response, calibration identity, texture gain, AE and speaker. Wired PlayAudio mode 2 selected ca.pcm and mode 1 selected fail.pcm. Both accepted twice. Acoustic mapping is owner-supported. Unknown mode 3, volume and other triggers remain open. See [test inventory](sdk-test-plan.md).

## E92-93 - [Stationary and live depth](live-depth.md)

Studio live preview reused reference mono exposure, fixed IR trial, firmware fan and cooling guards on SuperSpeed. Stop verified under ambient. No new device commands. No sustained IR test.

## E94-95 - [IR Rapid](rapid.md)

The E44 period and existing IR path now work together for four supervised seconds, with automatic cooling, shutdown checks and period restoration. No device rate above 40 Hz established.


## E96-97 - [Tracked mesh](tracked-mesh.md)

USB Rapid acquired IMU and cameras together at 40 stereo Hz. IR off acknowledged at 4007 ms. Target fan 102, raw feedback 255, peak CPU 37 C, USB idle.


## E98-E100

E99 confirmed IR on both mono cameras and acknowledged shutdown at 4006 ms. Combined white and IR commands have only been tested in software. See [volume projects](volume.md).


## E101

No E101 scanner operation. Dual illumination, latency, optical shutdown and physical pause remain pending. Preserve stock cooling and confirm shutdown before extending duration. See [scan sessions](volume.md).


## E102

Dual commands and camera response were demonstrated for 4, 12 and 30 seconds. Visible white flashes were intermittent. No reported blockage. Fan speed unavailable. No physical pause attempted. See [E102](volume.md).

## E103 � Supervised USB can take

EXStar closed for the trial. IR and white off acknowledged, operator confirmed lights went out. CPU 37 to 38 C, cooling target 102, actual 255 unresolved, 57 reports. No new optical settings. Texture intervals about 675 to 700 ms. Brightness during active mono averaged 23.52 and 20.51 vs 1.75 and 1.60 at baseline. No evidence for continuous visible emission. No additional physical tests after capture.

## E105 - Supervised unwrapped can Test A

USB SuperSpeed, no EXStar process found. Operator confirmed readiness, clear vents and usual fan. First preparation stopped at the other-instance check. Closed prior idle Studio and prepared the current build normally. One Scan-triggered 12 s RapidFill recording. Prepared in 1979 ms. From trigger, first pair 1375 ms, lights 2222 ms and pose 2317 ms. Lights-off ACK at 12016 ms, quiet USB idle. CPU 36 to 38 C, fan target 102, speed field 255 unknown. 57 cooling records. Left and right means 1.715 and 1.605 before, 19.421 and 17.595 during and 1.650 and 1.549 after. See [experiment](experiments.md).

## E106 - Static grids

Four supervised ambient USB record-sensors usb 3 --monitor-fan runs on SuperSpeed, with vendor guard. Sticker sheet, factory portrait, factory landscape and shifted landscape. Each verified 59 stereo pairs, 59 texture, 15 cooling reports and no sequence or timing gaps. Peak CPU at most 38 C, fan target 102, actual field 255 unknown. Channel 0 idle and both inputs quiet for one second after each run. No built-in illumination or calibration writes.

## E145 - [D33 physical](d33-physical.md)

Three fixed camera exposures and two four-second 40 Hz IR-only trials, first still and then moving. Vendor guard passed. All five returned to ambient with off ACK and quiet USB. Peak CPU 41 °C. No reported fan blockage, actual_raw 255 unresolved. Both eyes show a brightness step at a reproducible lag, separate texture interval changes. No direct exposure readback or emitter level changes.

## E176 / IR at room distances

Three supervised plane pulses with camera requests 2000, 4000 and 4000. Stock protections, off acknowledgements and idle quiet USB on all three. The first and hallway brightness checks were inconclusive. See [E176](e176.md).

## E186 / Studio wireless scanning

Home connection cue ca.pcm and green indicator heartbeat acknowledged over USB and TCP. Prior physical observations apply. Ambient, short IR, then supervised combined IR/white Room capture with motion passed on the direct scanner AP with USB physically connected. Returned to idle wired channel and disconnected the AP. See [E186](e186.md).

## E187 / Wi-Fi camera profiles

On 1.71 over direct Wi-Fi, mode 1 delivered a centered 1280 x 1024 crop in each stereo eye. A 40,000 microsecond period before start delivered 25 Hz. With both cameras on, selector 16 period 100,000 slowed both streams to 10 Hz. There is no confirmed independent cap. Supervised lit trial acknowledged both off commands, verified the dark tail and restored timing. End state idle USB. See [E187](e187.md).

## E188 / Room at 25 fps

A supervised untethered Room walk on direct Wi-Fi ran with IR and white fill. Studio acknowledged shutdown and published a complete recording. Both streams delivered 3,555 consecutive images at 25 Hz (one stereo image holds both eyes). Live preview used 1,422 RGB frames. The PC sampled 79 to 92 percent Wi-Fi signal during the walk. See [the room walk](e188.md).
