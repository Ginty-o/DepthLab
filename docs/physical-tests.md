# Owner-assisted tests • December 14, 2026

Start from the repository root with EXStar closed, the current release build, idle SuperSpeed USB and a fresh scenario label. These PowerShell scripts use visible console prompts. Keep power controls separate. Private logs stay under local. No PC microphone or system volume changes.

## E61 • H01 sound playback

Test-CueSlots.ps1 shuffles two calibration, two failure and two silent slots. Each slot checks idle status. The operator receives only the number. An ACK confirms the wired request. Score the independent report before revealing the ordering.

| Slot | Requested | Owner heard |
|---|---|---|
| 1 | Silent control | Silent |
| 2 | fail.pcm | Boop |
| 3 | ca.pcm | ca |
| 4 | Silent control | Silent |
| 5 | ca.pcm | ca |
| 6 | fail.pcm | Boop |

Six of six matched. Four stock cue ACKs. The owner saw no LED change. This verifies the association of the two commands with distinct sounds on this unit. Mode 3, precise acoustics, vibration, volume, mute and triggers remain separate.

## E62 • H02 keys

Test-KeySlots.ps1 runs two 60-second idle polling sessions with separate logs of prompts and responses. Raw order is Scan, Plus, Minus. Value 1 reports a tap, 2 double tap and 3 hold. The time of a prompt is not physical contact time. No inference of precise actuation threshold from human response latency.

Test-LiveKeySlots.ps1 uses the keys60 monitored ambient stream. It shares the camera HID owner, keeps firmware cooling active and samples the keys at nominal 50 then 100 ms intervals. It does not assign scanner functions to gestures. Read max gaps and counts alongside the capture summary. No light activation.

Idle run e62a had 1,154 samples per minute in both rounds. All 9 individual tap/double/hold prompts produced the expected field and returned to zero. Each two-button tap returned two 1s in the same poll. Five-second single hold prompts gave sustained 3 then zero, first zero at +372, +216 and +320 ms relative to the Minus, Plus and Scan release prompts respectively. The owner reported no LED or sound change. Two-second pair prompts produced Plus hold then Minus tap, Scan hold then Minus tap, Plus hold then Scan tap. Do not use these fields as independent raw switch levels.

Retest e62b used -PairRetest and 1,154 polls. Owner reported the first pair was incorrect. Exclude it. For the five remaining holds each pair matched the two intended fields, one as a sustained 3 and the other as a later 1. When Scan and Plus were repeated the winning hold field reversed. From the first all-zero report to the second tap took 419, 419, 469, 468 and 364 ms respectively. Preserve both events with original timestamps. Do not silently discard legitimate sequential taps or promise simultaneous physical switch states.

## E63 • H03 indicators

The owner saw waiting blue and battery yellow before the two cycles. Adjacent raw health reported 45 percent, power status 1, charge status 0 and CPU 37. Test-IndicatorSlots.ps1 runs two 8-second repetitions of the verified indication and waits 8 seconds between. Each cycle reported state 1 immediately after the requests and 0 after the quiet period. No imaging or sound request.
Owner observed green, flashing blue, green, flashing blue at the upper connection light. Battery stayed yellow. The tested status indication and timeout are independently confirmed twice. Other battery thresholds remain open.

## E64 • H02 during ambient streaming

Owner completed both rounds. 600 samples at nominal 50 ms and 300 at nominal 100 ms with maximum observed gaps of 55 and 100 ms. Both rounds returned Scan tap, Plus double and Minus hold with release. Only 2 of 6 requested paired taps were exact combined tap responses. Three were one hold then the other tap, one Plus/Minus prompt returned Scan hold alone. No independent contact timing. Leave paired-tap reliability open. Final keys zero. 1,199 pairs and 1,198 texture frames in 60 s. Quiet shutdown. 243 cooling samples at targets 102 (220), 127 (15), 153 (8), CPU 37–41. Owner heard occasional fan increase. Speed feedback remains ambiguous.

## E65 • H04 supervised USB removal

Test-LiveRemoval.ps1 requires an owner ready at the USB cable and power switch. Removing the cable interrupts cooling telemetry and prevents host STOP. Power off immediately following removal. Keep all illumination off. No automatic restart.

e65a reached 81 stereo pairs and 81 texture frames at last progress. Last cooling sample 4.85 seconds, target 102, CPU 38, no blockage or MIPI error. Prompt to exit 1.967 seconds including physical reaction. Acquisition reported Stall, STOP unconfirmed, pipe close failed, Windows error 433 and interface absent. A separate descriptor check verified absence. Owner reported no sound or LED change on cable removal. Failed command exit is expected in this scenario. Do not classify a stall alone as removal.

Owner observed automatic startup when connecting USB with the unit off. First link High speed, 512-byte bulk packets, usb_type 1. Health and quiet listen succeeded. Assert-DepthLabLink rejected imaging. With power retained, observed High → absent for approximately 12.61 s → SuperSpeed, 1024-byte packets, usb_type 0. Same port. e65b monitored load3 twice yielded 60/59 and 59/59 pairs/texture with initial interval 500, idle and quiet both times. Recovery involved restart. No claim of powered recovery from an interrupted stream. Current raw readings changed from near zero before power cycle to 253–268 near idle and up to 552 during load. Recheck charge state before interpreting these values.

## E66 • H05 Windows sleep return

Test-SleepReturn.ps1 ran status-only fresh-handle queries while the owner used Windows Sleep. Kernel-Power events 42 and 107 and a host sampling gap of 18.770 s verified the transition. The gap includes scheduling and resume time. SuperSpeed persisted. Reopen returned idle, listen found no bytes, health returned usb_type 0. e66b load3 passed 59 stereo pairs and 59 texture frames, first texture interval 500 and quiet shutdown. This covers idle sleep with new handles, not suspending an active capture or an old open handle.

## E67 • H06 external light response

Test-RoomLight.ps1 with chart stationary, owner moved overhead light from chart to away and back. No internal emitters. First session 1,599 stereo pairs and 1,598 texture frames. Fixed exposure 2000 gain 200 in blocks 1 and 4, device automatic in blocks 2 and 3. Exclude block 3 because owner missed one cycle and only this block lacked a visible step. Order is fixed ABBA. Repeat option runs one automatic trial with longer prompts. scripts/measure-light.py uses medians over the final two seconds of each plateau.

| Trial | At | Away | Back | Return change |
|---|---:|---:|---:|---:|
| Manual 1 | 46.680 | 21.502 | 46.294 | −0.83% |
| Automatic 1 | 111.848 | 55.408 | 107.708 | −3.70% |
| Manual 2 | 43.838 | 12.924 | 45.887 | +4.67% |
| Automatic repeat | 99.114 | 68.851 | 107.134 | +8.09% |

All four return differences below 10%. Both automatic trials still darkened markedly. No conclusion about exposure limits or continuous compensation from hand-positioned lighting. Repeat 599 pairs and 599 texture. Idle and quiet after each. Device AE was explicitly disabled and reference settings requested at close. Hub parity, clipping, color and flicker require independent control.

## E68 • H07 moving chart

e68a and e68b used ambient motion-chart, nominal mono exposure 8000 gain 400, texture 3000. 99 stereo pairs in each, 98 then 99 texture frames. scripts/measure-chart-motion.py tracks median horizontal motion by optical flow on one-third-resolution image planes. The best whole-frame lag was zero for both right and texture against left in both trials. Peak correlations 0.9996 and 0.9997 then 0.9827 and 0.9882. Stationary chart 11 was a negative control with peak correlations below 0.22. Motion was mostly one direction in the tracked regions and timing was not instrumented. This supports frame-level alignment only. No subframe timing, shutter type or absolute exposure inference.

## E69 • H09 supervised optical checks

Supported matte chart, overhead light, owner confirmed clear path and normal fan. Two texture and two IR sessions with Test-MonitoredOptics.ps1. White pulses measured 404 and 405 ms between command acknowledgments. Luma 55.44 → 159.20 → 55.26 and 55.13 → 159.09 → 54.82. Eight bright texture frames per pulse and zero bright mono frames. First trial e69a failed the first luma interval (440 ticks, before light onset). Preserve failure. Confirmed idle and independent quiet listen before e69b, which passed timing.

Both IR requests had 407 ms ACK intervals. Seven bright frames per mono camera per pulse. Left 3.57 → 26.27 → 3.55 and 3.59 → 26.29 → 3.63. Right 3.11 → 22.21 → 3.09 and 3.13 → 22.23 → 3.15. No bright texture frames. Both passed timing. All four sessions idle and quiet, 60 cooling samples total with no reported blockage or MIPI errors. ACK intervals are host timing. They do not measure optical duty cycle.

Owner observed two brief white flashes and a fan rise and fall. No acoustic timing attribution.

## E70 • H08 ambient board observations

Factory board approximately 227 × 173 mm per owner. Two separate motion-chart captures with board fixed then raised. scripts/board-observations.py averages the last 20 frames of each channel. Fit nested rings across several thresholds, locate four larger asymmetric anchors, match the 40-site pattern with affine and projective predictions, and use the post-E49 FAST model for consistency. The 7 × 5 regular positions plus five additional positions are inferred from this physical board. Exclude partial observations from acceptance. An early version missed four texture rings on pose B. Smoothing and choosing the largest interior contour recovered them from the same capture. Negative control e68a rejected.

Each camera found 40/40 on both views. Fitted pitch via right projection 31.98 and 31.99 in native calibration units. With pitch fixed at 32 after pose A, RMS pixels left/right/texture were 0.770/0.870/0.993 and 0.733/0.787/0.933. Pose B was used to refine detection, so repeat on unseen poses before using for calibration. This is an observed upright pattern model, no generic board recognition, metric certification or Hub-equivalent calibration. Both captures passed 100 pairs, 99 texture and quiet stop.

## E71 • H08 white reference

The owner confirmed the factory reference is the reverse of the board. Under the overhead light e71a and e71b passed monitored ambient capture. scripts/measure-white.py evaluated 40 texture frames each with the provisional SDK full-range preview conversion, central 240 × 240 region. Mean RGB 137.59/92.35/48.27 and 136.72/91.66/47.96. Luma spatial SD 6.47/6.44. E78 correction — rounded values hid up to two clipped channel samples per 172,800 in one frame. Exclude these pixels. Repeatable warm appearance. Neither light spectrum nor the conversion was calibrated. No new gain recommendation. Saved readback 1.7685848/1/1/1.6493558 unchanged. No writes to calibration.

## E72 • H10 Hub reference

Rust released USB. Owner ran both sessions. The first produced 640 logged headers. The second lasted from approximately 20:47:46 to 20:50:29, substantially longer than the planned brief comparison. Owner adjusted light and brightness, reported fan oscillation and closed Hub following a normal exit request. Hub displayed Laser Scan, Markers, Reflective, texture on, four red marker indicators and line returns, zero recorded frames/points/markers at observation. Four indicators do not establish persistent tracking.

Both runs reported work mode 3. No second work-mode identification. Initial luminance tuples (800,0) then (2400,0). Sixteen exposure and sixteen gain requests. Camera 0 exposure values 800 and 2400, gains 150/200. Camera 1 exposures 1001/1773/3000, gains 0/276/579/857/1600. Header totals across both sessions (type,sensor) (4,4) 10395, (7,0) 3266, (1,4) 396, (4,0) 12. No type 7 in the first run. Log entries are not equivalent to delivered images. No custom laser activation. The ancillary script reads the latest two vendor logs, so verify the session before attributing values.

Owner 43% and 30°C matched Hub logs. Later screen showed 43% and 31°C. After Hub exit Rust read 42%, support 32°C, CPU 41°C and fan target 153, feedback 255. No blockage or MIPI errors, both inputs quiet and state 0. At Hub startup the log included PlayAudio mode 1. No proof this is a general disconnect or fault indication.

## E73 • H11 motion

Test-AxisSlots.ps1 with and without -Sides. Each run collected 6,033 packets and 60,330 samples with proper 12/13 cadence, switch readback zero and no tail. First side prompts were ambiguous per owner. Exclude those. scripts/measure-axes.py uses final 2.1 seconds of each pose, with raw integrals for inspection only. Initial poses can include repositioning.

Holding by hand with lenses facing away, upright gave acceleration channel 2 about −16376. Inverted gave +16368. Lenses up gave channel 3 +16693 and down −16026. The later side run gave left edge up −16380 and right edge up +16362 on channel 1. A first left tilt was less square at −15365. Scale is consistent with about 16384 counts/g. Estimated gyro order from integrated transitions: channel 4 positive pitch toward ceiling, channel 5 negative yaw to operator left, channel 6 positive left-edge-up roll. Approximate quarter turns gave about 12,000 count-seconds, compatible with roughly 130 counts per degree/s. A first fast roll reached −32766. Keep units, bias, clipping and mount alignment provisional pending known angle/rate and longer stillness.

## E74 • H12 and H14 power and wireless

PC USB at 42%, support 32°C, charge flag 0. Owner observed steady yellow. After USB removal two associations to the saved scanner AP at 91% and 94% then a third at 93% for Hub. Wi-Fi 6, channel 157, negotiated 1201 Mbps each way. Two established SyncService TCP connections. Hub on battery reported 42%, chargeStatus 0, typeCStatus 1. A separate USB-C wall outlet gave breathing yellow after a delay. Hub at 20:59:26 reported 43%, chargeStatus 1, typeCStatus 0 and at 20:59:54 reported 44%. On removal the owner saw steady yellow again. No universal decoding of typeCStatus, current scale, full or low thresholds. No independent meter.

Run scripts/wifi-evidence.py against the latest vendor session. In a snapshot of 160 matched indications the median period was about a second. Adjacent send to reply log deltas in ms were median 5, p95 6, max 88. Host log timing only. No image traffic measured.

scripts/Watch-ScannerWifi.ps1 -Scenario e74walk recorded 240 s with preview off. Time from monitor start, nominal 2 s samples, values reflect the first observation. Started at 85% signal with two service sockets. At 9.1 s signal was 42%, at 13.4 s 3% and link rates 6.5/8.5 Mbps. At 19.8 s neither socket was established. First missing association at 26.2 s. Still disconnected after owner returned. Manual join of the existing saved profile after 194.4 s restored association at 200.7 s and 97% signal. At 202.8 s both rates were 1201 Mbps. No service sockets by 239.4 s. Missing signal samples are unknown, not measured zero. No change to saved profiles. This route failed even at idle. No basis to assume automatic recovery or support for home LAN client mode.

After reconnecting in Hub the owner read 42% and two service connections were present again. Latest scanned charge log was still the earlier 44% entry. The return to flag 0 was verified only on subsequent PC USB. Exact turnaround location and time in the basement were not recorded.

## E75 • H14 wired return and H13 cancellation rehearsal

After normal Hub exit, restored original disconnected Wi-Fi. Same powered scanner on SuperSpeed retained channel 1 idle. Premature health query returned DeviceStatus(246) and the guard refused selection on busy state 1. Wait for idle before using --select-usb. Successful switch to 0 idle without reboot. Health 42%, charge_status 0, girder 31°C, CPU 37°C, no fan blockage.

For e75cancel the CLI stream15 profile received a fresh DEPTHLAB_STOP_FILE after the active 1350 ms sample. Progress at 1106 ms showed 22 pairs and 21 texture frames. Last active sample 1600 ms, then stopped, after, idle and quiet. Expected nonzero cancellation result. Independent status 0/0 and both inputs empty over one second. Target 102, actual_raw 255, CPU 37, girder 31, mono 36/35 throughout. No reported blockage or MIPI faults.

H13 deferred by owner. No 15, 30 or 60 minute trial. scripts/Test-Endurance.ps1 requires a visible interactive console, fresh -Scenario and operator present. Default stream15 means 15 seconds. Q requests stop through the stop file. Wait for idle and quiet confirmation. The file mechanism was exercised directly, the Q path and long profiles remain unverified. Monitor process memory and handles in the per-scenario CSV. Review camera logs and cooling individually before advancing any stage. H15 unavailable on this setup. No second host or scanner results.

e75a fresh load3 after cancellation passed with 60 pairs, 59 texture frames, first interval 500 ticks. CPU 37–38°C, target 102, no blockage or MIPI faults. Channel 0 idle. Independent one-second listen found zero bytes on both inputs. Format, strict Clippy, 47 offline tests and release build passed.
