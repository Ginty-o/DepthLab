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
