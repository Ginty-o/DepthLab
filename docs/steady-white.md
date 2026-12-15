# E86 · Full-run white fill

December 15, 2026. The operator heard the preceding E85 chirp and requested uninterrupted white fill through all five groups. E86 A confirmed steady light, clear visible dots and shutdown at completion.

## Running the guide

Build the release workspace and follow the supervised setup in guided-calibration.md. With the matching board centered, EXStar closed, USB attached, normal fan sound, vents clear and only the board in the light path, run from the repository root with a fresh scenario name.

~~~powershell
./scripts/Start-Calibration.ps1 -Scenario board03 -SteadyWhite -UntilDone
~~~

Stay behind the scanner and keep people, pets and other reflective objects clear. Pause and tracking loss leave the light on. Esc or Stop USB ends capture. Power off if the light remains on unexpectedly. Confirm idle and quiet USB afterward. Ambient stays the default. WhiteCheck is a separate short pulse. No IR projector or laser was requested.

The guide sets texture exposure to 1000 native units and uses the existing white texture command once. Completion requests light off before stream stop. Host cleanup also covers cancellation, faults and a stalled UI heartbeat over three seconds while the acquisition loop runs. This is best effort if the host crashes or USB is lost. Only normal completion was exercised with steady white.

## E86 A observations

- First preview at 3.171 s from stream setup. Health took 6 ms separately. Wired to mode took 1.036 s and pretrigger through trigger took 1.344 s. Keep cooling checks.
- All 15 views saved by 84.111 s of capture, with three replacements. One on acknowledgment, off acknowledged at 84.178 s on the capture clock. Five cue acknowledgments. Processed 1,683 stereo pairs and 1,682 texture frames.
- 337 active samples. CPU 37–40 °C, girder 30 °C, fan target 102–127, actual raw 255 unresolved. Blockage and MIPI fields stayed zero. Final connection state 0 and no bytes on either input in 1.01 s.
- The first left-closer view took 28.162 s after view 12. Only 41 of 216 intervening detector reports had 40 markers on all three cameras. The remaining two saved within 3.790 s. Clear visible dots alone do not guarantee full stereo coverage. Next improve framing feedback during partial detections. This trial missed the 60 s goal. Motion and pose also varied from E85.

## Offline comparison

Use python scripts/calibration-compare.py local/e86a with and without --original. Pooled reprojection errors in pixels follow. Lower is better.

|Profile|Selected five-fold|Older views after selected fit|Original five-fold|Older views after original fit|
|---|---:|---:|---:|---:|
|FAST|0.8483|0.7763|0.8751|0.7763|
|Full solve|0.8613|0.7949|0.8897|0.7876|
|Limited solve|0.8197|0.7943|0.8627|0.7894|

Selected fit RMS left/right/color was 0.73/0.76/0.90 px. All views passed the provisional 1.3 px review threshold. Keep FAST because the limited fit did worse on older views. No claim of physical accuracy. Candidate and marker observations remain local. No firmware or device calibration writes.
