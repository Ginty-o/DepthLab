# E85 · Calibration feedback and startup

Run from the repository root after `cargo build --workspace --release --locked`. Use a fresh scenario. Close vendor apps and keep the SuperSpeed USB connection, board, clear vents and usual fan sound. Remain present.

~~~powershell
./scripts/Start-Calibration.ps1 -Scenario board02 -UntilDone
~~~

The standard guide uses ambient light. Complete one near-to-far sweep roughly square to the board, then sweep through each of the four tilt directions in any order. A stock calibration chirp is requested on each completed group. Uncheck Chirps to mute future requests. Pause stops saving while cameras continue. Esc requests shutdown. Wait for USB idle before closing.

## What changed

- The guide checks ownership before the health query, samples cooling once on the already-open HID handle before camera commands, then continues monitoring every 250 ms. The earlier separate query could induce a multi-second busy state before a second idle check. Shutdown retains the stopped sample and idle and quiet verification. It avoids a redundant health request after shutdown.
- The USB thread serializes sound and camera commands. Other clients still require idle USB for standalone audio. The last chirp may occur just after the camera stop command.
- If fixed thresholds fail, the detector estimates the local background using the 80th percentile of a neighborhood around each tile. It retries at normalized contrast. The three full marker sets and fit checks remain mandatory.
- While sweeping, a better observation can replace a previous one if it reduces worst-camera error by at least 0.08 px, stays within 12 depth units, 22 translation units and 0.09 radians, and replay preserves all ring assignments at the group level. Only retain the revised set when its worst training RMS across the cameras improves or the original solve fails. These comparisons do not establish metric accuracy.
- Original pose files remain intact. A selected-NN.csv overrides the corresponding pose-NN.csv for the final candidate. In-memory retake proposals are discarded on application exit before completion. The guide writes candidate.json and quality.md after verified shutdown. No profile is uploaded.

## USB trial A

First preview at 3.175 s after the guide started its worker. Health read 5 ms, initial idle 127 ms, first USB bytes 3.151 s. The guide captured 15 views in 28.933 s from first displayed frame, stopped after 579 stereo pairs and 579 texture frames, and verified idle at 40.044 s from worker start. This excludes the launcher and window creation. All five sound commands were acknowledged. The scanner reported CPU 38–40 °C, target 102–127, ambiguous feedback 255, no blockage and no camera interface errors across 116 active checks.

The guide proposed six upgrades and retained five distinct replacement views. The limited profile uses fixed higher-order radial terms from the cached FAST seed.

| Measurement | First observations | Selected observations |
|---|---:|---:|
| Worst camera training RMS | 0.937 px | 0.89 px |
| Five-fold pooled RMS | 0.8510 px | 0.8086 px |
| Five older views, pooled RMS | 0.7711 px | 0.7696 px |

Selection uses the seed and all available observations, so validation is diagnostic. Run `python scripts/calibration-compare.py local/e85a` for selected data. Append `--original` to score first captures.

## White light

The explicit -WhiteCheck option requests at most one nominal 400 ms white texture-light pulse per start during the first five seconds with the factory board visible. Use only with an attending operator, clear light path and no other reflective objects. Keep eyes away from emitters and be ready to power off for unexpected continued light. Host acknowledgments can be delayed. No infrared projector or blue laser is enabled. The option stays off by default.

On A the command acknowledgments occurred at 958 and 1077 ms. The host ended the pulse early on loss of the board. Sampled color-plane mean rose from roughly 56 to 158 and fell back to 52. The bright sample had no detected grid. Motion and lighting effects remain confounded. The final build requires a full pose before the light can start and includes additional timing logs. This gate and the stationary comparison remain unverified on hardware. Retest before adopting illumination by default.

The offline raster exercise recovered 15 poses under both even and simulated uneven illumination. Worst camera RMS was 0.047 and 0.056 px respectively. Real-world physical accuracy and audible cue recognition remain separate tests.

## E86 · [Steady white](steady-white.md)

The operator heard the E85 chirp. E86 tested continuous illumination separately.
