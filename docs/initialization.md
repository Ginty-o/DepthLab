# A · Deterministic USB initialization

Run the release CLI only on an idle EINSTAR 2 with EXStar and vendor helpers closed, a stationary target and permission to capture. All probes here use the stock ambient path with illumination commanded off. No image data is written by the probes. Keep the session supervised and do not change USB or power during capture. Initialization sets mode, trigger period, exposure and gain and does not restore a previous app's settings.

~~~powershell
cargo build --release --locked --offline
.\scripts\Test-Initialization.ps1 -Scenario warm01 -FromQuery -EarlyStop
~~~

Use a new scenario label each time. The script checks vendor process/service absence and SuperSpeed before each step, then records results in local/init-LABEL.txt. It always checks two full initializations using separate processes. -FromQuery starts with a health query to exercise the busy state. -EarlyStop inserts a controlled cancellation after the first nonempty input transfer, before a full image. It is a controlled stop and drain, not a forced process kill or unplug.

## What counts as ready

1. Wait for channel and state zero. Only transient state one is allowed to settle, for up to nine seconds plus any in-flight request. Do not take over a different channel. Verify state again before camera setup.
2. Reopen the selected scanner, check the full-frame interface, issue normal stop, reset fixed camera settings and illumination, close and drain the camera pipe, open it and explicitly establish the full-frame mode. Start the existing bounded burst. No automatic retry of trigger or activation.
3. Stop, close and drain. Wait for idle and verify one second without completions on either input. Fail on cleanup uncertainty. Controls alone cannot qualify a start.
4. Require at least five complete planes per stream, consecutive frame IDs and counter increments of 499–501 in the tested mode. Require four or more mono pairs matching by ID and device counter. Allow at most one unmatched frame per side at the boundaries and a difference of at most one between pair and texture counts. Require the last four planes of each stream to vary spatially and adjacent payloads to differ. Report the black first texture plane separately.
5. Inspect failure before re-running. A featureless target or noise can confound these checks. They detect known malformed, flat and repeated streams, not scene identity, illumination output, metric accuracy or every possible failure.

Use depthlab verify-burst PATH for saved ep83.bin files, without touching hardware. Direct depthlab usb --init-check and --early-stop skip the script's process checks. Use the script for physical tests. Diagnostic reports must not include serials or nearby wireless networks.

## Returning from an EXStar wireless session

First end the wireless session, close the app and disconnect the scanner Wi-Fi profile. Verify nobody else is using the scanner. Reconnect USB and inspect depthlab usb --status. If channel 0 is idle, use the ordinary script. If channel 1 persists with state 0, the E31 recovery path is:

~~~powershell
.\scripts\Test-Initialization.ps1 -Scenario handoff01 -ReturnFromWifi -FromQuery
~~~

The opt-in flag also requires the Windows Wi-Fi adapter named Wi-Fi to be disconnected. The underlying usb --select-usb is a single fixed wired setup request restricted to idle channel 1, followed by status readback. It does not check processes or adapters itself and does not trigger cameras. Never request takeover of a busy or shared device. A busy interval after a failed health query may require waiting. Unknown channels, failed readback and missing responses require inspection.
