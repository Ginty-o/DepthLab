# DepthLab • Wireless test plan

The question is whether a Rust client can maintain an independent scanner session and transfer useful data. An indirect host on the home LAN is a separate path. No repeat basement walk is needed. Stay near the PC for the first session. Keep the scanner powered, EXStar closed and USB attached until cued. Keep vents clear and use a stationary target. No optical emitters, battery studies, simultaneous button combinations or endurance runs.

## What the owner does

1. Leave USB attached for the initial baseline. Wait for the unplug cue.
2. Disconnect the PC USB cable while keeping power on. Leave the scanner near the PC. I handle the saved Wi-Fi association and software controls.
3. If requested, tap Scan once during an idle status-only window. Skip if the vendor preview is open. This supplies one timed event to correlate across transports.
4. Leave the scanner stationary for any short ambient-only capture. Wait for the USB return cue. Reconnect the same cable and port without rebooting. Report only an unexpected device response or power loss.

## Engineering sequence and acceptance

| Stage | Procedure | Pass condition and fallback |
|---|---|---|
| W0 • Offline | Replay E74 vendor session logs. Separate control, indications and bulk data. Test a packet decoder on fragmented, concatenated, oversized and truncated input. Feed a simulated relay into Acquisition. | No network writes. Reject unknown layouts, stale sessions and malformed sizes. Preserve native units. A simulated Rust source already passes DLFR round trip. Actual network framing remains open. |
| W1 • Baseline | Read wired link, health, camera mode and keys. Use E76a as the raw image reference. Record original adapter state. Wait for USB absence. Join only the unique saved scanner profile. | No home network changes or credential logging. Abort if another application owns the session, the adapter is in use or the saved target is ambiguous. |
| W2 • Hub reference | With Rust off the device, observe one normal Hub wireless idle session and normal exit. Correlate session setup, status periods, matched responses and socket closure against E74. Use a single button event only if needed. | Reproduce the two observed service connections and identify which messages establish and maintain ownership. Separate link rate from measured bytes. No generic command replay. |
| W3 • Independent client | After Hub exit and confirmed idle, connect to the known scanner using only validated session and read operations. Compare no-op idle to status polling over two 30 s sessions. | Require matched replies, fresh telemetry, bounded timeouts, clean release and reopen. Refuse a competing client locally. If framing or ownership is unresolved, end the hardware session and resume offline analysis. |
| W4 • Data | Only after W3 and validated cooling telemetry, request a supported ambient-only mode twice for 3 s. Capture received payloads with the format declared by that mode. | Verify image dimensions, timestamps, per-channel IDs, heartbeat gaps, bytes/s, queue loss and final idle. Use the wired 20 Hz test only for an equivalent mode. Never assume wireless equals raw TX2. |
| W5 • Recovery | First simulate delayed replies, jitter, lost stream and reordered packets offline. In idle only disconnect and rejoin the scanner profile, then close the client and restore the original adapter state. Cue USB return. | Old session invalidated. No automatic restart. Read channel before health. Select USB only from idle channel 1 with Wi-Fi disconnected. Require channel 0 idle, SuperSpeed, and quiet endpoints. |
| W6 • Indirect LAN | Exercise a loopback producer and consumer before another PC is available. Later test a local USB host relaying recorded frames over an authenticated connection to a configured endpoint. | No assumptions about broadcast discovery, same subnet or direct scanner access. Sequence numbering, reconnect generation, bounded queues and explicit drops. Raw reference around 147 MB/s exceeds gigabit. Compare local recording, compressed preview and faster wired links. |

W0 and W3 software preparation precede asking the owner to move cables. W2 only needs repeating if the archives lack a specific reference. The scanner joining a home access point remains unverified. Do not change its network settings based on inference.

[E79 results](wireless-results.md) supersede the initial offline backlog. Direct AP capture and loopback are verified. A real two-host relay remains future work.
