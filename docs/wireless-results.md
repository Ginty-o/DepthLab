# Track A • Independent wireless acquisition

December 14, 2026 · EINSTAR 2 firmware 1.71 · Windows · Rust · E79

## Result

With EXStar and its services absent, USB disconnected and the PC associated to the scanner's saved direct AP, Rust independently selected Wi-Fi, read health and buttons, monitored cooling, acquired compressed camera packets twice and verified stop. This is a short ambient capture implementation. No emitters, calibration changes, new network profiles, battery studies or endurance stages. No repeat basement walk.

| Measurement | E79b | E79c |
|---|---:|---:|
| Bytes through active window | 13,832,824 | 13,662,826 |
| Bytes drained after stop ACK | 467,763 | 467,616 |
| Total bytes | 14,300,587 | 14,130,442 |
| Three-second active rate, decimal MB/s | 4.61 | 4.55 |
| Stacked stereo JPEGs | 61 | 61 |
| Texture JPEGs | 61 | 61 |
| Stereo IDs | 32–92 | 113–173 |
| Texture IDs | 1–61 | 62–122 |
| Missing IDs within runs | 0 | 0 |
| All within-stream intervals | 500 ticks | 500 ticks |
| Texture minus stereo | +20 ticks | +20 ticks |
| Stop ACK latency | 1.759 s | 1.938 s |
| Bytes during final 300 ms | 0 | 0 |

Rust replay confirmed 122 packets per capture. OpenCV decoded all 244 JPEGs. Two stacked 1536 × 1264 monochrome views occupy one 1536 × 2528 image. Texture is 1280 × 800 compared with USB 1920 × 1200. Treat mono as luminance. Preserve raw order and timestamps until physical left/right and image orientation are confirmed. First texture was dark. A 20-tick offset corresponds to about 2 ms at the assumed 10 kHz clock. This measures header time, not guaranteed exposure simultaneity. Associate by time, never by equality of independent IDs.

Raw USB E76a ran at about 144 MB/s. Wireless compression and reduced texture resolution cut traffic considerably on this dark, stationary target. No guarantee for textured scenes, moving targets or illuminated scanning. The earlier direct AP range failure still applies. Lower bandwidth warrants testing a local acquisition relay on the home network.

## Control and lifecycle evidence

1. W0 archive check found four wireless sessions. Of the selected log messages 12,993 obeyed the observed length and additive checksum. Three legacy messages were excluded because the logged lengths disagreed. Use only fixed supported operations. W2 used the archive. No fresh vendor launch required.
2. W1 USB channel 0 idle, mode 0, IMU off, keys clear, no blockage or MIPI errors. Original Wi-Fi adapter disconnected. Use only the existing scanner profile. Guard script checks vendor processes and services, USB absence, network and local connections.
3. W3 connection state is readable before Wi-Fi selection. Attempting firmware read on channel 0 over TCP produced status 246. After an idle selection the scanner accepted the second socket and firmware read. An immediate fresh connection encountered busy state 1 and was refused. Wait at least six seconds before reopening and require state zero. Never force takeover.
4. Silent control connection reached EOF before 30 s. Two subsequent passive socket observations both detected closure after 5.508 s. Two independent sessions with initial plus once-per-second snapshots passed for 30 s each, including after Wi-Fi rejoin. Across 62 snapshots the five reads took 18–39 ms per group, mean 19.39 ms. This shows a sufficient polling strategy. The minimum required messages and exact firmware timeout remain unknown. No vendor-specific LED heartbeat was needed.
5. W4 E79a failed to confirm stop at 1.5 s. No usable file. Owner power-cycled. An archived Hub stop took 2.502 s. Increased capture control timeout to 5 s. E79b/c both passed. Thirty cooling snapshots across b/c showed CPU 36–38°C, support 30–31°C, mono 36/35°C, target 102, feedback 255, blockage and MIPI flags zero. Feedback is not confirmed RPM. Stock cooling retained.
6. W5 ended the idle session, disconnected the scanner AP and manually rejoined. Fresh polling succeeded. The adapter was returned to disconnected. W6 replay of both original files over loopback with fragmented writes reproduced both summaries. Synthetic tests cover truncation, gaps, invalid lengths, delayed data, duplicate and reversed frames, checksum and response sequence mismatch. Loopback has no external listener. An authenticated inter-host relay is future work.

## Software and reproduction

Keep captures private in local/. Start with a release build. Use the PowerShell guard script for live work. The underlying binary cannot independently verify every Windows ownership condition. Stay near the scanner, clear vents, keep the normal fan audible and use a stationary target. If stop cannot be confirmed, power off. Never start another session automatically.

~~~powershell
# Offline
python scripts/wireless-reference.py
$d = '.\target\release\depthlab.exe'
& $d wireless-replay local/e79b.bin
& $d wireless-loopback local/e79b.bin
# With NumPy and OpenCV on the Python path
python scripts/check-wireless.py local/e79b.bin local/e79c.bin

# Live, only after joining the saved scanner profile with USB absent
./scripts/Test-Wireless.ps1 check
# Wait for idle between separate trials
./scripts/Test-Wireless.ps1 poll
# On a fresh label, active camera operation with cooling monitoring
./scripts/Test-Wireless.ps1 ambient new_label
~~~

The SDK module wifi::Scanner provides verified open and consuming poll with typed Telemetry. On error discard the session. The fixed three-second ambient experiment uses a bounded 96 MiB buffer. Native Wi-Fi bytes are stored separately from USB DLFR. The wireless image reader accepts a Read source, validates boundaries and sequences, and passes borrowed JPEGs to the consumer. A record starts with a 64-byte TX2 header, followed by the declared number of bytes including the four-byte trailer. No separate image checksum has been confirmed. Skip incomplete or damaged sessions. OpenCV validation checks actual decompression and dimensions.

Next integrate JPEG packets with continuous recording, queue metrics and IMU timestamps. Verify orientation and calibration scaling before using these frames for geometry. Network client mode on the scanner, cross-host authentication, active link-loss recovery, IMU operation over Wi-Fi and illuminated modes have not been established.

See [E80](wireless-sensors.md) for subsequent IMU, calibration, optical and USB return results.
