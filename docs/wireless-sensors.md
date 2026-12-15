# E80 • Wireless sensor verification

14 December 2026 · EINSTAR 2 firmware 1.71 · DepthLab Rust · EXStar closed

## USB and calibration reference

The E79 return and E80 return each showed SuperSpeed, retained idle wireless channel 1, successful wired selection, channel 0 idle and both bulk endpoints silent for one second. Original PC Wi-Fi restored to disconnected. No reboot needed.

Before E80 captured a private USB calibration-info reference and saved white balance. Each wireless comparison ran twice, before and after active tests. All 140 calibration bytes, 12 time bytes and 32 board bytes matched the USB reference. These are selected fields, not a complete calibration backup. Saved gains were 1.7685848 / 1 / 1 / 1.6493558 on both transports. Live USB white balance returned status 252 at idle. During all four combined wireless captures, live RGB registers were 107/128/100, matching prior active USB trials. No calibration writes.

| Raw property | Mono | Texture |
|---|---:|---:|
| Gain, both transports | 0–2380 | 0–4761 |
| Exposure, both transports | 100–8300 | 1000–3008 |
| USB maximum dimensions | 1536 × 1264 | 1920 × 1200 |
| Wireless maximum dimensions | 1536 × 1264 | 1280 × 800 |

## Inertial and mixed playback

Wireless type 6 sensor 0 carries 168 bytes following the 64-byte header. A four-byte prefix precedes ten 16-byte samples and a four-byte trailer. The native clock concatenates two little-endian 16-bit words, higher word first. Each sample has six signed little-endian 16-bit channels. Reject unexpected envelopes and differences outside 12 or 13 ticks. Two separate stationary trials each gave 1,630 samples with zero gaps. Switch readback confirmed on then off, and no late bytes.

| Combined trial | Stereo | Texture | Motion samples | Last IMU tick minus last image tick |
|---|---:|---:|---:|---:|
| e80mix | 63 | 63 | 3,590 | −29 |
| e80mix2 | 63 | 63 | 3,580 | −148 |
| e80mix3 | 63 | 63 | 5,000 | +17,512 |
| e80mix4 | 62 | 63 | 5,430 | +23,346 |

The first two stopped IMU first. After reversing shutdown order the IMU span contained every image timestamp. Live checks now require coverage. Trial four initially failed strict alternation because the first texture packet had no stereo partner. Raw bytes were retained. Replay reports the extra leading texture separately and rejects interior missing partners. All matched pairs had +20 ticks texture offset. Zero within-stream ID gaps or timing outliers. The sensor clocks overlap numerically. Physical synchronization, drift, scale, axes and camera-to-IMU alignment still require the planned visual calibration. No standalone pose trial.

## Physical output

The owner correctly identified failure boop then calibration chirp. Seven green indication commands were acknowledged. The owner saw flashing blue and yellow battery indication without a visible change. Keep LED output unverified on Wi-Fi.

| Single supervised pulse | Baseline luminance | Peak | Final | Frames above 1.5× baseline |
|---|---:|---:|---:|---:|
| White, texture | 54.83 | 161.36 | 54.71 | 8 |
| IR, mono A | 3.44 | 27.30 | 3.42 | 6 |
| IR, mono B | 3.16 | 23.42 | 3.15 | 6 |

No corresponding bright frames on other sensors. Host command sequence to off acknowledgement took 383 ms white and 378 ms IR, not a measurement of optical duty. Both camera stops acknowledged in 1.850 s, late bytes zero. Owner saw illumination and reported normal fan. Across E80 capture logs, fan target 102, raw feedback 255, CPU 36–37°C, support 30–31°C, mono 36/35°C, blockage and MIPI flags zero. No laser activation.

## Reproduction and limitations

Use scripts/Test-Wireless.ps1 only with the E79 guards, current release, saved direct AP, absent USB, vendor closed and idle scanner. Compare requires an existing USB calibration-info directory under local. Motion and combined require fresh private labels. Cues needs a listening observer. White and infrared are explicit supervised optical trials, with owner present, clear supported matte target, normal cooling and immediate power-off available. If off or stop cannot be confirmed power down. No guarantee of remote shutoff after link loss. Never retry automatically. Do not use optical trials unattended.

Offline wireless-replay and wireless-loopback accept the original mixed files. wifi::images::replay_sensors delivers both JPEG images and native motion callbacks. scripts/check-wireless.py decodes images with OpenCV and scripts/wifi-response.py compares brightness. Six files passed Rust loopback and 747 JPEGs decoded. 58 Rust tests passed with format, strict Clippy and release. The mixed path is a bounded three-second trial, not continuous recording. No home LAN, new laser, moving IMU or connection-loss test was attempted.
