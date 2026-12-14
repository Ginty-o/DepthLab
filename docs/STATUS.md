# Handoff · 2026-12-14

## Verified

Rust 1.95 on Windows 10 Pro x64. Seventeen offline tests passed. The saved keyboard scan audit matches EXStar metadata. USB configuration was readable with vendor apps running. Rust also claimed and released interface 2 three times with EXStar closed. After power cycling, three further claims succeeded at High speed with 512-byte packets. E06 repeated that result on the same cable and port with no later Windows arrival timestamp. In E07 EXStar opened on that same connection and confirmed USB 2.0. E08 restored SuperSpeed with 1024-byte packets despite a visible USB 2.0 warning. E09 confirmed USB 3.0 preview with negligible USB NCM and Wi-Fi traffic. E10 measured SnSyncService other I/O falling from 145.5 MB/s to 453 B/s after preview stopped on the same link. See [experiment history](experiments.md). E11 found no spontaneous bulk data or HID report with a button press. E12 verified direct status and camera limit queries, including a transient 0 → 1 → 0 state change. E13 matched 6,477 prior headers offline. E14 obtained live grayscale texture via Rust over USB with vendor services and processes absent. No depth yet. See [Track A and manufacturer inquiry](acquisition.md).

## Hardware first

E15 succeeded after power cycle without EXStar. E16–18 added physical key gestures, camera ranges, IMU switch, raw telemetry and a bounded monitor. USB re-open succeeded after manual disconnect. See [hardware inventory and acceptance criteria](hardware.md). Reconstruction is deferred by owner request.

1. Cross-check battery percentage, power source, charge codes and temperature units with paired reference readings. Verify light patterns and transitions. Repeat key tests under different host states.
2. Characterize reconnect, timing, sustained input and recovery. Investigate IMU reporting, optical modes and indicators separately. Use vendor observations and verified stop paths before active optical tests.
3. Resolve remaining inventory rows including wireless, version compatibility and unsupported functions. Review evidence before reconstruction.
