# Handoff · 2026-12-14

## Verified

Rust 1.95 on Windows 10 Pro x64. Eleven offline tests passed. The saved keyboard scan audit matches EXStar metadata. USB configuration was readable with vendor apps running. Rust also claimed and released interface 2 three times with EXStar closed. After power cycling, three further claims succeeded at High speed with 512-byte packets. E06 repeated that result on the same cable and port with no later Windows arrival timestamp. In E07 EXStar opened on that same connection and confirmed USB 2.0. E08 restored SuperSpeed with 1024-byte packets despite a visible USB 2.0 warning. E09 confirmed USB 3.0 preview with negligible USB NCM and Wi-Fi traffic. E10 measured SnSyncService other I/O falling from 145.5 MB/s to 453 B/s after preview stopped on the same link. See [experiment history](experiments.md). E11 found no spontaneous bulk data or HID report with a button press. E12 verified direct status and camera limit queries, including a transient 0 → 1 → 0 state change. E13 matched 6,477 prior headers offline. Standalone capture is unproven. See [Track A and manufacturer inquiry](acquisition.md).

## Next experiments in order

1. The user limited E12 to status queries. Before a live camera experiment establish a separate authorized scope, verified stop behavior and a bounded test. Distinguish the transient reported status from an active session. Determine whether a documented standalone interface provides depth and calibration for EINSTAR 2. The [manufacturer SDK list](https://support.einscan.com/en/support/solutions/articles/60001009796-einscan-scanners-sdk) lists the original EINSTAR. Compatibility is unverified. First acquisition success means fresh frames that change with the target while vendor host components are absent.
2. Independently validate depth units, camera projection, crop and distortion against a measured object. Check withheld distances before claiming metric accuracy. A viewer can use the same core frame.
3. Verify start, stop, reconnect and replay. Add indexed recording with timestamps. Preserve observations even when tracking fails.
4. Test wireless acquisition, submaps, reference targets, loop closure and architectural extraction. Compare wall and diagonal errors to manual measurements.

Final acceptance requires new capture and reconstruction on a clean Windows machine without vendor applications, services or libraries. Unknowns include where depth is calculated, whether saved poses exist, how tracking loss affects frame retention and whether the firmware supports home Wi-Fi client mode.
