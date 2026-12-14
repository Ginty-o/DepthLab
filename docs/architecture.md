# Workspace architecture

Arrows point to dependencies. The CLI composes libraries.

~~~text
apps/cli (depthlab)
  ├── depthlab-exstar ──► depthlab-core
  ├── depthlab-render ──► depthlab-core
  └── depthlab-usb ─────► nusb
~~~

| Path | Responsibility | Verification |
| --- | --- | --- |
| apps/cli | Arguments, dispatch, output | tests/replay.rs generates a project and checks audit, PNG, overwrite protection, invalid index and truncated file |
| crates/core | Frame dimensions, row-major f32 samples, validity | Frame shape invariants |
| crates/exstar | Metadata checks, segment offsets, sample decoding and audit | Partial final chunk, invalid values, E01 |
| crates/render | Percentile palette and create-new PNG output | CLI replay and E01 |
| crates/usb | Candidate selection, active configuration and endpoint inventory plus explicit claim check | Manual E02, E04 and E05 |

The audit reuses a single raw buffer. Random access seeks directly to the requested frame. The XML reader is specialized for one observed layout. Keep file dimensions out of new source interfaces.

When a second source needs it, introduce a shared acquisition trait. Give calibration and projection a geometry library once a metric test exists. Tracking consumes observations independently of saving them. Keep a future GUI alongside the CLI for headless testing.
