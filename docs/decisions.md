# Decision history

## D01 · 2026-12-14 · Stock firmware, independent host

Retain the working device firmware and calibration to limit scope. A vendor SDK may provide a comparison path but any required proprietary host runtime would fail the clean-machine goal.

## D02 · 2026-12-14 · Separate offline replay and live acquisition

A saved keyboard recording gives deterministic test data while USB availability varies. Isolate the proprietary file layout in the importer. Start with USB to remove Wi-Fi coverage and discovery variables. Matching saved data cannot prove direct capture.

## D03 · 2026-12-14 · Rust workspace

The prototype mixed parsing, presentation and hardware in main.rs. Extra manifests are worthwhile for independent tests, smaller edits and explicit library interfaces. Add new crates only for actual boundaries.

## D04 · 2026-12-14 · Preserve native depth units

The observed FAST left camera principal point lies outside the smaller stored depth image. Scaling, cropping, rectification and radial versus axial depth remain unresolved. Validate with measured distances before reporting millimeters.

For each new decision record an ID, date, reason, alternatives, consequences and what evidence could change it.

## D05 · 2026-12-14 · Separate ambient camera acquisition from depth

E14 needed both a camera pipe and HID controls. Keep fixed operations in live.rs, with stop and close guards and no arbitrary command interface. Drain queued input because status alone did not establish freshness. Preserve bursts unchanged and decode offline so packet interpretations can be revised without triggering hardware. This costs disk space and does not address continuous streaming.

## D06 · 2026-12-14 · Characterize host hardware before reconstruction

Owner requires full host-side control and characterization first. Use a per-function evidence inventory. Expose typed observations and retain unresolved numeric codes. Keep gestures independent of UI actions. Reads change reported session state and can consume events, so monitor sequentially with an explicit stop. Keep control writes separate from diagnostics. Review unsupported hardware and unresolved behavior before reconstruction.

## D07 · 2026-12-14 · Require independent observables

Successful commands coexisted with incorrect packet layouts and flat sensor data. Keep raw recordings and compare captured pixels, frame IDs and host counters with physical targets, Windows adapter state and independent EXStar observations. Unknown units remain raw. Bound supervised illumination windows and separate from passive tests. Do not infer blue laser control from speckle success. Use a seven-second idle window following E22 and check actual state and endpoints.
