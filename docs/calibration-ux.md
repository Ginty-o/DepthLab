# Calibration guide UX handoff for the scan app

## Capture contract

Require all 40 identified marks in each of the left, right and color images in the same processed observation. Each detector averages the latest two camera frames. An incomplete observation may guide positioning but cannot clear a ring, replace a saved view, resume from a saved pose or enter a calibration solve. Keep earlier E87 partial-board results as research history. Diagnostic samples may show clipped boards.

## Current interaction

1. Start the separate guide from the CLI. The live preview shows the color camera in grayscale. The header displays total progress out of 15, the five group counts and a short movement hint. A timer starts at first preview for the current segment.
2. Start roughly square. Sweep from about 13 to 17 inches away. Three teal bands indicate near, middle and far. The yellow ring grows as the board approaches. Each saved band disappears. The user can visit bands in either direction.
3. After three flat views, the median flat orientation becomes the reference. The compass shows which edge should come closer. Tilt toward any remaining teal arm and sweep through that group's three distance bands. The starting suggestion is about 8 degrees. Alternate inward and outward sweeps. Groups can be interleaved. Completed arms dim. Optional chirps acknowledge each completed group.
4. The right-side counts show Left, Right and Color. Red means missing dots. Yellow at 40 means the fit is still unresolved or outside tolerance. Teal indicates a passing camera fit. Distance, tilt, freshness and coverage also gate capture. The faded yellow position can persist for 450 ms after tracking loss. Never save that estimate.
5. Pause suspends saving while cameras and any steady fill keep running. Esc or Stop USB ends acquisition. Wait for USB idle. A compatible incomplete session can resume. After the fifteenth view the guide stops acquisition, fits a local candidate and displays RMS and the worst view. The active calibration stays unchanged.

## Notes for the redesign

- Keep the moving distance ring in every orientation. The operator found exact pose matching finicky and preferred seeing all remaining distance bands together.
- The operator confirmed audible chirps and clear marker contrast with sustained white fill. Keep light state, pause behavior and the stop action visible.
- Explain why a ring has not cleared. Prioritize the missing camera and a corrective movement over raw counts. Consider highlighting clipped edges in the preview.
- Preserve the under-one-minute target. E84 B took 20.8 seconds and E86 steady white took 84.1 seconds. These were different sweeps. E86 spent 28 seconds waiting for the first left-tilt view. Retest in the future scan app.
- Keep capture rules and calibration math independent of UI. Current references are apps/guide/src/overlay.rs, main.rs, feed.rs and quality.rs, plus crates/calibration/src/guide.rs and fit.rs.
