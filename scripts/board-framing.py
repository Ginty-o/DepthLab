"""Offline E70-style ambient framing diagnostic. Estimated locations never enter a calibration table."""
from pathlib import Path
import sys
import runpy
import numpy as np
import cv2 as cv

model = runpy.run_path(str(Path(__file__).with_name("board-observations.py")))
grid = model["grid"]
for label in sys.argv[1:]:
    for channel, images in model["frames"](label).items():
        avg = cv.GaussianBlur(np.mean(images[-20:], axis=0), (5, 5), 1)
        levels = range(12, 44, 2) if channel == "luma" else range(3, 11)
        fits = [model["assign"](model["rings"](avg, k)) for k in levels]
        fits = [x for x in fits if x is not None]
        if not fits:
            print(label, channel, "orientation or visibility uncertain")
            continue
        visible, q = max(fits, key=lambda x: x[0].sum())
        h, _ = cv.findHomography(grid[visible], q[visible])
        p = cv.perspectiveTransform(grid[None], h)[0]
        margin = np.r_[p.min(0), np.array(avg.shape[::-1]) - 1 - p.max(0)]
        print(label, channel, "best single-level count", visible.sum(),
              "estimated upright center margins L/T/R/B", margin.round().astype(int),
              "missing IDs", np.flatnonzero(~visible))
