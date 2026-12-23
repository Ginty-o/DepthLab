"""Render E196 data. Remap measured XYZ to the left preview for visual comparison."""

import json
import sys
from pathlib import Path

import cv2 as cv
import numpy as np
from rig31 import fast, matrix, rect

folder = Path(sys.argv[1])
a = np.load(folder / "evidence.npz")
p, signal, errors = a["cloud"], a["signal"], a["errors"]
rig = fast()
k = rig[0][0]
xy, _ = cv.projectPoints(p @ rect(rig)[0], np.zeros(3), np.zeros(3), matrix(k), k[4:])
xy = xy.reshape(-1, 2) / 2
h, w = signal.shape
xy = np.rint([w - 1, h - 1] - xy).astype(int)
palette = np.array([[247, 163, 88], [215, 238, 97], [71, 175, 254]])
bins = np.where(abs(errors) < 10, 0, np.where(abs(errors) < 20, 1, 2))
ink = np.array([24, 18, 12], dtype=np.uint8)
left = np.uint8(
    ink + np.sqrt(np.clip(signal[::-1, ::-1, None] / 16, 0, 1)) * [230, 221, 201]
)
right = np.tile(ink, (h, w, 1))
for (x, y), i in zip(xy, bins):
    cv.circle(right, (int(x), int(y)), 1, palette[i].tolist(), -1, cv.LINE_AA)

chart = np.full((h + 232, 2 * w + 96, 3), [35, 26, 18], dtype=np.uint8)


def label(x, y, s, scale=0.68, color=(243, 244, 239), weight=1):
    cv.putText(
        chart, s, (x, y), cv.FONT_HERSHEY_SIMPLEX, scale, color, weight, cv.LINE_AA
    )


aqua = (202, 226, 114)
gray = (190, 174, 151)
margin = 32
div = w + 64
label(margin, 55, "DepthLab    /    Blue laser at room distance", 1.10, weight=2)
label(2 * w - 325, 52, "E196   /   DIRECT WI-FI", 0.77, aqua, 2)
cv.line(chart, (margin, 84), (2 * w + 64, 84), (72, 58, 41), 1)
label(margin, 127, "01    Light recorded by the left camera", 0.88, weight=2)
label(div, 127, f"02    {len(p):,} repeated stereo points", 0.88, weight=2)
chart[153 : 153 + h, margin : margin + w] = left
chart[153 : 153 + h, div : div + w] = right
label(margin, 198 + h, "Illuminated minus dark frames, contrast enhanced", 0.72, gray)
label(div, 198 + h, "Plane residual", 0.66, gray)
for i, (x, s) in enumerate([(217, "<10 mm"), (368, "10-20 mm"), (551, "20+ mm")]):
    cv.circle(chart, (div + x, h + 191), 7, palette[i].tolist(), -1, cv.LINE_AA)
    label(div + x + 18, 198 + h, s, 0.66)
if not cv.imwrite(str(folder / "wall.png"), chart):
    raise OSError("chart write failed")

template = Path(__file__).with_name("laser_wall.html").read_text(encoding="utf-8")
data = [
    [float(x), float(y), float(z), int(b)] for (x, y, z), b in zip(p.round(3), bins)
]
page = template.replace("@@NUMBER@@", f"{len(p):,}").replace(
    "@@Z@@", f"{a['z'] / 1000:.3f}"
)
(folder / "wall.html").write_text(
    page.replace("@@CLOUD@@", json.dumps(data, allow_nan=False, separators=(",", ":"))),
    encoding="utf-8",
)
