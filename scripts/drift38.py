"""Compare camera corrections at the center of an earlier locally registered patch."""

import sys
from pathlib import Path

import cv2
import numpy as np
from align38 import corrections
from compare151 import MUTED, TEAL, WHITE, write
from links38 import load_trace
from view3611 import label


def run(old, trace, graph, base, dst):
    rows = load_trace(trace)
    prior = np.load(old / "cam.npy")
    anchor = np.load(base)
    local = np.loadtxt(old / "prop.csv", delimiter=",")
    local = local[local[:, 1] == 1]
    ordinals = local[:, 0].astype(int)
    ids = np.array([int(rows[i]["id"]) for i in ordinals])
    start = int(next(r["tick"] for r in rows if r["status"] == "ok"))
    seconds = (
        np.array([(int(rows[i]["tick"]) - start) % 2**32 for i in ordinals]) / 1.0e4
    )
    expected = []
    for i, row in zip(ordinals, local, strict=True):
        kind = "new" if row[2] else "prop"
        with np.load(old / f"{kind}{i}.npz") as f:
            expected.append(f["delta"])
    expected = np.stack(expected)
    if not np.allclose(expected[:, :3, 3], local[:, 3:], atol=0.001):
        raise ValueError("stale local poses")
    d = np.linalg.inv(anchor) @ corrections(ids, graph) @ prior
    err = np.stack(
        [
            np.linalg.norm(x[:, :3, 3], axis=1)
            for x in (expected, d @ np.linalg.inv(expected))
        ]
    )
    print(
        "median, p90 and max offset at patch center in mm",
        np.percentile(err, [50, 90, 100], axis=1).T,
    )
    chart = np.full((600, 1240, 3), (38, 27, 18), "u1")
    warm = (114, 173, 255)
    label(chart, 49, 51, "DEPTHLAB     /     120 S     /     TRAJECTORY", 0.56, TEAL)
    label(chart, 49, 105, "Alignment error at the PCB center", 1.14, WHITE, 2)
    label(chart, 49, 151, "Original poses", 0.70, warm, 2)
    label(chart, 306, 151, "Corrected poses", 0.70, TEAL, 2)
    end = np.ceil(seconds.max() / 20) * 20
    limit = max(4, np.ceil(err.max() / 4) * 4)
    for h in np.linspace(0, limit, 5):
        y = round(477 - 276 * h / limit)
        cv2.line(chart, (123, y), (1183, y), (80, 65, 52))
        label(chart, 46, y + 5, f"{h:.0f} mm", 0.52, MUTED)
    for t in np.linspace(0, end, 7):
        label(chart, round(111 + 1060 * t / end), 506, f"{t:.0f} s", 0.53, MUTED)
    for line, color in zip(err, [warm, TEAL], strict=True):
        for x, z in zip(seconds, line, strict=True):
            cv2.circle(
                chart,
                (round(123 + 1060 * x / end), round(477 - 276 * z / limit)),
                3,
                color,
                -1,
                cv2.LINE_AA,
            )
    label(
        chart,
        49,
        563,
        f"{len(local)} accepted local registrations. Gaps are unmeasured. These views share the same recording and calibration.",
        0.54,
        MUTED,
    )
    write(dst, chart)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
