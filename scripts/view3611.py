"""Show the shadow and comparable, unfilled height grids. Display only."""

import sys
from pathlib import Path

import cv2
import numpy as np
from reference3611 import spans
from step3611 import crossings, measure, measured

ink = (48, 36, 22)
muted = (104, 91, 76)
green = (98, 119, 0)
orange = (15, 76, 186)


def label(canvas, x, y, text, size=0.57, color=ink, thick=1):
    cv2.putText(
        canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, thick, cv2.LINE_AA
    )


def height_panel(g, half):
    p = measured(g, 0.2)
    step, _, _, _, base = measure(p, half)
    edges = crossings(p, half, step, base)
    # Rectified native axes point down and right before display rotation.
    y, x = np.indices(g.shape)
    u, v = (x + 0.5 - g.shape[1] // 2) * 0.2, (y + 0.5 - g.shape[0] // 2) * 0.2
    z = (base[0] * u + base[1] * v + base[2] - g) / np.linalg.norm(np.r_[base[:2], 1])
    a = cv2.applyColorMap(
        np.clip(44 + np.nan_to_num(z) * 76, 0, 255).astype("u1"), cv2.COLORMAP_VIRIDIS
    )
    a[~np.isfinite(g)] = (226, 228, 231)
    return (
        cv2.resize(a[::-1, ::-1], (480, 480), interpolation=cv2.INTER_NEAREST),
        edges,
        step,
    )


def report(still, src, second, out, name="Split support"):
    sheet = np.full((809, 1536, 3), 252, "u1")
    label(sheet, 30, 49, "Where the adapter edge goes missing", 1.03, ink, 2)
    label(
        sheet,
        30,
        85,
        "D36.11   /   IR stereo    +    SD adapter     /     Camera image and independent height estimates",
        0.63,
        muted,
    )
    label(sheet, 30, 135, "01    Far stationary view", 0.69, ink, 2)
    with np.load(still) as d:
        tex = d["texture"]
        tile = np.clip(np.nan_to_num(tex[::-1, ::-1]) * 2.22, 0, 255).astype("u1")
        mono = cv2.copyMakeBorder(tile, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=230)
        sheet[158:638, 30:510] = cv2.cvtColor(
            cv2.resize(mono, (480, 480), interpolation=cv2.INTER_AREA),
            cv2.COLOR_GRAY2BGR,
        )
        for key, offset, col, c in [
            ("strongest", 0, orange, (10, 100, 245)),
            ("lines", 1, green, (109, 172, 0)),
        ]:
            edge = d[key][2, 1, 0]
            y = int(158 + 240 - 10 * edge[1])
            cv2.line(sheet, (105, y), (424, y), c, 2, cv2.LINE_AA)
            cv2.line(
                sheet,
                (424, y),
                (458, y + (10 if offset == 0 else -10)),
                c,
                2,
                cv2.LINE_AA,
            )
            text = ["Shadow edge", "Inner transition"][offset]
            label(
                sheet,
                30,
                675 + offset * 30,
                f"{text}    {spans(d[key])[2, 1]:.2f} mm",
                0.61,
                col,
                1,
            )
    for i, (path, title) in enumerate([(src, "Wide support"), (second, name)]):
        x = 528 + i * 498
        label(sheet, x, 135, f"0{i + 2}    {title}", 0.69, ink, 2)
        with np.load(path) as d:
            view, w, h = height_panel(d["z"], d["half"])
        sheet[158:638, x : x + 480] = view
        label(
            sheet, x, 675, f"Half-height span    {w[0, 2]:.2f} x {w[1, 2]:.2f} mm", 0.57
        )
        label(sheet, x, 705, f"Face above backing    {h:.3f} mm", 0.57, muted)
    cv2.line(sheet, (30, 732), (1506, 732), (210, 210, 210), 1)
    label(
        sheet,
        30,
        774,
        "48 mm fields    /    Dark blue = backing      Green to yellow = raised surface      Gray = missing data",
        0.62,
        muted,
    )
    with Path(out).open("xb") as f:
        f.write(cv2.imencode(".png", sheet)[1].tobytes())


if __name__ == "__main__":
    report(*sys.argv[1:])
