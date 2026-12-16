"""Render measured triangle normals and block-split agreement on the same D34 grid."""

import sys
from pathlib import Path

import cv2
import numpy as np
from patch34 import Chart, triangles


def shade(x, y, height):
    chart = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y)
    v, f = triangles(chart, height, 0.38)
    a, b, c = v[f].transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    normal = np.zeros_like(v)
    for i in f.T:
        np.add.at(normal, i, n)
    normal /= np.maximum(1.0e-7, np.linalg.norm(normal, axis=1, keepdims=True))
    brightness = np.clip(0.24 + 0.78 * (normal @ [-0.62, -0.43, -0.65]), 0.1, 1)
    img = np.full((*x.shape, 3), [31, 22, 14], dtype="u1")
    col, row = (
        np.rint((v[:, :2] - [x[0, 0], y[0, 0]]) / (x[0, 1] - x[0, 0])).astype(int).T
    )
    img[row, col] = brightness[:, None] * [242, 182, 95]
    return img


def draw(src, output):
    with np.load(src) as data:
        x, y, h, a, b = [data[k] for k in ["x", "y", "full", "a", "b"]]
        n, m = data["counts"]
    e = abs(a - b)
    valid = np.isfinite(e)
    colors = np.array(
        [[60, 47, 36], [163, 184, 42], [79, 181, 232], [109, 92, 234]], "u1"
    )
    state = np.where(valid, 1 + (e > 0.05).astype(int) + (e > 0.15).astype(int), 0)
    text = (231, 239, 243)
    dim = (184, 175, 158)

    def label(s, i, j, size=0.58, col=text):
        cv2.putText(canvas, s, (i, j), 0, size, col, 1, cv2.LINE_AA)

    canvas = np.full((904, 1512, 3), [31, 22, 14], dtype="u1")
    label("DepthLab   /   Moving IR scan", 24, 36, 0.85)
    label("Height disagreement within one sweep", 768, 36, 0.85)
    label(
        f"{n + m} stereo pairs    /    0.14 mm grid    /    100.8 mm square",
        24,
        68,
        0.6,
        dim,
    )
    label(
        f"Alternating 400 ms blocks    /    {n} vs {m} views    /    shared calibration",
        768,
        68,
        0.57,
        dim,
    )
    canvas[90:810, 24:744] = shade(x, y, h)[::-1, ::-1]
    canvas[90:810, 768:1488] = colors[state][::-1, ::-1]
    label("Measured surface normals", 24, 853, 0.64)
    label("Dark gaps indicate missing triangles.", 24, 880, 0.54, dim)
    for i, (k, name) in enumerate(
        [(1, "Up to 0.05 mm"), (2, "0.05 to 0.15"), (3, "Over 0.15"), (0, "No pair")]
    ):
        pos = 768 + 184 * i
        canvas[835:852, pos : pos + 17] = colors[k]
        label(f"{(state == k).mean():.1%}", pos + 26, 851, 0.6)
        label(name, pos, 879, 0.51, dim)
    with Path(output).open("xb") as out:
        out.write(cv2.imencode(".png", canvas)[1].tobytes())
    for name, m in [
        ("full", np.ones_like(x, bool)),
        ("frame region", (x > -20) & (x < 49) & (y > -34) & (y < 35)),
        ("inside", (x > -14) & (x < 44) & (y > -24) & (y < 26)),
    ]:
        print(
            name,
            "area, paired, <=50um, p50/90/95",
            m.sum(),
            valid[m].mean(),
            (e[m] <= 0.05).mean(),
            np.nanpercentile(e[m], [50, 90, 95]),
        )


if __name__ == "__main__":
    draw(*sys.argv[1:])
