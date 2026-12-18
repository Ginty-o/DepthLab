"""Rigid registration of a binary STL in scanner mm to its backing and visible step."""

import sys
from pathlib import Path

import cv2
import numpy as np
from compare3611 import center_mask, extent, panel, raster, review
from hub3611 import load


def stl(path):
    with path.open("rb") as file:
        header = file.read(84)
        count = int.from_bytes(header[80:], "little")
        if not 1 <= count <= 8000000 or path.stat().st_size != 84 + 50 * count:
            raise ValueError("expected binary STL with complete facets")
        raw = np.fromfile(
            file, dtype=[("n", "<f4", 3), ("t", "<f4", (3, 3)), ("a", "<u2")]
        )
    if not np.isfinite(raw["t"]).all():
        raise ValueError("invalid triangle")
    v, f = np.unique(raw["t"].reshape(-1, 3), axis=0, return_inverse=True)
    return v, f.reshape(-1, 3)


def local(v):
    # Assumes a dominant nearly frontal backing, scanner +Z away.
    a = np.c_[v[:, :2], np.ones(len(v))]
    mask = np.ones(len(v), bool)
    for t in [6.0, 3.0, 1.2, 0.7, 0.4, 0.4]:
        plane = np.linalg.lstsq(a[mask], v[mask, 2], rcond=None)[0]
        mask = abs(a @ plane - v[:, 2]) < t
    normal = np.r_[-plane[:2], 1.0]
    normal /= np.linalg.norm(normal)
    x = np.r_[1.0, 0.0, plane[0]]
    x /= np.linalg.norm(x)
    uv = (v - [0, 0, plane[2]]) @ np.column_stack([x, np.cross(normal, x), normal])
    if mask.mean() < 0.4:
        raise ValueError("no dominant backing")
    # Coarse ROI from the wide field height map. No nominal dimensions in fit.
    q = uv[
        (abs(uv[:, 0] - 55) < 22)
        & (abs(uv[:, 1] + 7) < 17)
        & (uv[:, 2] < -0.7)
        & (uv[:, 2] > -5),
        :2,
    ]
    if len(q) < 100:
        raise ValueError("no foreground")
    c, sizes, angle = cv2.minAreaRect(q.astype("f"))
    theta = np.deg2rad(angle - (90 if sizes[0] < sizes[1] else 0))
    x, y = np.cos(theta), np.sin(theta)
    return (uv - [*c, 0]) @ np.array([[x, -y, 0], [y, x, 0], [0, 0, 1]])


def button_scene(v):
    # E154 live comparison. Coarse location from the native depth plot.
    # Fit the annulus and isolate the foreground separately for both meshes.
    origin = [24, 36, 268]
    w = v - origin
    a = np.c_[w[:, :2], np.ones(len(v))]
    x, y, z = w.T
    base = (
        (abs(x) < 21) & (abs(y) < 20) & (abs(z) < 12) & ((abs(x) > 18) | (abs(y) > 15))
    )
    m = base.copy()
    for t in [1.5, 0.8, 0.6, 0.5]:
        plane = np.linalg.lstsq(a[m], z[m], rcond=None)[0]
        m = base & (abs(a @ plane - z) < t)
    if m.sum() < 100:
        raise ValueError("too little backing")
    normal = np.r_[-plane[:2], 1.0]
    normal /= np.linalg.norm(normal)
    x = np.r_[1.0, 0.0, plane[0]]
    x /= np.linalg.norm(x)
    uv = (w - [0, 0, plane[2]]) @ np.column_stack([x, np.cross(normal, x), normal])
    u, v, h = uv.T
    q = uv[(abs(u) < 18.5) & (abs(v) < 14.5) & (h < -0.85) & (h > -4), :2]
    if len(q) < 100:
        raise ValueError("foreground absent")
    center, size, angle = cv2.minAreaRect(q.astype("f"))
    print("pose", plane, "rect", center, size, angle)
    a = np.deg2rad((angle - (90 if size[0] < size[1] else 0) + 90) % 180 - 90)
    c, s = np.cos(a), np.sin(a)
    return (uv - [*center, 0]) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def shifted(g):
    from compare3611 import PITCH, WINDOW
    from step3611 import measure, measured

    p = measured(g, PITCH)
    steps = []
    for i in (-1, 0, 1):
        for j in (-1, 0, 1):
            try:
                steps.append(measure(p - [i, j, 0], WINDOW)[0])
            except ValueError:
                continue
    if not steps:
        raise ValueError("no valid step")
    print(
        "shifted planes n and min/median/max",
        len(steps),
        np.percentile(steps, [0, 50, 100]),
    )


def run(src, folder, output, take=None):
    v, f = stl(src)
    print("Hub vertices and triangles", len(v), len(f))
    data = [("EXStar Hub", raster(local(v), f))]
    if take:
        for name, path in [
            ("Standard", take.with_suffix(".ply")),
            ("Full detail", take.with_suffix(".detail") / "scene.ply"),
        ]:
            verts, faces = load(path)
            data.append((name, raster(button_scene(verts), faces)))
    else:
        for key in ["650", "2000", "4000", "balanced", "confidence"]:
            data.append((key, raster(*load(folder / (key + ".ply")))))
    panes = []
    for name, g in data:
        h, top, step, _ = review(name, g)
        extent(h, step)
        mask = center_mask(g.shape)
        heights = h[top & mask]
        print("top p10/50/90", np.percentile(heights, [10, 50, 90]))
        if take:
            shifted(g)
        if take or name in ("EXStar Hub", "650", "4000", "balanced"):
            a = panel(h)
            img = cv2.copyMakeBorder(
                a, 76, 8, 6, 6, cv2.BORDER_CONSTANT, value=(36, 28, 20)
            )
            for i, text in enumerate(
                [
                    name if name == "EXStar Hub" else "DepthLab / " + name,
                    f"{step:.3f} mm   |   {top[mask].mean():.2%} supported",
                ]
            ):
                cv2.putText(
                    img,
                    text,
                    (19, 32 + i * 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.76 if not i else 0.55,
                    (245, 235, 215),
                    1,
                    cv2.LINE_AA,
                )
            panes.append(img)
    if not cv2.imwrite(
        str(output),
        np.hstack(panes)
        if take
        else np.vstack((np.hstack(panes[:2]), np.hstack(panes[2:]))),
    ):
        raise ValueError("output failed")


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
