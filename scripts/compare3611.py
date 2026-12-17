"""Compare independent meshes by sampling only existing triangles at equal pitch."""

import sys
from pathlib import Path

import cv2
import numpy as np
from hub3611 import load
from step3611 import axes, measure, measured, score
from view3611 import label, muted

# Rounded windows for evaluation only, frozen across raw and meshed views.
WINDOW = np.array([16.0, 12.0])
INNER = np.array([13.0, 9.0])
PITCH = 0.10


def raster(v, f, pitch=PITCH, width=480):
    """Orthographic z-buffer. Projected degeneracies have zero sampled area."""
    out = np.full(width**2, np.inf)
    for k in range(0, len(f), 12000):
        tri = v[f[k : k + 12000]].astype(float)
        tri[:, :, :2] = tri[:, :, :2] / pitch + width / 2 - 0.5
        lo = np.maximum(0, np.ceil(tri[:, :, :2].min(1) - 1e-6)).astype(int)
        hi = np.minimum(width - 1, np.floor(tri[:, :, :2].max(1) + 1e-6)).astype(int)
        size = np.maximum(0, hi - lo + 1)
        n = size.prod(1)
        if n.sum() > 8000000:
            raise ValueError("projection exceeds local patch budget")
        ii = np.repeat(np.arange(len(tri)), n)
        local = np.arange(len(ii)) - (np.cumsum(n) - n)[ii]
        x = lo[ii, 0] + local % size[ii, 0]
        y = lo[ii, 1] + local // size[ii, 0]
        a, b, c = tri[:, 0], tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
        det = (b[:, 0] * c[:, 1] - b[:, 1] * c[:, 0])[ii]
        u, vv = x - a[ii, 0], y - a[ii, 1]
        safe = np.where(abs(det) > 1e-9, det, np.nan)
        p = (u * c[ii, 1] - vv * c[ii, 0]) / safe
        q = (vv * b[ii, 0] - u * b[ii, 1]) / safe
        ok = (p >= -1e-6) & (q >= -1e-6) & (p + q <= 1 + 1e-6)
        h = a[ii, 2] + p * b[ii, 2] + q * c[ii, 2]
        np.minimum.at(out, (y * width + x)[ok], h[ok])
    out[~np.isfinite(out)] = np.nan
    return out.reshape(width, width)


def heights(g):
    step, _, _, _, base = measure(measured(g, PITCH), WINDOW)
    x, y = axes(g, PITCH)
    z = (base[2] + base[0] * x + base[1] * y - g) / np.linalg.norm(np.r_[base[:2], 1])
    return z, step


def center_mask(shape, dx=0, dy=0):
    x, y = axes(np.zeros(shape), PITCH)
    return (abs(x - dx) < INNER[0]) & (abs(y - dy) < INNER[1])


def review(name, g):
    p = measured(g, PITCH)
    step, cross = score(name, p, WINDOW)
    h, _ = heights(g)
    m = center_mask(g.shape)
    # Count only the adapter surface, not a backing triangle showing through.
    top = np.isfinite(h) & (abs(h - step) < 0.5)
    changes = [
        top[center_mask(g.shape, x, y)].mean() for x in (-1, 0, 1) for y in (-1, 0, 1)
    ]
    print(
        "inner support, sensitivity, all triangles over center",
        np.round(
            [top[m].mean(), min(changes), max(changes), np.isfinite(h[m]).mean()], 5
        ),
    )
    return h, top, step, cross


def extent(h, step):
    x, y = axes(h, PITCH)
    margin = np.maximum(abs(x) - WINDOW[0], abs(y) - WINDOW[1])
    high = abs(h - step) < 0.5
    report = []
    for region in [margin < 0, (margin < 0) & (margin >= -3), margin < -3]:
        report.append(high[region].mean())
    # Require both transitions in the same sampled profile without crossing gaps.
    counts = []
    for a in [h[abs(y[:, 0]) < INNER[1]], h.T[abs(x[0]) < INNER[0]]]:
        cross = ((a[:, 1:] - step / 2) * (a[:, :-1] - step / 2)) < 0
        side = a.shape[1] // 2
        counts.append(
            int(((cross[:, :side].sum(1) == 1) & (cross[:, side:].sum(1) == 1)).sum())
        )
    print("full box, rim, core, paired crossing counts", np.round(report, 6), counts)
    return report


def panel(h):
    # The local alignment includes no resizing. Mark the evaluated area.
    a = cv2.applyColorMap(
        np.clip(44 + np.nan_to_num(h) * 76, 0, 255).astype("u1"), cv2.COLORMAP_VIRIDIS
    )
    a[~np.isfinite(h)] = (226, 228, 231)
    a = a[::-1, ::-1].copy()
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = np.rint(240 + INNER * np.array([sx, sy]) / PITCH).astype(int)
            for q in [(x - 16 * sx, y), (x, y - 16 * sy)]:
                cv2.line(a, (x, y), q, (58, 48, 31), 4)
                cv2.line(a, (x, y), q, (255, 255, 255), 2)
    return a


def run(ref, src, variant, path):
    with np.load(ref) as d:
        score("ASC samples", d["raw"], WINDOW)
        g = raster(d["v"], d["f"])
    data = [g] + [raster(*load(Path(p))) for p in [src, variant]]
    results = [
        review(n, s)
        for n, s in zip(["Hub", "DepthLab wide", "DepthLab split"], data, strict=True)
    ]
    common = center_mask(g.shape) & results[0][1] & results[1][1]
    if common.sum() < 500:
        raise ValueError("too little shared support")
    for key, (h, t, *_) in zip(("Hub", "wide", "split"), results, strict=True):
        local = common & t
        print(
            key, "common p10/50/90", local.sum(), np.percentile(h[local], [10, 50, 90])
        )
    d = results[1][0][common] - results[0][0][common]
    print(
        "shared surface, signed delta p10/50/90, abs p50/90, within .05",
        np.percentile(d, [10, 50, 90]),
        np.percentile(abs(d), [50, 90]),
        (abs(d) <= 0.05).mean(),
    )
    sheet = np.full((884, 1536, 3), 252, "u1")
    label(
        sheet,
        30,
        51,
        "SD adapter    /    Surface recovered by each mesh",
        1.01,
        thick=2,
    )
    label(
        sheet,
        30,
        91,
        "Two separate IR scans     /     48 mm fields     /     White corners mark the central 26 x 18 mm test area",
        0.65,
        muted,
    )
    for i, ((h, t, step, cross), title) in enumerate(
        zip(
            results,
            ["EXStar Hub", "DepthLab    /    Wide", "DepthLab    /    Split"],
            strict=True,
        )
    ):
        x = 30 + 498 * i
        label(sheet, x, 140, title, 0.70, thick=2)
        sheet[163:643, x : x + 480] = panel(h)
        _, rim, core = extent(h, step)
        label(sheet, x, 683, f"Center coverage    {100 * core:.2f}%", 0.64, thick=2)
        label(sheet, x, 717, f"Outer band coverage    {100 * rim:.1f}%", 0.56, muted)
        label(sheet, x, 747, f"Height above backing    {step:.3f} mm", 0.56, muted)
    cv2.line(sheet, (30, 775), (1506, 775), (210, 210, 210), 1)
    label(
        sheet,
        30,
        808,
        "Blue = backing     Green to yellow = raised surface     Gray = no triangle     /     Mesh sampling interval 0.10 mm",
        0.57,
        muted,
    )
    label(
        sheet,
        30,
        838,
        "Coverage counts samples within 0.50 mm of each fitted face. The outer band extends 3 mm beyond the center on each side.",
        0.56,
        muted,
    )
    label(
        sheet,
        30,
        866,
        "These are completeness checks. The rectangular test area includes the clipped corner and side notches.",
        0.55,
        muted,
    )
    with Path(path).open("xb") as f:
        f.write(cv2.imencode(".png", sheet)[1].tobytes())


if __name__ == "__main__":
    run(*sys.argv[1:])
