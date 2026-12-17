"""D36.11 geometry-only scoring in a measured face chart. No reference sizes."""

import sys
from pathlib import Path

import numpy as np
from audit35 import audit_mesh
from phase25 import mesh
from reference3611 import spans, surface


def align(d):
    # Rectify only a rigid in-plane transform, no stretching to consensus size.
    v = d["fixed"][:2, :, :, :2]
    if not np.isfinite(v).all():
        raise ValueError("missing contour")
    if np.max(abs(v[0, ..., 1] - v[1, ..., 1])) > 1:
        raise ValueError("inconsistent centers")
    angles = np.arctan(np.r_[-v[:, 0, :, 0], v[:, 1, :, 0]])
    a = np.median(angles)
    if np.max(abs(angles - a)) > 0.075:
        raise ValueError("inconsistent orientation")
    c, s = np.cos(a), np.sin(a)
    out = d["points"].copy()
    out[:, :2] = (out[:, :2] - v[..., 1].mean((0, 2))) @ np.array([[c, -s], [s, c]])
    return out


def grid(points, pitch=0.2, width=240):
    # One median from each occupied bin. No empty cell gets a value.
    x, y, z = points.T
    ix = np.floor(x / pitch).astype(int) + width // 2
    iy = np.floor(y / pitch).astype(int) + width // 2
    k = (ix >= 0) & (iy >= 0) & (ix < width) & (iy < width) & np.isfinite(z)
    ids = ix[k] + width * iy[k]
    order = np.lexsort((z[k], ids))
    site, start, n = np.unique(ids[order], return_index=True, return_counts=True)
    a = np.full(width * width, np.nan, "f")
    q = z[k][order]
    a[site] = 0.5 * (q[start + n // 2] + q[start + (n - 1) // 2])
    return a.reshape(width, width)


def axes(g, pitch):
    return np.meshgrid(*[(np.arange(n) + 0.5 - n // 2) * pitch for n in g.shape[::-1]])


def robust_stack(layers):
    # Every view gets at most one vote. Abstain where a second surface competes.
    a = np.stack(layers)
    count = np.isfinite(a).sum(0)
    med = np.ma.median(np.ma.masked_invalid(a), axis=0).filled(np.nan)
    keep = abs(a - med) < 0.32
    n = keep.sum(0)
    ok = (n >= max(3, int(0.10 * len(a)))) & (n >= 0.65 * count)
    z = np.where(ok, np.where(keep, a, 0).sum(0) / np.maximum(1, n), np.nan)
    return z, n


def measure(points, half):
    # Nominal ROI half extents are image or point-cloud observations, never calipers.
    edge = (abs(points[:, :2]) - half).max(1)
    w = np.ones(len(points))
    face, top = surface(points, w, edge < -2.5)
    base, bottom = surface(points, w, (edge > 2.5) & (edge < 6))
    if min(top[1] / top[0], bottom[1] / bottom[0]) < 0.55:
        raise ValueError("weak surface")
    step = (base[2] - face[2]) / np.linalg.norm(np.r_[base[:2], 1])
    if not 0.3 < step < 6 or np.linalg.norm(face[:2] - base[:2]) > 0.07:
        raise ValueError("invalid step")
    # Estimate step at a grid of independently sampled small interior patches.
    error = points[:, :2] @ base[:2] + base[2] - points[:, 2]
    height = error / np.linalg.norm(np.r_[base[:2], 1])
    cells = np.floor(points[:, :2] / 3)
    _, ix = np.unique(cells, axis=0, return_inverse=True)
    patch = []
    for i in np.unique(ix[edge < -3]):
        keep = (ix == i) & (edge < -3)
        if keep.sum() >= 15:
            patch.append(np.median(height[keep]))
    return step, np.percentile(patch, [10, 50, 90]), top, bottom, base


def crossings(points, half, step, base):
    # Along a strip, interpolate at half-height only between observed opposing
    # levels. Large gaps are recorded as unavailable, never bridged by a mesh.
    v = (points[:, :2] @ base[:2] + base[2] - points[:, 2]) / np.linalg.norm(
        np.r_[base[:2], 1]
    )
    result = []
    for axis in (0, 1):
        widths = []
        for y in np.arange(-half[1 - axis] + 3, half[1 - axis] - 3, 0.5):
            ids = np.flatnonzero(
                (abs(points[:, 1 - axis] - y) < 0.25) & (v > -0.4) & (v < step + 0.4)
            )
            ends = []
            for sign in (-1, 1):
                d = points[ids, axis] * sign
                k = np.flatnonzero(abs(d - half[axis]) < 3)
                k = k[d[k].argsort()]
                h = v[ids[k]]
                hit = np.flatnonzero((h[:-1] >= step * 0.5) & (h[1:] < step * 0.5))
                if len(hit) != 1:
                    break
                j = hit[0]
                dx = d[k[j + 1]] - d[k[j]]
                if dx > 1:
                    break
                ends.append(d[k[j]] + dx * (h[j] - step * 0.5) / (h[j] - h[j + 1]))
            if len(ends) == 2:
                widths.append(sum(ends))
        result.append(
            [
                len(widths),
                *(
                    np.percentile(widths, [10, 50, 90])
                    if len(widths) >= 5
                    else [np.nan] * 3
                ),
            ]
        )
    return np.array(result)


def score(name, points, half):
    step, patch, top, bottom, base = measure(points, half)
    cross = crossings(points, half, step, base)
    print(
        name,
        "step",
        round(step, 4),
        "patch p10/50/90",
        patch.round(4),
        "top/base p50 p95",
        top[2:].round(4),
        bottom[2:].round(4),
        "widths n p10/50/90",
        cross.round(3).ravel(),
    )
    return step, cross


def measured(g, pitch):
    return np.stack([*axes(g, pitch), g], axis=2)[np.isfinite(g)]


def run(still, sweep, out):
    dest = Path(out)
    dest.mkdir(exist_ok=False)
    for path in sorted(Path(still).glob("sd36[c-f].npz")):
        with np.load(path) as v:
            score(path.stem, v["points"], np.max(abs(v["corners"]), axis=0))
    groups = [[], []]
    size = []
    steps = []
    span = []
    for path in sorted(Path(sweep).glob("*.npz")):
        with np.load(path) as d:
            span.append([spans(d[key]) for key in ("lines", "fixed")])
            steps.append(d["readings"][3])
            try:
                points = align(d)
            except ValueError:
                continue
            group = (int(d["idx"]) // 16) % 2
            groups[group].append(grid(points))
            size.append(d["sizes"].mean(0))
    print("planes, p10/50/90", len(steps), np.percentile(steps, [10, 50, 90]))
    if not span or min(map(len, groups)) < 3:
        raise ValueError("each split needs at least three aligned pairs")
    for key, v in zip(
        ("image x", "image y", "side model x", "side model y"),
        np.stack(span).transpose(1, 3, 0, 2).reshape(4, -1, 2),
        strict=True,
    ):
        a = v[np.isfinite(v).all(1) & (abs(v[:, 0] - v[:, 1]) < 0.15)].mean(1)
        print(
            key,
            "paired optical agreement n p10/50/90",
            len(a),
            np.percentile(a, [10, 50, 90]) if len(a) else "none",
        )
    corrected = np.stack(span)[:, 1]
    joint = np.isfinite(corrected).all((1, 2)) & (
        abs(corrected[:, 0] - corrected[:, 1]) < 0.15
    ).all(1)
    print(
        "simultaneous agreement n, medians",
        joint.sum(),
        np.median(corrected[joint].mean(1), 0) if joint.any() else "none",
    )
    half = np.median(size, 0) * 0.5
    print("views per group, half ROI", list(map(len, groups)), half)
    a, b = [robust_stack(g)[0] for g in groups]
    g, n = robust_stack(groups[0] + groups[1])
    x, y = axes(g, 0.2)
    interior = (abs(x) < half[0] - 2.5) & (abs(y) < half[1] - 2.5)
    for k, s in zip(["split A", "split B", "pooled"], [a, b, g], strict=True):
        score(k, measured(s, 0.2), half)
    delta = abs(a[interior] - b[interior])
    print(
        "interior finite fraction, split p50/90, within .05 on all interior",
        np.isfinite(delta).mean(),
        np.nanpercentile(delta, [50, 90]),
        (delta <= 0.05).mean(),
    )
    with (dest / "measured.npz").open("xb") as f:
        np.savez_compressed(f, x=x, y=y, z=g, n=n, a=a, b=b, half=half)
    ply = dest / "measured.ply"
    mesh(
        {"x": x, "y": y, "z": g},
        np.isfinite(g),
        ply,
        max_step=0.38,
        label="D36.11 stereo patch in mm, no hole fill",
    )
    audit_mesh(ply)


if __name__ == "__main__":
    run(*sys.argv[1:])
