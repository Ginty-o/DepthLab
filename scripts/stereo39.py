"""Adaptive stereo and local photometric subpixel refinement. Disparities in pixels."""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from sweep25 import load


def refine(l, r, seed, sharp):
    """Trust a local quadratic step only at a well-conditioned match minimum."""
    j, i = np.indices(seed.shape, dtype="f")
    a = np.log1p(l.astype("f"))
    b = np.log1p(r.astype("f"))

    def mean(x):
        return np.where(sharp, cv2.blur(x, (3, 3)), cv2.blur(x, (5, 5)))

    ma = mean(a)
    va = np.maximum(0, mean(a * a) - ma**2)

    def cost(dx):
        t = cv2.remap(b, i - seed - dx, j, cv2.INTER_LINEAR)
        mt = mean(t)
        cov = mean(a * t) - ma * mt
        norm = np.sqrt(va * np.maximum(0, mean(t * t) - mt**2) + 0.000002)
        return 1.0 - cov / norm

    step = 0.625
    lo, c, hi = cost(-step), cost(0.0), cost(step)
    curvature = lo + hi - 2 * c
    correction = 0.5 * step * (lo - hi) / np.maximum(curvature, 0.01)
    ok = (
        (seed > 0)
        & (i - seed > 2)
        & (c < 0.30)
        & (va > 0.0009)
        & (curvature > 0.045)
        & (abs(correction) < 0.5)
    )
    # Lower gain near occlusions. Do not seed a missing match.
    return np.where(
        ok, seed + correction * np.where(sharp, 0.45, 0.75).astype("f"), seed
    ), ok


def choose(wide, small, back, edge):
    j, i = np.indices(wide.shape)

    def check(d):
        k = np.rint(i - d).astype(int)
        return (
            (d > 0) & (k >= 2) & (abs(back[j, k.clip(0, back.shape[1] - 1)] - d) < 0.8)
        )

    n = check(small)
    w = check(wide)
    local = cv2.medianBlur(wide, 5)
    variation = cv2.dilate(local, np.ones((5, 5), "u1")) - cv2.erode(
        local, np.ones((5, 5), "u1")
    )
    # A color edge can only request the smaller support where disparity
    # also varies. Never create a depth or extrapolate from intensity.
    sharp = (variation > 1.05) | ((edge > 0.34) & (variation > 0.40))
    narrow = n & (sharp | ~w)
    return np.where(narrow, small, np.where(w, wide, 0)), narrow


def compute(images, p, b, color):
    corners = np.array(list(np.ndindex(2, 2, 2))) * [80, 80, 13] - [40, 40, 9]
    u, v, z = (corners @ p[:, :3].T + p[:, 3]).T
    if z.min() < 85:
        raise ValueError("surface too close")
    x0, x1 = np.clip(
        [min(u * 1320 / z) + 753, max(u * 1320 / z) + 783], 0, 1536
    ).astype(int)
    y0, y1 = np.clip(
        [min(v * 1320 / z) + 620, max(v * 1320 / z) + 644], 0, 1264
    ).astype(int)
    lo = int(b * 1320 / max(z)) - 4
    span = int(np.ceil((b * 1320 / min(z) - lo + 4) / 16)) * 16
    start = max(lo, x0 - span - 8)
    if x1 - start <= span + 8 or y1 - y0 < 10:
        raise ValueError("no overlap")
    l = images[0, y0:y1, start:x1]
    r = images[1, y0:y1, start - lo : x1 - lo]

    def match(left, right, thin):
        alg = cv2.StereoSGBM_create(
            0,
            span,
            3 if thin else 5,
            P1=54 if thin else 160,
            P2=240 if thin else 800,
            disp12MaxDiff=1,
            uniquenessRatio=12 if thin else 10,
            speckleWindowSize=16 if thin else 35,
            speckleRange=1,
        )
        return alg.compute(left, right).astype("f") / 16

    wide = match(l, r, False)
    small = match(l, r, True)
    back = match(r[:, ::-1], l[:, ::-1], True)[:, ::-1]
    j, i = np.indices(l.shape, dtype="f")
    rays = np.stack(
        ((i + start - 768) / 1320, (j + y0 - 632) / 1320, np.ones_like(i)), -1
    )
    xyz = (rays * (b * 1320 / (lo + np.maximum(0, wide)))[..., None] - p[:, 3]) @ p[
        :, :3
    ]
    uv = ((xyz[:, :, :2] + 36) * 10 - 0.5).astype("f")
    cue = cv2.remap(color, uv, None, cv2.INTER_LINEAR)
    seed, sharp = choose(wide, small, back, cue)
    d, ok = refine(l, r, seed, sharp)
    cols = np.rint(i - d).astype(int).clip(0, l.shape[1] - 1)
    rr = r[j.astype(int), cols]
    m = (d > 0) & (l > 3) & (l < 248) & (rr > 3) & (rr < 248)
    xyz = (rays[m] * (b * 1320 / (lo + d[m]))[:, None] - p[:, 3]) @ p[:, :3]
    keep = (abs(xyz[:, :2]) < 39).all(1) & (xyz[:, 2] > -7) & (xyz[:, 2] < 2)
    return xyz[keep].astype("f"), [
        m.sum(),
        (ok & m).sum(),
        (sharp & m).sum(),
        ((cue > 0.34) & sharp & m).sum(),
    ]


def run(src, patch, cues, out):
    b, frames = load(src)
    with np.load(patch / "patch.npz") as f:
        ids = f["ids"]
        valid = f["valid"]
        mat = f["P"]
        base = f["base"]
    if not np.array_equal(frames["id"], ids):
        raise ValueError("wrong recording")
    out.mkdir(exist_ok=False)
    color = np.load(cues)
    chosen = np.flatnonzero(valid)

    def extract(k):
        v, counts = compute(frames[k]["img"], mat[k], b, color)
        if len(v) > 8000:
            np.save(out / f"v{k}.npy", v)
        return [len(v), *counts]

    with ThreadPoolExecutor(5) as pool:
        info = np.array(list(pool.map(extract, chosen)))
    valid[chosen] = info[:, 0] > 8000
    print(
        "views",
        valid.sum(),
        "points, candidate, refined, narrow, near color",
        info.sum(0),
        flush=True,
    )
    np.savez(out / "patch.npz", valid=valid, ids=ids, P=mat, base=base, info=info)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*map(Path, sys.argv[1:]))
