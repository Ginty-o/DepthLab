"""Register a moving D33 bracket via a measured backing plane and in-plane image tracks."""

import sys

import cv2
import numpy as np
from hdr33 import fuse
from physical33 import pair, rapid, rectified
from plane32 import fit_plane
from rays32 import B, F


def support(imgs):
    p, m = fit_plane(*(im.astype("f") for im in imgs))
    if m[:, 4].sum() < 100:
        raise ValueError("insufficient support plane")
    direction = np.r_[p[:2] * F, p[2]]
    n = direction / np.linalg.norm(direction)
    v = np.cross(n, [1, 0, 0])
    v /= np.linalg.norm(v)
    q = np.array([0.18, -0.19, 1.0])
    return np.column_stack(
        (np.cross(v, n), v, n, q * (B * F / (q @ direction)))
    ).astype("f")


def flatten(imgs, p):
    y, x = np.mgrid[-500:500, -660:660].astype("f") * 0.21
    u, v, w = (a * x + b * y + t for a, b, c, t in p)
    # Use large scale surface texture, never attempt to follow projected speckle.
    for k, im in enumerate(imgs):
        a = cv2.remap(im, (u - k * B) * F / w + 768, v * F / w + 632, cv2.INTER_LINEAR)
        coarse = cv2.GaussianBlur(np.log1p(a.astype("f")), (0, 0), 3)
        yield np.clip(coarse * 44, 0, 255).astype("u1")


def tracks(src, dst):
    detector = cv2.SIFT_create(nfeatures=550, contrastThreshold=0.017)
    a, f = detector.detectAndCompute(src, None)
    b, g = detector.detectAndCompute(dst, None)
    if f is None or g is None or len(g) < 2:
        raise ValueError("no texture")
    pts = [
        (a[m.queryIdx].pt, b[m.trainIdx].pt)
        for m, n in cv2.BFMatcher().knnMatch(f, g, k=2)
        if m.distance < 0.77 * n.distance
    ]
    if len(pts) < 8:
        raise ValueError("texture lost")
    q, r = np.array(pts).transpose(1, 0, 2)
    keep = (abs(q - [660, 500]) < [550, 390]).all(1) & (
        abs(r - [660, 500]) < [550, 390]
    ).all(1)
    return (np.stack([q[keep], r[keep]], 1) - [660, 500]) * 0.21


def align(flat0, flat):
    a, b = [tracks(u, v) for u, v in zip(flat0, flat, strict=True)]
    pts = np.concatenate([a, b])
    if len(pts) < 10:
        raise ValueError("too few eligible tracks")
    x, y = pts.transpose(1, 0, 2)
    _, ok = cv2.estimateAffinePartial2D(x.copy(), y.copy(), ransacReprojThreshold=0.9)
    if ok is None:
        raise ValueError("in-plane lock lost")
    ok = ok.ravel() > 0
    for tol in (0.7, 0.45, 0.36):
        if ok.sum() < 10:
            raise ValueError("in-plane lock lost")
        c, d = x[ok].mean(0), y[ok].mean(0)
        u, _s, v = np.linalg.svd((y[ok] - d).T @ (x[ok] - c))
        R = u @ v
        t = d - R @ c
        err = np.linalg.norm(x @ R.T + t - y, axis=1)
        ok = err < tol
    if np.linalg.det(R) < 0 or min(ok[: len(a)].sum(), ok[len(a) :].sum()) < 4:
        raise ValueError("insufficient binocular texture")
    T = np.eye(4, dtype="f")
    T[:2, :2] = R
    T[:2, 3] = t
    return T, ok.sum(), np.median(err[ok])


def poses(name, idx, base=92):
    cv2.setRNGSeed(33)
    data, raw = rapid(name)
    anchor = next(rectified(data, [base]))
    flat0 = list(flatten(anchor, support(anchor)))
    out = []
    for i, imgs in zip(idx, rectified(data, idx), strict=True):
        if not raw[i]:
            raise ValueError("unverified pair")
        p = support(imgs)
        T, n, e = align(flat0, list(flatten(imgs, p)))
        print(i, raw[i], n, round(e, 3), T[:2, 3].round(2), flush=True)
        out.append(pair(data, i, raw[i], imgs, p @ T))
    return out


def test(name, path):
    ids = [
        44,
        49,
        58,
        63,
        74,
        79,
        90,
        95,
        106,
        111,
        122,
        127,
        138,
        143,
        154,
        159,
        170,
        175,
    ]
    views = poses(name, ids)
    y, x = np.mgrid[-39:34:0.25, -41:32:0.25].astype("f")
    levels = np.arange(-14, 2, 0.2, dtype="f")
    results = {}
    for key, rows in [
        ("mixed", views),
        ("reference", [v for v in views if v.raw == 2000]),
        ("equal", views[2:12]),
    ]:
        a, b = (fuse(rows[k::2], x, y, levels, None)[0] for k in (0, 1))
        results[key] = np.stack([a, b])
        err = abs(a - b)
        print(
            key,
            "paired coverage, p50 p90 p95 mm and full crop repeat <=50um",
            np.isfinite(err).mean(),
            np.nanpercentile(err, [50, 90, 95]),
            (err <= 0.05).mean(),
            flush=True,
        )
    with open(path, "xb") as f:
        np.savez(
            f,
            x=x,
            y=y,
            poses=[v.pose for v in views],
            idx=ids,
            source=name,
            frame_ids=[v.frame for v in views],
            **results,
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    test(*sys.argv[1:])
