"""Continuous multi-view stereo update around the D35 independently registered splits."""

import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace

import cv2
import numpy as np
from patch34 import project, visibility, zbuffer
from precision35 import denoise
from rays32 import F
from scan34 import load
from stereo36 import texture


def terms(f, x, y, h, centers):
    # Positive h points out of the patch. Evaluate symmetric small depth offsets
    # in both cameras rather than freezing the intensity from one eye.
    z = np.nan_to_num(h)
    q = np.stack([a * x + b * y - c * z + d for a, b, c, d in f.pose]).astype("f")
    uv = project(q, f.principal)
    surf = np.where(np.isfinite(h), q[2], np.nan)
    maps = [
        zbuffer(u, v, surf, im.shape) for (u, v), im in zip(uv, f.images, strict=True)
    ]
    w = visibility(maps, uv, q[2])
    shade = np.zeros_like(w)
    for a, b, c in np.asarray(centers, "f"):
        d = q[2] - c
        u = (q[0] - a) * F / d + 768
        v = (q[1] - b) * F / d + 632
        buf = zbuffer(u, v, surf - c, (1264, 1536))
        near = cv2.remap(buf, u, v, cv2.INTER_NEAREST, borderValue=1e6)
        shade += 0.5 * (near < d - 0.55)
    w *= 1 - 0.70 * shade
    step = 0.12
    coords = [
        project(q - f.pose[:, 2, None, None] * i, f.principal) for i in [-step, step]
    ]
    values = []
    for j, im in enumerate(f.images):
        z, c = texture(im)
        center = cv2.remap(z, *uv[j], cv2.INTER_CUBIC)
        low, high = [cv2.remap(z, *s[j], cv2.INTER_CUBIC) for s in coords]
        values.append((center, (high - low) / (2 * step)))
        signal = (
            np.clip((im.astype("f") - 2) / 9, 0, 1)
            * np.clip((248 - im.astype("f")) / 28, 0, 1)
            * np.clip(c / 0.15, 0, 1)
        )
        w *= cv2.remap(signal, *uv[j], cv2.INTER_LINEAR)
    r = values[0][0] - values[1][0]
    J = values[0][1] - values[1][1]
    w /= 1 + (r / 0.8) ** 2
    w *= np.isfinite(h)
    return np.stack([-w * r * J, w * J * J, w])


def adjust(h, acc):
    # Share a correction across neighbouring tangents only inside a continuous
    # surface. The seed may be inclined. Smoothness applies to the increment.
    rhs, diag, w = acc
    valid = np.isfinite(h)

    def update(sigma):
        a, b = [cv2.GaussianBlur(v, (0, 0), sigma) for v in (rhs, diag)]
        return np.clip(a / np.maximum(8, b), -0.09, 0.09)

    small, wide = update(1.35), update(3.4)
    kernel = np.ones((9, 9), "u1")
    span = cv2.dilate(np.nan_to_num(h, nan=-999), kernel) - cv2.erode(
        np.nan_to_num(h, nan=999), kernel
    )
    alpha = np.clip((0.35 - span) / 0.23, 0, 1)
    support = valid & (w > 4) & (diag > 2)
    return np.where(support, small + alpha * (wide - small), 0)


def run(prior, split, base, rig, out):
    with np.load(prior) as poses, np.load(split) as f:
        if not np.array_equal(poses["frame_ids"], f["ids"]):
            raise ValueError("split mismatch")
        rows = list(load("hdr33m", poses))
        ids = f["groups"]
        data = dict(f)
    with np.load(base) as d:
        x, y = d["x"], d["y"]
    centers = np.load(rig)["centers"]
    saved = {}
    for k, key in enumerate("ab"):
        group = [row for idx, row in zip(ids, rows, strict=True) if idx == k]
        selected = [
            replace(row, pose=P)
            for row, P in zip(group, data[key + "Poses"], strict=True)
        ]
        h = data[key]

        def partial(chunk, h=h):
            acc = np.zeros((3, *x.shape), "f")
            for frame in chunk:
                acc += terms(frame, x, y, h, centers)
            return acc

        with ThreadPoolExecutor(4) as pool:
            acc = sum(pool.map(partial, [selected[i::4] for i in range(4)]))
        delta = adjust(h, acc)
        print(
            key,
            len(group),
            "update fraction, p50/95",
            np.mean(delta != 0),
            np.percentile(abs(delta), [50, 95]),
            flush=True,
        )
        saved[key] = h + delta
        saved[key + "Filtered"] = denoise(h + delta)
        saved[key + "Delta"] = delta
        saved[key + "Weight"] = acc[2]
    for name, a in [("D35", data), ("D36", saved)]:
        for suffix in ["", "Filtered"]:
            e = abs(a["a" + suffix] - a["b" + suffix])
            print(
                name,
                suffix,
                "overlap, full <=.05,p50/90/95",
                np.isfinite(e).mean(),
                (e <= 0.05).mean(),
                np.nanpercentile(e, [50, 90, 95]),
            )
    with open(out, "xb") as f:
        np.savez(f, **saved)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
