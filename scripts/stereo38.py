"""Stereo constraints for multi-view replay. Rectified geometry, 2x reduction."""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from links38 import links
from sweep25 import load


def match(frame, b):
    # Half scale keeps the disparity search practical. Shift by the minimum
    # disparity and pad to retain the entire overlapping field at close range.
    l, r = [
        cv2.resize(x, (768, 632), interpolation=cv2.INTER_AREA) for x in frame["img"]
    ]
    lo, span = 108, 304

    def gain(v):
        return np.clip(np.log1p(v.astype("f")) * 48, 0, 255).astype("u1")

    left, right = gain(l), gain(r)

    def solve(a, b):
        stereo = cv2.StereoSGBM_create(
            0,
            span,
            5,
            P1=160,
            P2=800,
            disp12MaxDiff=1,
            uniquenessRatio=14,
            speckleWindowSize=45,
            speckleRange=1,
        )

        def pad(img):
            return cv2.copyMakeBorder(img, 0, 0, span, 0, cv2.BORDER_CONSTANT)

        return stereo.compute(pad(a), pad(b))[:, span:].astype("f") / 16 + lo

    d = solve(left[:, lo:], right[:, :-lo])
    dr = solve(right[:, :-lo][:, ::-1], left[:, lo:][:, ::-1])[:, ::-1]
    j, i = np.indices(d.shape)
    k = i + lo - d
    u = np.clip(np.rint(k).astype(int), 0, d.shape[1] - 1)
    mask = (
        (d > lo + 1)
        & (k >= 3)
        & (abs(d - dr[j, u]) < 1.15)
        & (dr[j, u] > lo + 1)
        & (l[:, lo:] > 3)
        & (r[j, u] > 3)
        & (l[:, lo:] < 248)
        & (r[j, u] < 248)
    )
    depth = np.zeros(l.shape, "f")
    depth[:, lo:] = np.where(mask, 660 * b / d, 0)
    return depth, describe(frame, left, depth)


def describe(frame, left, depth):
    # Feature descriptors see the low-pass reflectance field. Exclude isolated depth edges.
    gray = cv2.GaussianBlur(left, (0, 0), 2.2)
    kps, desc = cv2.SIFT_create(
        nfeatures=900, contrastThreshold=0.009, sigma=2.2
    ).detectAndCompute(gray, None)
    if len(kps) < 10:
        return None
    uv = np.array([p.pt for p in kps])
    x, y = np.rint(uv).astype(int).T
    x = x.clip(0, depth.shape[1] - 1)
    y = y.clip(0, depth.shape[0] - 1)
    med = cv2.medianBlur(depth, 5)
    z = med[y, x]
    ok = (z > 155) & (z < 550) & (np.abs(z - depth[y, x]) < 1.0) & (gray[y, x] > 65)
    if ok.sum() < 8:
        return None
    _, sel = np.unique(np.round(uv[ok] / 4.0), axis=0, return_index=True)
    sel = np.sort(sel)[:420]
    pts = np.c_[(uv[ok] + 0.25 - [384, 316]) / 660, np.ones(ok.sum())] * z[ok, None]
    mat = frame["P"]
    native = (pts - mat[:, 3]) @ mat[:, :3]
    position = native @ frame["axes"].T
    d = desc[ok][sel]
    return (position[sel], np.sqrt(d / np.maximum(d.sum(1, keepdims=True), 1)))


def run(src, dst):
    from rig31 import fast, rect

    axes = rect(fast())[0]
    b, frames = load(src)
    if len(frames) < 5 or abs(b - np.linalg.norm(fast()[2])) > 0.001:
        raise ValueError("short take or different rig")
    dst.mkdir(exist_ok=False)
    seq = []
    with ThreadPoolExecutor(5) as pool:
        for i, (z, item) in enumerate(
            pool.map(
                lambda f: match({"P": f["P"], "img": f["img"], "axes": axes}, b), frames
            )
        ):
            np.save(dst / f"{i}.npy", z)
            seq.append(item)
            if i % 50 == 0:
                print(
                    i,
                    "valid pixels",
                    np.count_nonzero(z),
                    "features",
                    len(item[0]) if item else 0,
                    flush=True,
                )
        link_frames(seq, frames, dst, pool)


def link_frames(seq, frames, dst, pool, studio=None):
    pairs = [
        (i, j)
        for j in range(len(seq))
        for i in range(j)
        if j - i <= 4 or (j - i) % 19 == 0 or i % 31 == 0
    ]
    if studio:
        from features159 import associate

        good = associate(studio, seq, pairs, pool)
    else:
        good = [v for v in pool.map(lambda p: links(seq, p), pairs) if v is not None]
    e = np.vstack(good) if good else np.empty((0, 8))
    print(
        len(good), "links", len(e), "pairs", len(np.unique(e[:, :2])), "linked frames"
    )
    np.savez(dst / "links.npz", ids=frames["id"].astype(int), edges=e)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*map(Path, sys.argv[1:]))
