"""D36.11. Find the isolated rotated dark adapter in a white surround.
No shape or physical caliper values are used for stereo or scale.
"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from physical33 import rapid, rectified
from rays32 import B
from reference3611 import chart, correct, edge, estimate, spans, world


def candidates(img):
    smooth = cv2.GaussianBlur(img, (17, 17), 3.5)
    for level in [24, 29, 19]:
        for c in cv2.findContours(
            (smooth < level).astype("u1"), cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE
        )[0]:
            rect = cv2.minAreaRect(c)
            (x, y), (w, h), _ = rect
            if not (
                120 < y < 900
                and 300 < x < 1470
                and 6500 < w * h < 24000
                and min(w, h) > 60
            ):
                continue
            score = cv2.contourArea(c) / (w * h)
            if score < 0.74:
                continue
            pts = cv2.boxPoints(rect)
            order = np.argsort(pts[:, 1])
            top, bottom = pts[order[:2]], pts[order[2:]]
            box = np.r_[top[np.argsort(top[:, 0])], bottom[np.argsort(-bottom[:, 0])]]
            if np.ptp(box[:, 0]) <= np.ptp(box[:, 1]):
                continue
            yield score, box


def locate(images):
    a, b = [list(candidates(im)) for im in images]
    pairs = []
    for qa, u in a:
        for qb, v in b:
            du = u - v
            if np.max(abs(du[:, 1])) > 15 or not 300 < du[:, 0].mean() < 520:
                continue
            score = qa + qb - 0.02 * abs(du[:, 1]).mean()
            pairs.append((score, u, v[:, 0]))
    if not pairs:
        raise ValueError("missing stereo contour")
    _, left, right = max(pairs, key=lambda x: x[0])
    return left, right


def analyze(images, centers, roi, mode="wide"):
    p, uv, pts, w = world(roi, images, centers, 0.16, mode)
    face, s, base, t = estimate(uv, pts, w)
    P = chart(p, face)
    step = (base[2] - face[2]) / np.linalg.norm(np.r_[base[:2], 1.0])
    # Reject weak plane consensus rather than updating the chart to match a prior.
    if (
        min(t[1] / t[0], s[1] / s[0]) < 0.55
        or np.linalg.norm(face[:2] - base[:2]) > 0.065
        or step <= 0
    ):
        raise ValueError("plane support")
    lines = np.array(
        [
            [
                [
                    edge(v.astype("f") / 14, i, P, j, sign, abs(uv).max(0), True)
                    for sign in (-1, 1)
                ]
                for j in range(2)
            ]
            for i, v in enumerate(images)
        ]
    )
    origins = (np.array([[0, 0, 0], [B, 0, 0]]) - P[:, 3]) @ P[:, :3]
    revised = correct(lines, origins, step)
    # Backproject verified stereo samples into this frame's surface chart.
    measured = ((pts @ p[:, :3].T + p[:, 3]) - P[:, 3]) @ P[:, :3]
    return {
        "readings": np.r_[P[:, 3], step, s, t],
        "P": P,
        "points": measured.astype("f"),
        "w": w,
        "lines": lines,
        "fixed": revised,
        "sizes": spans(revised),
    }


def run(name, out, mode="wide"):
    if mode not in ("wide", "adaptive", "split"):
        raise ValueError("unknown support")
    folder = Path(out)
    folder.mkdir(exist_ok=False)
    data, raw = rapid(name)
    centers = np.load("local/rig34.npz")["centers"]

    def process(row):
        i, im = row
        try:
            roi = locate(im)
            r = analyze(im, centers, roi, mode)
        except ValueError as e:
            print("excluded", i, e, flush=True)
            return
        with (folder / f"{i:03d}.npz").open("xb") as f:
            np.savez(f, **r, idx=i, raw=raw[i], first=roi[0], second=roi[1])
        return np.r_[i, raw[i], r["readings"], r["sizes"].ravel()]

    idx = np.flatnonzero(raw)
    with ThreadPoolExecutor(4) as pool:
        rows = list(pool.map(process, zip(idx, rectified(data, idx), strict=True)))
    if not any(r is not None for r in rows):
        raise ValueError("no valid pairs")
    a = np.stack([r for r in rows if r is not None])
    with (folder / "audit.csv").open("x") as f:
        np.savetxt(
            f,
            a,
            delimiter=",",
            header="idx,request,x,y,z,step,front,frontInliers,p50,p95,base,baseInliers,p50,p95,left_x,left_y,right_x,right_y",
        )
    print(
        "usable, planes, span counts", len(idx), len(a), np.isfinite(a[:, -4:]).sum(0)
    )
    print(
        "p10/50/90, x y z step and two spans per eye",
        np.nanpercentile(a[:, [2, 3, 4, 5, -4, -3, -2, -1]], [10, 50, 90], axis=0),
    )
    for e in np.unique(raw[idx]):
        v = a[a[:, 1] == e, 5]
        if len(v):
            print(e, len(v), np.percentile(v, [10, 50, 90]))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
