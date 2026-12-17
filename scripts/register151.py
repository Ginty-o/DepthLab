"""Rigid local correction of cached rectified stereo pairs. E151 study only."""

import csv
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from cloud29 import stereo
from fit29 import apply, fit, metric, pyramid, raster
from rays32 import B
from rig31 import fast, rect
from visibility151 import transform


def level(c):
    # Estimate dominant substrate pose and temporarily subtract it for relief matching.
    x, y, z = c[::7].T
    A = np.stack((x, y, np.ones_like(z)), 1).astype("d")
    r = np.random.default_rng(37)
    best = 0
    for i in range(2):
        ids = r.integers(len(A), size=(130, 3))
        a = A[ids]
        ids = ids[abs(np.linalg.det(a)) > 240]
        if not len(ids):
            continue
        trial = np.linalg.solve(A[ids], z[ids][..., None])[..., 0]
        w = (abs(A[::8] @ trial.T - z[::8, None]) < 0.36).sum(0)
        if w.max() > best:
            h = trial[w.argmax()]
            best = w.max()
    if best == 0:
        return np.eye(4)
    for tol in (0.58, 0.40, 0.31):
        ok = abs(A @ h - z) < tol
        if ok.sum() < 3:
            return np.eye(4)
        h = np.linalg.lstsq(A[ok], z[ok], rcond=None)[0]
    n = np.r_[-h[:2], 1]
    n /= np.linalg.norm(n)
    x = np.r_[1, 0, h[0]]
    x /= np.linalg.norm(x)
    a = np.eye(4)
    a[:3, :3] = [x, np.cross(n, x), n]
    a[2, 3] = -h[2] * n[2]
    return a


def signature(c):
    h = raster(c)
    v = np.isfinite(h).astype("f")

    def blur(a):
        return cv2.GaussianBlur(a, (11, 11), 1.8)

    w = blur(v)
    g = blur(np.nan_to_num(-h)) / np.maximum(w, 0.01)
    return np.clip(g - 0.22, 0, 1.75) * (w > 0.16)


def coarse(c, ref):
    adjust = level(c)
    pic = signature(apply(adjust, c))
    # Cross-correlate the raised component layout over small in-plane rotations.
    best = (-1, None)
    for degrees in [0, -5, 5, -10, 10]:
        r = cv2.getRotationMatrix2D((200.0, 200.0), degrees, 1.0)
        image = cv2.warpAffine(pic, r, (400, 400))
        score = cv2.matchTemplate(np.pad(ref, 110), image, cv2.TM_CCORR_NORMED)
        _, s, _, (u, v) = cv2.minMaxLoc(score)
        if s > best[0]:
            pose = np.eye(4)
            pose[:2, :2] = r[:2, :2]
            pose[:2, 3] = [(u - 110) * 0.2, (v - 110) * 0.2]
            best = s, pose @ adjust
    return best


def run(cache, trace, q):
    q.mkdir(exist_ok=False)
    with trace.open() as f:
        rows = list(csv.DictReader(f))
    if len(rows) != 4877:
        raise ValueError("expected E151 trace")
    rig = fast()
    axes = rect(rig)[0]
    base = np.load(cache / "cam.npy")
    if (
        abs(np.linalg.norm(rig[2]) - B) > 1e-4
        or base.shape != (4, 4)
        or not np.isfinite(base).all()
    ):
        raise ValueError("invalid rig or patch frame")

    def sample(k):
        img = np.load(cache / f"s{k}.npy")
        if img.shape != (2, 1264, 1536) or img.dtype != np.uint8:
            raise ValueError("invalid stereo sample")
        return {"P": transform(rows[k], axes), "img": img}

    def clouds(k):
        f = sample(k)
        return stereo(f, B, base)[0]

    anchor = clouds(138)
    ref = raster(anchor)
    target = list(pyramid(ref))
    pic = signature(apply(level(anchor), anchor))

    def score(c, rt):
        sub = c[::10]
        hold = np.arange(len(sub)) % 5 == 0
        t = fit(target, sub[~hold], rt)
        a = metric(ref, apply(t, sub[hold]))
        return t, a

    def attempt(k):
        c = clouds(k)
        if len(c) < 6000:
            return [k, len(c), 0, *([0] * 8)]
        conf, guess = coarse(c, pic)
        t, a = score(c, guess)
        if a[3] < 0.36 or a[1] > 0.26:
            direct, b = score(c, np.eye(4))
            if b[3] - b[1] > a[3] - a[1]:
                t, a = direct, b
        good = (
            a[0] > 0.50
            and a[1] < 0.27
            and a[2] < 1.45
            and a[3] > 0.34
            and np.linalg.norm(t[:3, 3]) < 28
            and np.trace(t[:3, :3]) > 2.85
        )
        if good:
            c, _st = stereo(sample(k), B, base @ np.linalg.inv(t))
            if len(c) >= 6000:
                step, sa = score(c, np.eye(4))
                if (
                    sa[0] > 0.5
                    and sa[1] < 0.27
                    and sa[2] < 1.45
                    and sa[3] > 0.34
                    and np.linalg.norm(step[:3, 3]) < 2
                ):
                    v = apply(step, c).astype("f")
                    np.savez(q / f"new{k}.npz", v=v, delta=step @ t)
                else:
                    good = False
            else:
                good = False
        return [k, len(c), int(good), *a, *t[:3, 3], conf]

    def refine(k, prev):
        f = sample(k)
        c, _ = stereo(f, B, base @ np.linalg.inv(prev))
        if len(c) < 6000:
            return
        start, a = score(c, np.eye(4))
        if a[3] < 0.39 or a[1] > 0.26 or a[2] > 1.4:
            _conf, guess = coarse(c, pic)
            rt, b = score(c, guess)
            if b[3] - b[1] > a[3] - a[1]:
                start, a = rt, b
        t = start @ prev
        if (
            a[0] > 0.42
            and a[1] < 0.3
            and a[2] < 1.6
            and a[3] > 0.29
            and np.linalg.norm(start[:3, 3]) < 24
            and np.trace(start[:3, :3]) > 2.85
        ):
            c, _ = stereo(f, B, base @ np.linalg.inv(t))
            if len(c) >= 6000:
                step, sa = score(c, np.eye(4))
                if (
                    sa[0] > 0.5
                    and sa[1] < 0.27
                    and sa[2] < 1.45
                    and sa[3] > 0.34
                    and np.linalg.norm(step[:3, 3]) < 2
                ):
                    v = apply(step, c).astype("f")
                    np.savez(q / f"prop{k}.npz", v=v, delta=step @ t)
                    return step @ t

    with ThreadPoolExecutor(5) as pool:
        results = []
        for v in pool.map(attempt, range(38, 4832, 20)):
            results.append(v)
            if len(results) % 40 == 0:
                print(
                    len(results),
                    "usable",
                    int(np.sum(np.array(results)[:, 2])),
                    flush=True,
                )
    np.savetxt(
        q / "refit.csv",
        results,
        delimiter=",",
        header="ordinal,points,kept,overlap,md,p90,feature,x,y,z,score",
    )

    a = np.loadtxt(q / "refit.csv", delimiter=",")
    prev = np.eye(4)
    out = []
    for row in a:
        k = int(row[0])
        if row[2]:
            prev = np.load(q / f"new{k}.npz")["delta"]
            d = prev
        else:
            d = refine(k, prev)
            if d is not None:
                prev = d
        out.append([k, int(d is not None), int(row[2]), *prev[:3, 3]])
        if len(out) % 30 == 0:
            print(len(out), np.sum(np.array(out)[-30:, 1]), prev[:3, 3], flush=True)
    np.savetxt(
        q / "prop.csv", out, delimiter=",", header="ordinal,accepted,initial,x,y,z"
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*map(Path, sys.argv[1:]))
