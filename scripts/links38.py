"""Metric links from synchronized texture and stereo rays. No reference models."""

import csv
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def load_trace(path):
    with path.open() as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    return rows


def matrix(row):
    a = np.array([float(row[k]) for k in ("tx", "ty", "tz", "qx", "qy", "qz", "qw")])
    r = Rotation.from_quat(a[3:]).as_matrix()
    return r, a[:3]


def features(folder, item, poses, raw=False):
    key = int(item["color"])
    image = np.fromfile(folder / f"{key}.nv12", dtype="u1", count=1920 * 1200).reshape(
        1200, 1920
    )
    rays = np.fromfile(folder / f"{key}.xyz", dtype="<f4").reshape(-1, 6)
    row = poses[(int(item["id"]), int(item["tick"]))]
    if row["status"] != "ok" or abs(int(item["dt"])) > 25:
        return None
    r, t = matrix(row)
    valid = (rays[:, 4] > 115) & (rays[:, 4] < 550) & (rays[:, 5] > 0.73)
    pts = rays[valid].astype(float)
    if len(pts) < 1800:
        return None
    # SIFT in the original sensor orientation. RootSIFT reduces contrast sensitivity.
    detector = cv2.SIFT_create(nfeatures=1120, contrastThreshold=0.024)
    kp, desc = detector.detectAndCompute(image, None)
    if len(kp) < 16:
        return None
    uv = np.array([k.pt for k in kp])
    dist, idx = cKDTree(pts[:, :2]).query(uv, k=12, distance_upper_bound=8.0)
    good = np.isfinite(dist[:, -1]) & (dist[:, 0] < 3.5)
    if good.sum() < 10:
        return None
    patch = pts[idx[good]]
    delta = patch[:, :, :2] - uv[good, None]
    mat = np.concatenate((delta, np.ones_like(delta[:, :, :1])), 2)
    a = np.linalg.pinv(mat)
    fit = a @ patch[:, :, 2:5]
    rms = np.sqrt(np.mean((mat @ fit - patch[:, :, 2:5]) ** 2, axis=(1, 2)))
    stable = (
        (rms < 0.28)
        & (np.ptp(patch[:, :, 4], axis=1) < 6)
        & (np.linalg.norm(fit[:, :2], axis=(1, 2)) < 1.5)
    )
    # Deduplicate locations so different orientations of one keypoint cannot dominate.
    _, unique = np.unique(np.round(uv[good][stable] / 5), axis=0, return_index=True)
    take = np.sort(unique)[:480]
    if len(take) < 10:
        return None
    xyz = fit[stable, 2][take] @ r.T + t
    d = desc[good][stable][take]
    return xyz, d if raw else np.sqrt(d / np.maximum(d.sum(1, keepdims=True), 1))


def rigid(a, b):
    x = a.mean(-2, keepdims=True)
    y = b.mean(-2, keepdims=True)
    u, _, v = np.linalg.svd(np.swapaxes(a - x, -2, -1) @ (b - y))
    v[..., -1, :] *= np.sign(np.linalg.det(u @ v))[..., None]
    r = u @ v
    return r, y - x @ r


def check(a, b, seed):
    if len(a) < 7:
        return
    ids = np.random.default_rng(seed).integers(len(a), size=(96, 3))
    r, t = rigid(b[ids], a[ids])
    err = np.linalg.norm(b @ r + t - a, axis=2)
    ok = err[(err < 1.6).sum(1).argmax()] < 1.6
    for cutoff in [1.25, 1.0]:
        if ok.sum() < 6:
            return
        r, t = rigid(b[ok], a[ok])
        ok = np.linalg.norm(b @ r + t - a, axis=1) < cutoff
    if ok.sum() < 7 or ok.sum() < 0.38 * len(ok) or np.trace(r) < 2.85:
        return
    scale = np.linalg.svd(a[ok] - a[ok].mean(0), compute_uv=False) / np.sqrt(ok.sum())
    if scale[1] < 5 or scale[0] < 13:
        return
    return ok


def links(seq, pair):
    i, j = pair
    if seq[i] is None or seq[j] is None:
        return None
    a, da = seq[i]
    b, db = seq[j]
    if min(len(a), len(b)) < 7:
        return None
    # Exact mutual nearest neighbor with a two-sided ratio test.
    similarity = da @ db.T
    jj = similarity.argmax(1)
    ii = similarity.argmax(0)
    row = np.arange(len(jj))
    cost = 1 - similarity[row, jj]
    second = 1 - np.partition(similarity, -2, axis=0)[-2]
    similarity[row, jj] = -1
    ok = (
        (ii[jj] == row)
        & (cost < 0.72 * (1 - similarity.max(1)))
        & (cost < 0.72 * second[jj])
        & (cost < 0.16)
    )
    src = a[ok]
    dst = b[jj[ok]]
    mask = check(src, dst, i * 104729 + j)
    if mask is None:
        return None
    return np.column_stack(
        (np.repeat(i, mask.sum()), np.repeat(j, mask.sum()), src[mask], dst[mask])
    )


def run(folder, trace, out, *, workers=5, studio=None):
    rows = load_trace(trace)
    poses = {(int(r["id"]), int(r["tick"])): r for r in rows}
    items = load_trace(folder / "frames.csv")
    ids = np.array([int(r["id"]) for r in items])
    if len(ids) < 5 or np.any(np.diff(ids) <= 0):
        raise ValueError("expected ordered synchronized frames")
    with ThreadPoolExecutor(workers) as pool:
        seq = list(
            pool.map(lambda r: features(folder, r, poses, studio is not None), items)
        )
        print(
            "views",
            len(seq),
            "feature quartiles",
            np.percentile([len(a[0]) if a else 0 for a in seq], [0, 25, 50, 75, 100]),
            flush=True,
        )
        pairs = [
            (i, j)
            for j in range(len(seq))
            for i in range(j)
            if j - i <= 5 or (j - i) % 6 == 0 or i % 11 == 0
        ]
        if studio:
            from features159 import associate

            result = associate(studio, seq, pairs, pool)
        else:
            result = [
                v for v in pool.map(lambda p: links(seq, p), pairs) if v is not None
            ]
    if not result:
        raise ValueError("insufficient visual overlap")
    edges = np.vstack(result)
    print(
        "links",
        len(result),
        "landmarks",
        len(edges),
        "linked nodes",
        len(np.unique(edges[:, :2])),
    )
    with out.open("xb") as f:
        np.savez(f, ids=ids, edges=edges)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*map(Path, sys.argv[1:]))
