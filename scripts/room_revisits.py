"""E198 independent full-profile Room revisit check, offline after DLFR validation.
Use a baseline probe dump for all variants. No dependency in the app.
"""

import argparse
import csv
import struct
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree


def rays(path):
    with path.open("rb") as h:
        while b := h.read(8):
            i, n = struct.unpack("<II", b)
            if n > 768 * 632:
                raise ValueError("bad probe count")
            yield i, np.frombuffer(h.read(20 * n), "<f4").reshape(n, 5)


def images(take, indices):
    with take.open("rb") as h:
        if h.read(8) != b"DLFR0002":
            raise ValueError("unexpected take")
        buf = bytearray()
        while q := h.read(22):
            _, k, _, _, n = struct.unpack("<BBQQI", q)
            if n > 64 * 1024**2:
                raise ValueError("chunk size")
            v = h.read(n)
            if len(h.read(8)) != 8:
                raise ValueError("truncated take")
            if k != 1:
                continue
            buf.extend(v)
            while len(buf) >= 64:
                kind, _, identity, n, _ = struct.unpack_from(">BBIII", buf, 2)
                if n < 4 or n > 8388608:
                    raise ValueError("frame size")
                if len(buf) < 64 + n:
                    break
                if kind == 7 and identity in indices:
                    image = cv2.imdecode(
                        np.frombuffer(bytes(buf[64 : 60 + n]), np.uint8), 0
                    )
                    if image is None or image.shape != (800, 1280):
                        raise ValueError("full Wi-Fi RGB expected")
                    yield indices[identity], image
                del buf[: 64 + n]


def extract(take, probe, rows):
    d = {i: p for i, p in rays(probe) if len(p) >= 2500}
    indices = {
        int(r["texture_id"]): i
        for i, r in enumerate(rows)
        if r["texture_id"] and i in d
    }
    si = cv2.SIFT_create(nfeatures=1300, contrastThreshold=0.014)
    out = {}
    for i, im in images(take, indices):
        if i not in d:
            continue
        kp, desc = si.detectAndCompute(cv2.convertScaleAbs(im, alpha=2.2), None)
        if len(kp) < 15:
            continue
        pq = d[i]
        dist, idx = cKDTree(pq[:, :2]).query(
            np.array([k.pt for k in kp]) * 1.5 + 0.25, k=6
        )
        good = (dist[:, 0] < 8) & (dist[:, 5] < 19) & (np.ptp(pq[idx, 4], axis=1) < 65)
        sel = np.where(good)[0][:420]
        if len(sel) < 14:
            continue
        pt = np.median(pq[idx[sel], 2:], axis=1)
        de = desc[sel]
        out[str(i)] = np.c_[
            pt, np.sqrt(de / np.maximum(1, de.sum(axis=1, keepdims=True)))
        ]

    return out


def fit(p, q):
    rng = np.random.default_rng(41)
    idx = rng.integers(0, len(p), (128, 3))
    a, b = p[idx], q[idx]
    u, _, v = np.linalg.svd(
        (a - a.mean(1, keepdims=True)).transpose(0, 2, 1)
        @ (b - b.mean(1, keepdims=True))
    )
    r = v.transpose(0, 2, 1) @ u.transpose(0, 2, 1)
    v[:, 2, :] *= np.sign(np.linalg.det(r))[:, None]
    r = v.transpose(0, 2, 1) @ u.transpose(0, 2, 1)
    t = b.mean(1) - np.einsum("ijk,ik->ij", r, a.mean(1))
    d = np.linalg.norm(p @ r.transpose(0, 2, 1) + t[:, None, :] - q, axis=2)
    mask = d < 38
    g = mask[mask.sum(1).argmax()]
    if sum(g) < max(10, 0.6 * len(p)):
        return
    if np.linalg.svd(p[g] - p[g].mean(0), compute_uv=False)[1] < 200:
        return
    return np.c_[p[g], q[g]]


def pairs(ff):
    d = {int(k): ff[k] for k in ff}
    b = cv2.BFMatcher()
    out = {}
    for i, a in d.items():
        for j, c in d.items():
            if j - i < 110:
                continue
            m = b.knnMatch(a[:, 3:].copy(), c[:, 3:].copy(), k=2)
            good = [
                x for x, y in m if x.distance < 0.72 * y.distance and x.distance < 0.52
            ]
            if len(good) < 10:
                continue
            m = b.knnMatch(c[:, 3:].copy(), a[:, 3:].copy(), k=2)
            good = [
                x
                for x in good
                if m[x.trainIdx][0].trainIdx == x.queryIdx
                and m[x.trainIdx][0].distance < 0.78 * m[x.trainIdx][1].distance
            ]
            if len(good) < 10:
                continue
            y = fit(
                a[[x.queryIdx for x in good], :3], c[[x.trainIdx for x in good], :3]
            )
            if y is not None:
                out[f"{i}_{j}"] = y
    print("landmarks", len(out), sum(map(len, out.values())))
    return out


def poses(rows):
    out = []
    for x in rows:
        if not x["tx"]:
            out.append(None)
            continue
        a, b, c, w = [float(x[k]) for k in ("qx", "qy", "qz", "qw")]
        r = np.array([[0, -c, b], [c, 0, -a], [-b, a, 0]])
        out.append(
            (
                np.eye(3) + 2 * r @ (r + np.eye(3) * w),
                np.array([float(x[k]) for k in ("tx", "ty", "tz")]),
            )
        )
    return out


def score(p, q, s):
    if not p or not q:
        return
    return np.median(
        np.linalg.norm(s[:, :3] @ p[0].T + p[1] - s[:, 3:] @ q[0].T - q[1], axis=1)
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("before", type=Path)
    parser.add_argument("after", type=Path)
    parser.add_argument("matches", type=Path, help="Private NPZ for this take only")
    parser.add_argument("--take", type=Path)
    parser.add_argument("--probes", type=Path)
    opt = parser.parse_args()
    cv2.setNumThreads(4)
    with opt.before.open() as b, opt.after.open() as a:
        rows = [list(csv.DictReader(h)) for h in (b, a)]
    if len(rows[0]) != len(rows[1]) or any(
        (u["id"], u["tick"]) != (v["id"], v["tick"]) for u, v in zip(*rows)
    ):
        raise ValueError("pose rows do not refer to the same frame sequence")
    ticks = np.array([int(x["tick"]) for x in rows[0]], dtype=np.uint32)
    if opt.take and opt.probes:
        landmarks = pairs(extract(opt.take, opt.probes, rows[0]))
        with opt.matches.open("xb") as h:
            np.savez(h, ticks=ticks, **landmarks)
    traj = [poses(r) for r in rows]
    scores = []
    with np.load(opt.matches, allow_pickle=False) as ar:
        if not np.array_equal(ar["ticks"], ticks):
            raise ValueError("wrong take")
        for key in ar:
            if key == "ticks":
                continue
            i, j = map(int, key.split("_"))
            s = ar[key]
            scores.append([score(t[i], t[j], s) for t in traj])
    z = np.array(scores, float)
    if not len(scores):
        raise ValueError("no independently matched pairs")
    for tag, subset in [("available", z), ("common", z[np.isfinite(z).all(1)])]:
        for label, values in zip(("before", "after"), subset.T):
            v = values[np.isfinite(values)]
            if len(v):
                print(
                    tag,
                    label,
                    len(v),
                    "median / p90 / worst mm",
                    np.round(np.percentile(v, [50, 90, 100]), 2),
                    "over 100 mm",
                    sum(v > 100),
                )


if __name__ == "__main__":
    main()
