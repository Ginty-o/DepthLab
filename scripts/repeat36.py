"""Independent D33 sweep reconstruction with native evidence and depth-mode gating."""

import sys
from pathlib import Path

import cv2
import numpy as np
from bench36 import describe
from neural36 import predict
from precision35 import denoise
from scipy.ndimage import gaussian_filter, map_coordinates


def local_maps(points, base, step=0.14):
    # Splat samples into a local neighbourhood. One dominant mode per new site.
    x, y = base
    u, v, z, w = points.T
    i = np.rint((u - x[0, 0]) / step).astype("i")
    j = np.rint((v - y[0, 0]) / step).astype("i")
    k = np.rint((z + 1.8) / step).astype("i")
    safe = (
        (k >= 0) & (k < 124) & (i >= 0) & (j >= 0) & (i < x.shape[1]) & (j < x.shape[0])
    )
    hist = np.zeros((124, *x.shape), "f")
    np.add.at(hist, (k[safe], j[safe], i[safe]), w[safe])
    hist = gaussian_filter(hist, (1.22, 1.9, 1.9), mode="constant")
    index = hist.argmax(0).clip(1, len(hist) - 2)
    y, x = np.indices(index.shape)
    a, b, c = (hist[index + d, y, x] for d in (-1, 0, 1))
    shift = np.clip(0.5 * (c - a) / np.maximum(1e-6, 2 * b - a - c), -0.5, 0.5)
    for d in range(-4, 5):
        hist[(index + d).clip(0, len(hist) - 1), y, x] = 0
    h = ((index + shift) * step - 1.8).astype("f")
    distinct = (b > hist.max(0) * 1.8) & (b > 0.40)
    return np.where(distinct, h, np.nan), b


def fuse(prior, h):
    stable = abs(prior - h) < 0.135
    # New locations require a local neighbourhood of good agreement.
    count = cv2.blur(stable.astype("f"), (9, 9))
    extra = (~np.isfinite(prior)) & (count > 0.42) & np.isfinite(h)
    joint = np.where(
        extra, h, np.where(stable & (count > 0.40), 0.65 * prior + 0.35 * h, prior)
    )
    return joint, extra


def compare(d):
    for key in ["prior", "raw", "mix", "filtered", "guarded"]:
        a, b = [d[k + key] for k in "ab"]
        err = abs(a - b)
        print(
            key,
            "paired / <=.05 / p50 p90 p95",
            np.isfinite(err).mean(),
            (err <= 0.05).mean(),
            np.nanpercentile(err, [50, 90, 95]),
        )
    e = [abs(d["a" + key] - d["b" + key]) for key in ["filtered", "guarded", "raw"]]
    ok = np.isfinite(e).all(0)
    print("identical sites", ok.sum())
    for a in e:
        print((a[ok] <= 0.05).mean(), np.median(a[ok]), np.percentile(a[ok], 95))


def combine(rows, x, y, old, key):
    raw, _ = local_maps(np.concatenate(rows), (x, y))
    prior = old[key]
    joint, extra = fuse(prior, raw)
    return {
        key + "prior": prior,
        key + "filtered": old[key + "Filtered"],
        key + "raw": raw,
        key + "mix": joint,
        key + "guarded": denoise(joint),
        key + "extra": extra,
    }


def run(folder, poses, split, base, net, out, mode="cache"):
    coords = np.load(base)
    x, y = coords["x"], coords["y"]
    t = np.load(poses)
    old = np.load(split)
    groups = (t["idx"] - 36) // 16 % 4
    if not np.array_equal(t["frame_ids"], old["ids"]) or not np.array_equal(
        groups % 2, old["groups"]
    ):
        raise ValueError("frame mismatch")
    data = {}
    if mode not in ("cache", "separate"):
        raise ValueError("unknown replay")
    if mode == "separate":
        from concurrent.futures import ThreadPoolExecutor
        from dataclasses import replace

        from cloud36 import reconstruct
        from scan34 import load

        frames = list(load("hdr33m", t))
        centers = np.load("local/rig34.npz")["centers"]

        def measure(row):
            idx, p = row
            f = replace(frames[idx], pose=p)
            bounds = (
                (x.min() - 0.14, y.min() - 0.14, -15.5),
                (x.max() + 0.14, y.max() + 0.14, 1.8),
            )
            d = reconstruct(
                f, centers, bounds, adaptive=False, tilted=False, regularize=True
            )
            xyz = (d["xyz"] - p[:, 3]) @ p[:, :3]
            return np.column_stack((xyz[:, :2], -xyz[:, 2], d["w"])).astype("f")
    else:
        model = dict(np.load(net))
        expected = t["poses"] @ np.linalg.inv(np.load("local/check35align.npz")["T"])
    for k, key in enumerate("ab"):
        rows = []
        if mode == "separate":
            batch = zip(
                np.flatnonzero(groups % 2 == k), old[key + "Poses"], strict=True
            )
            with ThreadPoolExecutor(4) as pool:
                rows = list(pool.map(measure, batch))
            data.update(combine(rows, x, y, old, key))
            print("full crop", key, len(rows), sum(map(len, rows)), flush=True)
            continue
        audit = []
        check = old["ab"[1 - k] + "Filtered"]
        for idx, p in zip(
            np.flatnonzero(groups % 2 == k), old[key + "Poses"], strict=True
        ):
            g = groups[idx]
            i = (groups[:idx] == g).sum()
            with np.load(Path(folder) / f"{g + 6}-{i:03d}.npz") as d:
                if not np.array_equal(expected[idx].astype("f"), d["P"]):
                    raise ValueError("camera pose mismatch in cache")
                xyz = (d["xyz"] - p[:, 3]) @ p[:, :3]
                w = d["w"]
                pred, delta = predict(model, d["X"])
            u, v, h = xyz.T
            rows.append(np.stack([u, v, -h, w * (0.25 + 0.75 * pred)], 1))
            # The other time group's prior is evaluated only, never fused.
            hold = map_coordinates(
                check,
                [(v - y[0, 0]) / 0.14, (u - x[0, 0]) / 0.14],
                order=1,
                cval=np.nan,
            )
            audit.append(np.stack([w, pred, hold + h, delta], 1)[::8])
        w, pred, e, delta = np.concatenate(audit).T
        for label, f in [
            ("analytic", w),
            ("network", pred),
            ("hybrid", w * (0.25 + 0.75 * pred)),
        ]:
            ok = np.isfinite(e)
            keep = ok & (f >= np.quantile(f[ok], 0.3))
            print(
                key,
                label,
                "accepted, error vs opposite, with offset",
                keep.sum(),
                describe(e, keep)[2:],
                describe(e - delta, keep)[2:],
                flush=True,
            )
        data.update(combine(rows, x, y, old, key))
    compare(data)
    if mode == "separate":
        a, b = data["aguarded"], data["bguarded"]
        # Intermediate checks use the same coordinate system as the D35 gauge.
        data.update(
            x=x,
            y=y,
            a=a,
            b=b,
            counts=np.bincount(groups % 2),
            full=np.where(abs(a - b) < 0.23, 0.5 * (a + b), np.nan),
        )
    with open(out, "xb") as f:
        np.savez(f, **data)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
