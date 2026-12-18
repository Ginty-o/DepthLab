"""Fixed-rig exposure control. Measured labels from D33. Separate scoring and fusion."""

import struct
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from maps40 import native
from physical33 import rapid, rectified
from rays32 import B
from reference3611 import estimate
from stereo38 import match
from sweep3611 import analyze, locate

LEVELS = [650, 2000, 4000]


def response(stack, ref=1):
    # Ratio of low-pass counts and residual of the projected pattern are different signals.
    v = stack.astype("f")
    low = np.stack([cv2.GaussianBlur(x, (17, 17), 3) for x in v])
    hp = v - low
    mask = (v.min(0) > 3) & (v.max(0) < 248) & (low[ref] > 10)
    if mask.sum() < 500:
        raise ValueError("insufficient common response")
    return np.array(
        [
            [
                np.median(x[mask] - low[ref][mask]),
                np.std(y[mask]) / max(1.0, np.std(hp[ref][mask])),
                (raw >= 248).mean(),
            ]
            for x, y, raw in zip(low, hp, v, strict=True)
        ]
    )


def blend(depth, weights):
    # A single weight per exposure level. Require at least two agreeing
    # measurements. Never bridge a missing ray from neighboring colors.
    good = (depth > 0) & np.isfinite(depth) & (weights > 0) & np.isfinite(weights)
    z = np.where(good, depth, 0)
    agree = good[:, None] & good[None, :] & (abs(z[:, None] - z[None, :]) <= 0.25)
    w = np.where(good, weights, 0)
    votes = (agree * w[:, None]).sum(0)
    votes[agree.sum(0) < 2] = 0
    center = np.take_along_axis(z, votes.argmax(0)[None], axis=0)
    mask = good & (abs(z - center) <= 0.25)
    w = np.where(mask, w, 0)
    return np.where(mask.sum(0) >= 2, (z * w).sum(0) / np.maximum(1.0e-8, w.sum(0)), 0)


def cloud(d, p):
    j, i = np.where(d > 0)
    cam = np.c_[(i - 768) / 1320, (j - 632) / 1320, np.ones(len(i))] * d[j, i, None]
    return (cam - p[:, 3]) @ p[:, :3]


def measure(d, p, outer):
    xyz = cloud(d, p)
    face, s, base, t = estimate(outer, xyz, np.ones(len(xyz)))
    return [
        (base[2] - face[2]) / np.linalg.norm(np.r_[base[:2], 1.0]),
        s[0],
        s[2],
        t[0],
        t[2],
    ]


def analyze_run(tag, dest):
    dest.mkdir(exist_ok=False)
    data, labels = rapid(tag, dest / "labels.csv")
    indices = np.flatnonzero(labels)
    groups = [indices[labels[indices] == v] for v in LEVELS]
    if min(map(len, groups)) < 24:
        raise ValueError("insufficient exposure support")
    # Six stereo medians per exposure. Sample across all intervals.
    n = 6
    ids = np.stack(
        [
            np.array_split(v[np.rint(np.linspace(0, len(v) - 1, 24)).astype(int)], n)
            for v in groups
        ]
    )
    selected = dict(zip(ids.ravel(), rectified(data, ids.ravel()), strict=True))

    def average(ii):
        return np.median(np.array([selected[k] for k in ii]), axis=0).astype("u1")

    avgs = np.stack([average(v) for v in ids.reshape(3, -1)])
    mids = avgs[1]
    # Only the initial contour locator sees rescaled intensity.
    for level in [0.6, 0.8, 1.0, 0.45]:
        try:
            roi = locate(tuple((x * level).astype("u1") for x in mids))
            break
        except ValueError:
            continue
    else:
        raise ValueError("no isolated adapter")
    centers = np.load("local/rig34.npz")["centers"]
    ref = analyze(mids, centers, roi)
    p = ref["P"]
    outer = (
        np.array([[-1, -1], [1, 1]])
        * np.ptp(ref["fixed"][:2, :, :, 1], axis=2).mean(0)
        * 0.5
    )
    print("pose", p, "region half spans", outer[1], flush=True)
    uv = np.array([roi[0].mean(0), [roi[1].mean(), roi[0][:, 1].mean()]])
    for eye, (u, v) in enumerate(uv.astype(int)):
        field = avgs[:, eye, v - 120 : v + 120, u - 120 : u + 120]
        print("eye", eye, "ambient change, pattern ratio, clip", response(field))
        sample = field[1].astype("f")
        win = cv2.createHanningWindow((240, 240), cv2.CV_32F)
        shifts = []
        for pair in selected.values():
            channel = pair[eye][v - 120 : v + 120, u - 120 : u + 120].astype("f")
            shifts.append(cv2.phaseCorrelate(sample.copy(), channel, win)[0])
        motion = np.linalg.norm(shifts, axis=1)
        print("phase motion p50/95/max px", np.percentile(motion, [50, 95, 100]))
        if np.percentile(motion, 95) > 0.4:
            raise ValueError("motion invalidates stationary comparison")
    for name, images in zip(LEVELS, avgs, strict=True):
        a = analyze(images, centers, roi)
        print(name, "plane method", a["readings"][3], "contour", a["sizes"], flush=True)

    def maps(pair):
        d, _ = match({"img": pair, "P": p, "axes": np.eye(3)}, B)
        z = native(pair, B, d)
        # Bound processing to an optical neighborhood, without fitting dimensions.
        u, v = uv[0].astype(int)
        if not 140 <= u < z.shape[1] - 140 or not 135 <= v < z.shape[0] - 135:
            raise ValueError("step at sensor edge")
        z[: v - 135] = 0
        z[v + 135 :] = 0
        z[:, : u - 140] = 0
        z[:, u + 140 :] = 0
        im = pair[0].astype("f")
        j, i = np.where(z > 0)
        k = np.rint(i - 1320 * B / z[j, i]).astype(int).clip(0, z.shape[1] - 1)
        left, right = im[j, i], pair[1, j, k].astype("f")
        w = np.zeros_like(z)
        w[j, i] = np.clip((np.minimum(left, right) - 3) / 14, 0, 1) * np.clip(
            (248 - np.maximum(left, right)) / 30, 0, 1
        )
        return z, w

    with ThreadPoolExecutor(4) as pool:
        results = list(pool.map(lambda x: maps(average(x)), ids.reshape(-1, 4)))
    values = np.array(results).reshape(3, n, 2, 1264, 1536)
    layers = values[:, :, 0]
    weights = values[:, :, 1]
    del results
    mixed = np.stack([blend(layers[:, i], weights[:, i]) for i in range(n)])
    for key, frames in zip(
        [*LEVELS, "confidence", "balanced"],
        [*layers, mixed, layers.transpose(1, 0, 2, 3).reshape(-1, 1264, 1536)],
        strict=True,
    ):
        t = np.array([measure(f, p, outer) for f in frames])
        print(
            key,
            "median, spread of repeated step, support",
            np.median(t, axis=0),
            np.ptp(t[:, 0]),
            flush=True,
        )
        with (dest / f"{key}.vol").open("xb") as file:
            file.write(struct.pack("<8sII", b"DLVOL040", len(frames), 2))
            for f in frames:
                file.write(p.astype("<f4").tobytes())
                file.write(f.astype("<f4").tobytes())
    common = (layers > 0).all((0, 1))
    diff = np.median(layers[:, :, common], axis=1)
    print(
        "common depth samples",
        int(common.sum()),
        "signed p10/p50/p90 vs 2000",
        np.percentile(diff - diff[1], [10, 50, 90], axis=1),
    )
    np.savez_compressed(
        dest / "region.npz", p=p, ids=ids, outer=outer, uv=uv, depth=diff
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    analyze_run(sys.argv[1], Path(sys.argv[2]))
