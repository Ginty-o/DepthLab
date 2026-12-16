"""D30 native synchronised binocular costs, no external reference geometry."""

import sys
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
from cloud29 import display
from rescore29 import inputs
from sweep25 import load


def older():
    b, d = load("local/r28.rays")
    return b, [
        {"P": (f["P"] @ display).astype("f"), "img": f["img"], "fold": (i // 12) % 3}
        for i, f in enumerate(d)
        if (f["P"] @ display)[2, 2] > 0.53 and (f["P"] @ display)[2, 3] > 125
    ]


def normalize(raw):
    l = np.log1p(raw.astype("f"))
    mean = cv2.blur(l, (7, 7))
    std = np.sqrt(np.maximum(0, cv2.blur(l * l, (7, 7)) - mean * mean) + 0.002)
    w = np.clip((248.0 - raw.astype("f")) / 42, 0, 1) * np.clip(
        (raw.astype("f") - 2) / 10, 0, 1
    )
    w *= np.minimum(1, std / 0.13)
    return cv2.merge([np.clip((l - mean) / std, -2, 2), w])


def project(p, b, xyz):
    u, v, w = (a * xyz[0] + c * xyz[1] + d * xyz[2] + e for a, c, d, e in p)
    s = 1320 / w
    return u * s + 768, v * s + 632, b * s


def terms(pair, coords):
    u, v, disp = coords
    a, l = cv2.split(cv2.remap(pair[0], u, v, cv2.INTER_LINEAR))
    c, r = cv2.split(cv2.remap(pair[1], u - disp, v, cv2.INTER_LINEAR))
    w = l * r
    return w * 2 * a * c, w * (a * a + c * c + 0.08)


def sweep(views, b, xyz, normal, levels, workers=3):
    def block(sub):
        cost = np.zeros((2, len(levels), *xyz.shape[1:]), "f")
        for f in sub:
            p = f["P"]
            origin = p[:, :3] @ xyz.reshape(3, -1) + p[:, 3, None]
            origin = origin.reshape(xyz.shape)
            direction = (p[:, :3] @ normal)[:, None, None]
            pair = [normalize(a) for a in f["img"]]
            for j, h in enumerate(levels):
                u, v, w = origin + direction * h
                s = 1320 / w
                a, c = terms(pair, (u * s + 768, v * s + 632, b * s))
                cost[0, j] += a
                cost[1, j] += c
        return cost

    with ThreadPoolExecutor(workers) as pool:
        return list(pool.map(block, [views[k::workers] for k in range(workers)]))


def main(name):
    cv2.setNumThreads(1)
    b, d = inputs()
    if name == "old":
        b, d = older()
    start = time.perf_counter()
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1].astype("f")
    xyz = np.stack([x, y, x * 0])
    levels = np.arange(-1.8, 6.81, 0.16, dtype="f")
    print(name, len(d), flush=True)
    with open("local/" + name + "30.npz", "xb") as f:
        scores = sweep(d, b, xyz, np.array([0, 0, -1], "f"), levels)
        for a in scores[1:]:
            scores[0] += a
        np.savez(f, scores=scores[0], levels=levels)
    print("sec", time.perf_counter() - start, flush=True)


if __name__ == "__main__":
    main(sys.argv[1])
