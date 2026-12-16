"""Alternate CPU binocular pose steps with DX12 depth estimation on private replays."""

import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from evidence30 import inputs, normalize
from front30 import choose, export, robust


def gather(im, u, v):
    # Bilinear value and analytic image Jacobian, no 1/32 px lookup table.
    x, y = np.floor(u).astype(int), np.floor(v).astype(int)
    valid = (x >= 0) & (y >= 0) & (x + 1 < im.shape[1]) & (y + 1 < im.shape[0])
    a, b = u - x, v - y
    x = x.clip(0, im.shape[1] - 2)
    y = y.clip(0, im.shape[0] - 2)
    A, B, C, D = im[y, x], im[y, x + 1], im[y + 1, x], im[y + 1, x + 1]
    top = A + (B - A) * a[:, None]
    bottom = C + (D - C) * a[:, None]
    z, w = (top + (bottom - top) * b[:, None]).T
    dx = (1 - b) * (B[:, 0] - A[:, 0]) + b * (D[:, 0] - C[:, 0])
    return z, valid * w, dx, bottom[:, 0] - top[:, 0]


def linearize(pair, b, p, xyz):
    q = xyz @ p[:, :3].T + p[:, 3]
    x, y, z = q.T
    s = 1320 / z
    l, a, lu, lv = gather(pair[0], x * s + 768, y * s + 632)
    r, c, ru, rv = gather(pair[1], (x - b) * s + 768, y * s + 632)
    g = (
        np.stack([lu - ru, lv - rv, ((x - b) * ru - x * lu + y * (rv - lv)) / z], 1)
        * s[:, None]
    )
    # Right-multiply a small rotation about the local patch centre.
    j = g @ p[:, :3]
    return l - r, a * c, np.c_[np.cross(xyz, j), j]


def move(p, d):
    R = cv2.Rodrigues(d[:3])[0]
    return np.column_stack((p[:, :3] @ R, p[:, 3] + p[:, :3] @ d[3:]))


def refine(pair, b, p, points, hold):
    init = p.astype(float)
    p = init.copy()
    delta = np.zeros(6)
    prior = np.diag(1 / np.array([0.003] * 3 + [0.14, 0.14, 0.08]) ** 2) * 25
    for _ in range(6):
        r, w, J = linearize(pair, b, p, points)
        w /= 1 + (r / 0.75) ** 2
        step = np.linalg.solve((J.T * w) @ J + prior, -J.T @ (w * r) - prior @ delta)
        p = move(p, step)
        delta += step
    a, w, _ = linearize(pair, b, init, hold)
    c, v, _ = linearize(pair, b, p, hold)
    keep = (w > 0.25) & (v > 0.25)
    if keep.sum() < 300:
        return init, 0.0, 0.0

    def loss(x):
        return np.log1p((x[keep] / 0.75) ** 2).mean()

    old, new = loss(a), loss(c)
    accept = (
        new < old
        and np.linalg.norm(delta[:3]) < 0.008
        and np.linalg.norm(delta[3:]) < 0.28
    )
    return (p if accept else init), old, new


def prepare(img, amount):
    data = normalize(img)
    if amount:
        # Modest inverse blur, preserving raw visibility and clipping weights.
        x = data[:, :, 0]
        data[:, :, 0] = np.clip(
            x + amount * (x - cv2.GaussianBlur(x, (5, 5), 0.85)), -2, 2
        )
    return data


def gpu(views, b, pitch, origin, amount=0):
    with TemporaryDirectory(dir="local") as temp:
        src = Path(temp) / "pairs.bin"
        out = Path(temp) / "scores.bin"
        with src.open("xb") as f:
            f.write(b"D30TEST1")
            for view in views:
                np.asarray([*view["P"].ravel(), b, pitch, *origin], "<f4").tofile(f)
                for eye in view["img"]:
                    prepare(eye, amount).tofile(f)
        subprocess.run(["target/release/examples/sweep30.exe", src, out], check=True)
        return np.fromfile(out, "<f4").reshape(54, 720, 720, 2).transpose(3, 0, 1, 2)


def adjust(views, b, z):
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1]
    a = np.stack([x, y, z], 2)[::5, ::5].reshape(-1, 3)
    a = a[np.isfinite(a).all(1)]
    hold = np.arange(len(a)) % 4 == 0
    changes = []
    new = []
    for v in views:
        p = v["P"]
        q, old, after = refine(
            [normalize(img) for img in v["img"]], b, p, a[~hold], a[hold]
        )
        changes.append([np.linalg.norm(p[:, 3] - q[:, 3]), old, after])
        new.append(dict(v, P=q.astype("f")))
    m = np.array(changes)
    print(
        "accepted, median displacement mm, loss before/proposed",
        sum(m[:, 0] > 0),
        np.median(m, 0),
        flush=True,
    )
    return new, m


def main(prefix):
    b, d = inputs()
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1].astype("f")
    prev = np.load("local/old30.npz")
    levels = prev["levels"]
    prior = prev["scores"]
    z = np.load("local/mix30fine.npz")["z"]
    for i in range(2):
        d, m = adjust(d, b, z)
        scores = gpu(d, b, 0.1, [-36, -36])
        z = robust(-choose(prior + 3 * scores, levels))
        name = prefix + str(i)
        with open(name + "poses.npz", "xb") as file:
            np.savez(file, P=[v["P"] for v in d], change=m)
        export(name, x, y, z)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main(sys.argv[1])
