"""D32. Offline rectification, simultaneous IR signal extraction and planar disparity."""

import sys
from pathlib import Path

import cv2
import numpy as np
from rig31 import fast, matrix, rect


def frames(name, period=500):
    root = Path("local")
    raw = np.memmap(root / name / "ep83.bin", dtype="u1", mode="r")
    by_eye = [[], []]
    for line in (root / (name + ".txt")).read_text(encoding="utf-8-sig").splitlines():
        if not line.startswith("frame,"):
            continue
        _, offset, channel, fid, t, *_ = line.split(",")
        if channel == "luma":
            continue
        eye = ["mono0", "mono16"].index(channel)
        pos = int(offset)
        if (
            raw[pos : pos + 4].tobytes() != bytes((61, 64, 0, eye * 16))
            or int.from_bytes(raw[pos + 4 : pos + 8], "big") != int(fid)
            or int.from_bytes(raw[pos + 12 : pos + 16], "big") != int(t)
        ):
            raise ValueError("packet/log mismatch")
        image = raw[pos + 1536 : pos + 1536 * 1264].reshape(1263, 1536)
        by_eye[eye].append((int(fid), int(t), pos, image))
    a, b = by_eye
    n = min(len(a), len(b))
    if (
        n < 40
        or abs(len(a) - len(b)) > 1
        or any(x[:2] != y[:2] for x, y in zip(a[:n], b[:n], strict=True))
    ):
        raise ValueError("incomplete stereo")
    for eye in by_eye:
        ids = np.asarray([x[:2] for x in eye])
        if np.any(np.diff(ids[:, 0]) % 2**32 != 1) or np.any(
            abs(np.diff(ids[:, 1]) % 2**32 - period) > 1
        ):
            raise ValueError("timing")
    if len(a) != len(b):
        print("excluding one unmatched terminal frame")
    return a[:n], b[:n]


def maps():
    rig = fast()
    K = np.array([[1320.0, 0, 768], [0, 1320, 632], [0, 0, 1]])
    for l, r in zip(rig[0], rect(rig), strict=True):
        k = matrix(l)
        k[1, 2] -= 1
        yield cv2.initUndistortRectifyMap(k, l[4:], r, K, (1536, 1264), cv2.CV_32FC1)


def signals(name):
    data = frames(name)
    for eye, (mx, my) in zip(data, maps(), strict=True):
        avg = np.array([x[3][::8, ::8].mean() for x in eye])
        on = np.where(
            (avg > 1.5 * avg[5:12].mean() + 1)
            & (np.arange(len(avg)) >= 14)
            & (np.arange(len(avg)) < 31)
        )[0]
        if len(on) < 4 or np.any(np.diff(on) != 1):
            raise ValueError("expected one IR pulse")
        pre = np.mean([x[3] for x in eye[5:12]], axis=0, dtype="f")
        lit = np.stack([eye[i][3] for i in on])
        sig = lit.mean(0, dtype="f") - pre
        yield cv2.remap(sig, mx, my, cv2.INTER_LINEAR), lit, pre, on


def fit_plane(left, right):
    def hp(x):
        a = x - cv2.blur(x, (11, 11))
        return a / np.sqrt(cv2.blur(a * a, (15, 15)) + 4)

    a, b = hp(left), hp(right)
    rows = []
    for y in range(112, 1160, 32):
        for x in range(320, 1440, 32):
            patch = a[y - 16 : y + 16, x - 16 : x + 16]
            start = max(0, x - 16 - 800)
            cost = cv2.matchTemplate(
                b[y - 16 : y + 16, start : x + 16 - 150], patch, cv2.TM_CCOEFF_NORMED
            )[0]
            j = cost.argmax()
            if j == 0 or j == len(cost) - 1 or cost[j] < 0.55:
                continue
            l, m, r = cost[j - 1 : j + 2]
            frac = 0.5 * (l - r) / (l - 2 * m + r)
            rows.append([x - 0.5, y - 0.5, x - 16 - start - j - frac, m])
    if len(rows) < 12:
        raise ValueError("too few correspondences")
    x, y, d, c = np.array(rows).T
    M = np.c_[x - 768, y - 632, np.ones(len(x))]
    rng = np.random.default_rng(32)
    ids = rng.integers(0, len(x), (600, 3))
    ids = ids[abs(np.linalg.det(M[ids])) > 10000]
    fits = np.linalg.solve(M[ids], d[ids, None])[:, :, 0]
    p = fits[(abs(M @ fits.T - d[:, None]) < 1.5).sum(0).argmax()]
    for tol in (1.5, 1, 0.65, 0.5):
        ok = abs(M @ p - d) < tol
        if ok.sum() < 12:
            raise ValueError("no plane")
        p = np.linalg.lstsq(M[ok], d[ok], rcond=None)[0]
    return p, np.c_[x, y, d, c, ok, M @ p - d]


def main(name):
    (a, _, _, i), (b, _, _, j) = signals(name)
    if not np.array_equal(i, j):
        raise ValueError("pulse not synchronized")
    p, m = fit_plane(a, b)
    ok = m[:, 4] > 0
    print(
        name,
        i,
        "z mm",
        round(1320 * np.linalg.norm(fast()[2]) / p[2], 2),
        "plane",
        np.round(p, 5),
        "matches",
        ok.sum(),
        len(m),
        "NCC",
        round(float(np.median(m[ok, 3])), 3),
        "abs px",
        np.percentile(abs(m[ok, 5]), [50, 90]).round(4),
        "bounds",
        m[ok, :2].min(0),
        m[ok, :2].max(0),
    )
    with open("local/" + name + ".npz", "xb") as out:
        np.savez(out, p=p, m=m, a=a, b=b)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    for f in sys.argv[1:]:
        main(f)
