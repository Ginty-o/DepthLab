"""Estimate projector center from matched plane patches in the rectified stereo frame."""

import cv2
import numpy as np
from rig31 import fast
from scipy.optimize import least_squares

F = 1320.0
C = np.array([768.0, 632.0])
# E141 experiment geometry. Synthetic tests have no dependency on local calibration.
B = 96.71636585


def plane(tag):
    if abs(np.linalg.norm(fast()[2]) - B) > 1e-4:
        raise ValueError("different stereo rig")
    with np.load("local/plane32" + tag + ".npz") as s:
        return dict(s)


def disparity(p, uv):
    return (uv - C) @ p[:2] + p[2]


def xyz(p, uv):
    z = B * F / disparity(p, uv)
    return np.c_[(uv - C) * z[:, None] / F, z]


def norm(im):
    a = im - cv2.blur(im, (11, 11))
    return a / np.sqrt(cv2.blur(a * a, (15, 15)) + 4)


def peak(s):
    y, x = np.unravel_index(s.argmax(), s.shape)
    if min(x, y) == 0 or y == len(s) - 1 or x == s.shape[1] - 1:
        return None

    def quad(l, m, r):
        return 0.5 * (l - r) / min(-1e-6, l - 2 * m + r)

    v = s[y, x]
    bias = np.array([quad(*s[y, x - 1 : x + 2]), quad(*s[y - 1 : y + 2, x])])
    s[y - 3 : y + 4, x - 3 : x + 4] = -1
    return np.array([x, y]) + bias, v, v - s.max()


def candidates(a, b, half=40):
    # Search a broad area around an approximate half-baseline shift.
    im, other = norm(a["a"]), norm(b["a"])
    hits = []
    for u, v in a["m"][a["m"][:, 4] > 0, :2]:
        x, y = int(u + 0.5), int(v + 0.5)
        d = disparity(b["p"], np.array([u, v])) - disparity(a["p"], np.array([u, v]))
        i = int(x + d * 0.5)
        s = half + 60
        win = other[y - s : y + s, i - s : i + s]
        if win.shape != (2 * s, 2 * s) or x + half > im.shape[1]:
            continue
        cost = cv2.matchTemplate(
            win, im[y - half : y + half, x - half : x + half], cv2.TM_CCOEFF_NORMED
        )
        for rank in range(6):
            ans = peak(cost)
            if ans is None:
                break
            uv, score, gap = ans
            hits.append([u, v, *(uv + [i - 60.5, y - 60.5]), score, gap, rank])
    return np.array(hits)


def project(a, b, uv, center):
    world = xyz(a["p"], uv)
    direction = world - center
    dx, dy, k = b["p"]
    n = np.array([dx * F, dy * F, k])
    dist = (F * B - center @ n) / (direction @ n)
    dest = center + direction * dist[:, None]
    return dest[:, :2] * F / dest[:, 2, None] + C


def fit(a, b, hits):
    # Cluster maximum-consensus hypotheses for virtual centers.
    m = hits[(hits[:, 4] > 0.24) & (hits[:, 6] < 4)]
    q, r = xyz(a["p"], m[:, :2]), xyz(b["p"], m[:, 2:4])
    slope = (r[:, :2] - q[:, :2]) / (r[:, 2:] - q[:, 2:])
    intercept = q[:, :2] - q[:, 2:] * slope
    good = np.all(abs(intercept) < 100, axis=1)
    slope, intercept, m = slope[good], intercept[good], m[good]
    centers = []
    for _ in range(2):
        best = None
        for z in range(-25, 26):
            xy = intercept + slope * z
            h, _, _ = np.histogram2d(*xy.T, bins=200, range=((-100, 100), (-100, 100)))
            c = cv2.blur(h, (3, 3))
            i, j = np.unravel_index(c.argmax(), c.shape)
            if best is None or c[i, j] > best[0]:
                best = (c[i, j], np.array([i - 99.5, j - 99.5, z]))

        def error(center, m=m):
            return project(a, b, m[:, :2], center) - m[:, 2:4]

        center = best[1]
        for radius in [1.5, 0.8, 0.5]:
            ok = np.linalg.norm(error(center), axis=1) < radius
            if ok.sum() < 15:
                raise ValueError("low center support")
            center = least_squares(
                lambda p, ok=ok: error(p)[ok].ravel(),
                center,
                loss="soft_l1",
                f_scale=0.15,
            ).x
        print(
            "center",
            center.round(4),
            "support",
            ok.sum(),
            "median px",
            np.round(np.median(np.linalg.norm(error(center)[ok], axis=1)), 3),
        )
        centers.append(center)
        keep = np.linalg.norm(error(center), axis=1) > 1.5
        m, slope, intercept = m[keep], slope[keep], intercept[keep]
    return np.array(centers)


def evaluate(a, b, centers):
    m = candidates(a, b)
    q = m[:, 6] == 0
    u = m[q, :2]

    def covered(uv):
        from scipy.spatial import cKDTree

        return cKDTree(b["m"][b["m"][:, 4] > 0, :2]).query(uv)[0] < 25

    ok = covered(project(a, b, u, np.mean(centers, axis=0)))
    print("eligible", ok.sum(), "of", len(u))
    models = [*centers, centers.mean(0), centers.mean(0) + [15, 0, 0]]
    err = np.stack(
        [np.linalg.norm(project(a, b, m[:, :2], c) - m[:, 2:4], axis=1) for c in models]
    )
    err[:, m[:, 4] < 0.24] = np.inf
    best = np.minimum.reduceat(err, np.flatnonzero(q), axis=1)[:, ok]
    combined = best[:2].min(0)
    strong = err[:2, q].min(0)[ok]
    for label, x in zip(
        ["center1", "center2", "midpoint", "decoy", "either", "strongest"],
        [*best, combined, strong],
        strict=True,
    ):
        print(
            label,
            (x < 0.75).sum(),
            "within .75px, conditional median",
            round(float(np.median(x[x < 0.75])), 3) if (x < 0.75).any() else "-",
        )
    return combined
