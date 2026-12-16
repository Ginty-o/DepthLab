"""Synthetic textured two-plane targets. Independent ray hits per eye, no CAD."""

import cv2
import numpy as np
from evidence30 import normalize, sweep
from front30 import choose, continuous, robust
from scipy.ndimage import gaussian_filter
from update30 import edge_fit, increment
from volume30 import extract, integrate

SIZES = np.array([0.05, 0.1, 0.2, 0.35, 0.5, 1, 1.5, 2])
CENTERS = (np.arange(8) - 3.5) * 5


def scene(lateral):
    rng = np.random.default_rng(30)
    b = 96.7
    views = []
    # Crop embedded around the true rectified principal point.
    for i in range(12):
        depth = 190 + rng.uniform(-0.7, 0.7)
        p = np.eye(3, 4, dtype="f")
        p[:, 3] = [b / 2 + rng.uniform(-3, 3), rng.uniform(-1, 1), depth]
        pattern = gaussian_filter(rng.standard_normal((420, 1800)).astype("f"), 2.4)
        pattern = pattern / pattern.std() * 30 + 115
        pair = []
        for eye in range(2):
            col0 = 888 if eye == 0 else 208
            row, col = np.mgrid[556:708, col0 : col0 + 440].astype("f")
            z = np.zeros_like(col) + p[2, 3]
            for center, size in zip(CENTERS, SIZES):
                width, h = (size, 1.0) if lateral else (3.0, size)
                hit = (col - 768) * (depth - h) / 1320 - p[0, 3] + eye * b
                z[abs(hit - center) < width / 2] = depth - h
            x = (col - 768) * z / 1320 - p[0, 3] + eye * b
            y = (row - 632) * z / 1320 - p[1, 3]
            texture = cv2.remap(pattern, x * 30 + 900, y * 30 + 210, cv2.INTER_LINEAR)
            image = np.zeros((1264, 1536), "u1")
            image[556:708, col0 : col0 + 440] = np.clip(
                cv2.GaussianBlur(texture, (5, 5), 0.75) + rng.normal(0, 1.5, z.shape),
                1,
                255,
            )
            pair.append(image)
        views.append({"P": p, "img": pair})
    return b, views


def simulate(lateral):
    b, d = scene(lateral)
    y, x = np.mgrid[-3:3:0.10, -20:20:0.05].astype("f")
    levels = np.arange(-0.6, 2.61, 0.1, dtype="f")
    scores = sum(
        sweep(d, b, np.stack([x, y, x * 0]), np.array([0, 0, -1], "f"), levels)
    )
    result = []
    for adaptive in (False, True):
        z = robust(-choose(scores, levels, adaptive))
        if adaptive:
            z, _ = continuous(z, x, y, b, d, 0.08)
        values = []
        widths = []
        for center, size in zip(CENTERS, SIZES):
            sel = abs(x - center) < (0.0251 if lateral else 0.8)
            keep = np.isfinite(z) & sel
            region = abs(x - center) < 2.4
            widths.append(np.median(np.sum(region & (-z > 0.5), axis=1)) * 0.05)
            values.append(-np.median(z[keep]) if keep.any() else np.nan)
        if lateral:
            print("recovered widths above half height", np.round(widths, 3))
        result.append(np.array(values))
        print(
            "lateral" if lateral else "height",
            "adaptive",
            adaptive,
            "mm",
            np.round(values, 4),
        )
    return result[-1]


def volume_test():
    # Missing halves must remain open, and signed integration must be incremental.
    z, y, x = np.mgrid[-4:5, -6:7, -6:7].astype("f") * 0.1
    mask = x < 0.3
    v, f = extract(0.035 - z, mask, [-0.6, -0.6, -0.4], 0.1)
    a, b, c = v[f].transpose(1, 0, 2)
    assert np.cross(b - a, c - a)[:, 2].sum() < 0
    assert len(f) > 10 and abs(v[:, 2] - 0.035).max() < 1e-5 and v[:, 0].max() < 0.3
    xyz = np.stack([x, y, z]).reshape(3, -1)
    p = np.eye(3, 4, dtype="f")
    p[2, 3] = 120
    points = xyz[:, xyz[2] == 0].T
    state = np.zeros((4, xyz.shape[1]), "f")
    integrate(state, xyz, points, p)
    before = state.copy()
    integrate(state, xyz, points, p)
    assert np.allclose(state, 2 * before) and np.any(before[1])
    # A second disconnected sheet at the same XY must survive extraction.
    v, f = extract((z + 0.215) * (z - 0.175), mask, [-0.6, -0.6, -0.4], 0.1)
    assert v[:, 2].min() < -0.19 and v[:, 2].max() > 0.15
    # A near-vertical face and a sharp two-level plane.
    v, f = extract(x - 0.025, np.ones_like(mask), [-0.6, -0.6, -0.4], 0.1)
    assert abs(v[:, 0] - 0.025).max() < 1e-5
    a = np.zeros((30, 30), "f")
    a[:, :15] = 2
    assert np.allclose(edge_fit(a), a)
    old = a.copy()
    old[2, 2] = np.nan
    assert np.allclose(increment(old, a, a)[0], a)
    assert np.allclose(increment(a, a + 1, a + 1)[0], a)
    assert (normalize(np.full((32, 32), 255, "u1"))[:, :, 1] == 0).all()


if __name__ == "__main__":
    cv2.setNumThreads(1)
    volume_test()
    height = simulate(False)
    width = simulate(True)
    assert (
        np.max(abs(height - SIZES)) < 0.1 and width[-1] > 0.85 and abs(width[0]) < 0.15
    )
    print("PASS synthetic stereo steps, thin bars, clipping, mask, accumulation")
