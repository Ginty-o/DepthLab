"""Learn stereo outlier ranking from synthetic likelihood volumes. No physical labels."""

import sys

import numpy as np
from peaks35 import peaks
from scipy.ndimage import gaussian_filter1d
from scipy.special import expit


def scenario(seed, n, hard=False):
    rng = np.random.default_rng(seed)
    levels = np.arange(54, dtype="f") * 0.16 - 1.8
    truth = rng.uniform(-1, 5, n)
    z = levels[:, None]
    energy = rng.uniform(0.12, 1.25, n)
    # Model ambiguity at depth discontinuities, loss of contrast, specular and
    # repeated-pattern distractors. Test uses wider kernels and stronger noise.
    amp = rng.uniform(0.23, 0.78, n) * np.minimum(1, energy * 3)
    blurred = rng.uniform(0.28, 0.88 + 0.15 * hard, n)
    noise = rng.uniform(0.02, 0.12 + 0.04 * hard, n)
    bias = rng.normal(0, 0.025 + 0.07 * (1 - amp), n)
    bad = rng.random(n) < 0.24
    amp[bad] *= 0.20
    offset = truth + rng.choice([-1, 1], n) * rng.uniform(0.4, 4, n)
    false = rng.uniform(0, 0.48 + 0.08 * hard, n)
    curves = amp * np.exp(-0.5 * ((z - truth - bias) / blurred) ** 2)
    clutter = false * np.exp(-0.5 * ((z - offset) / rng.uniform(0.21, 0.74, n)) ** 2)
    curves = np.maximum(curves, clutter) + noise * gaussian_filter1d(
        rng.standard_normal(curves.shape), 1, axis=0
    )
    features = peaks(curves, np.broadcast_to(energy, curves.shape), levels)[0]
    return features, truth


def design(feature):
    h, q, m, c, s, e = feature
    return np.stack(
        [
            np.ones_like(h),
            q,
            m,
            np.log(np.clip(c, 0.001, 1)),
            s,
            e,
            q * m,
            q * q,
            m * m,
            np.sqrt(np.maximum(0, e)),
        ],
        -1,
    )


def fit(feature, truth):
    ok = np.isfinite(feature[0])
    X = design(feature)[ok].astype(float)
    y = abs(feature[0][ok] - truth[ok]) < 0.15
    w = np.zeros(X.shape[1])
    for _ in range(12):
        p = expit(X @ w)
        w += np.linalg.solve(
            (X.T * (p * (1 - p))) @ X + np.eye(len(w)), X.T @ (y - p) - w
        )
    return w


def predict(features, weights):
    return np.where(
        np.isfinite(features[0]), expit(design(features) @ weights), 0
    ).astype("f")


def report(tag, feature, reference, weights):
    err = abs(feature[0] - reference)
    valid = np.isfinite(err)
    print(tag, "paired", valid.mean().round(4))
    for name, score in [("NCC", feature[1]), ("model", predict(feature, weights))]:
        idx = valid & (score >= np.quantile(score[valid], 0.30))
        print(
            name,
            "p50/90 and >.15 mm at 70% retained",
            np.percentile(err[idx], [50, 90]).round(4),
            np.mean(err[idx] > 0.15).round(4),
        )


if __name__ == "__main__":
    weights = fit(*scenario(3501, 36000))
    report("sim", *scenario(3510, 18000, True), weights)
    groups = np.load(sys.argv[1], mmap_mode="r")
    for a, b in [(0, 1), (3, 4), (6, 7)]:
        held = groups[b, 0]
        report(
            a,
            groups[a, 0],
            np.where((held[1] > 0.35) & (held[2] > 0.08), held[0], np.nan),
            weights,
        )
    with open(sys.argv[2], "xb") as f:
        np.save(f, weights)
