"""Cross-range patch identification without using the test plane's depth for inference."""

import cv2
import numpy as np
from pattern32 import candidates, fit, norm, plane, solve
from rays32 import B, C, F, disparity


def angular_map(base_p, center, x, y, d):
    # Intersect ray from a virtual projector through the hypothesized point
    # with the reference plane in rectified left coordinates.
    dx, dy, k = base_p
    z = B * F / d
    u = (x - C[0]) * z / F - center[0]
    v = (y - C[1]) * z / F - center[1]
    w = z - center[2]
    t = (F * B - (F * dx * center[0] + F * dy * center[1] + k * center[2])) / (
        F * dx * u + F * dy * v + k * w
    )
    scale = F / (center[2] + t * w)
    return ((center[0] + t * u) * scale + C[0]).astype("f"), (
        (center[1] + t * v) * scale + C[1]
    ).astype("f")


def predict(base_p, centers, layers, x, y, d):
    return sum(
        cv2.remap(h, *angular_map(base_p, c, x, y, d), cv2.INTER_LINEAR)
        for c, h in zip(centers, layers, strict=True)
    )


def sweep(base, centers, layers, test, w=17):
    left, right = norm(test["a"]), norm(test["b"])
    # Fixed central raster. Do not select tiles by test stereo scores.
    yy, xx = np.mgrid[445:820:24, 760:1170:24]
    sites = np.c_[xx.ravel(), yy.ravel()]
    j, i = np.mgrid[:w, :w].reshape(2, -1).astype("f") - w // 2
    x, y = (q[:, None].astype("f") + r for q, r in zip(sites.T, [i, j], strict=True))

    def normalize(img):
        v = img - img.mean(1, keepdims=True)
        return v / np.maximum(1e-6, np.linalg.norm(v, axis=1, keepdims=True))

    a = normalize(left[y.astype(int), x.astype(int)])

    def test_cost(d):
        b = normalize(right[y.astype(int), (x - d).astype(int)])
        p = normalize(predict(base["p"], centers, layers, x, y, d))
        return (a * b).sum(1), (a * p).sum(1), (b * p).sum(1)

    ds = np.arange(260, 541)
    st, pat, pat_r = np.stack([test_cost(float(d)) for d in ds], axis=-1)
    ref = disparity(test["p"], sites)
    return ref, ds, st, pat, pat_r, sites


def estimate(ds, cost):
    k = cost.argmax(1)
    rows = np.arange(len(k))
    j = k.clip(1, len(ds) - 2)
    a, b, c = [cost[rows, j + t] for t in [-1, 0, 1]]
    d = ds[j] + np.clip(0.5 * (c - a) / np.maximum(2 * b - a - c, 1e-4), -0.5, 0.5)
    runner = np.where(abs(ds - d[:, None]) > 5, cost, -np.inf).max(1)
    return d, (b > 0.5) & (b - runner > 0.10) & (j == k)


def gate(reflect, stereo, delta, shifted, sites, disp):
    # Require independent, confident stereo anchors in this view. A candidate
    # pattern needs a clear advantage over an offset control, even within range.
    valid = (
        np.isfinite(reflect + stereo + delta + shifted)
        & (stereo > 0.72)
        & (delta > 0.1)
    )
    active = np.zeros(len(valid), bool)
    for i, ((x, y), d) in enumerate(zip(sites, disp, strict=True)):
        donors = (
            valid
            & (abs(disp - d) < 35)
            & ((sites[:, 0] - x) ** 2 + (sites[:, 1] - y) ** 2 < 180**2)
        )
        donors[i] = False
        if donors.sum() >= 12:
            active[i] = (
                np.median(reflect[donors]) > 0.30
                and np.median((reflect - shifted)[donors]) > 0.2
            )
    return active


def support(rig, left, right, x, y, disparities):
    # Common left coordinates at tile centers. Accept unknown depths on neither eye.
    j, i = np.mgrid[-8:9, -8:9].astype("f").reshape(2, -1)
    u = x[:, None].astype("f") + i
    v = y[:, None].astype("f") + j
    d = disparities[:, None].astype("f")
    l = cv2.remap(left, u, v, cv2.INTER_LINEAR)

    def coeff(v):
        v = v - v.mean(1, keepdims=True)
        return v / np.maximum(0.00001, np.linalg.norm(v, axis=1, keepdims=True))

    base = coeff(l)

    def corr(b):
        return (base * coeff(b)).sum(1)

    def shifted(lag):
        return corr(cv2.remap(right, u - d + lag, v, cv2.INTER_LINEAR))

    st = shifted(0)
    margin = st - np.maximum(shifted(-6), shifted(6))
    return corr(predict(*rig, u, v, d)), st, margin, corr(predict(*rig, u + 11, v, d))


def check(ref, ds, pair, proj, both, sites):
    # Evaluate the gate on stereo-only seeds from this view before fusion.
    ix = np.arange(len(pair))
    best = pair.argmax(1)
    base = pair[ix, best]
    margin = base - np.where(abs(ds[None, :] - ds[best, None]) > 5, pair, -np.inf).max(
        1
    )
    active = gate(
        proj[ix, best],
        base,
        margin,
        proj[ix, np.where(best + 30 < len(ds), best + 30, best - 30)],
        sites,
        ds[best],
    )
    print("projector enabled", active.sum())
    adjusted = np.where(active[:, None], (pair + 0.25 * (proj + both)) / 1.5, pair)
    for k, cost in [
        ("one eye + projector", proj),
        ("stereo", pair),
        ("gated", adjusted),
    ]:
        pred, good = estimate(ds, cost)
        err = abs(pred - ref)
        dz = abs(F * B / pred - F * B / ref)
        print(
            k,
            "tested, accepted, within 1px, p50/90 mm",
            len(err),
            good.sum(),
            (good & (err < 1)).sum(),
            np.percentile(dz[good], [50, 90]).round(4) if good.any() else "-",
        )


def main():
    cv2.setNumThreads(1)
    a, b, c, d = map(plane, "abcd")
    centers = fit(a, c, candidates(a, c))
    layers = solve([a, c, b], centers)
    for width in (9, 17):
        print(width)
        check(*sweep(a, centers, layers, d, width))


if __name__ == "__main__":
    main()
