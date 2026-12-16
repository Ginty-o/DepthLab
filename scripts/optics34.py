"""D34.7–8. Phase validation and local projector support on simultaneous stereo."""

import sys

import numpy as np
from match32 import gate, predict, support
from optical32 import phase
from rays32 import B, F, norm, plane
from scene33 import optics


def calibrate(series):
    # Measured template disparity is available at inference. Plane prediction isn't.
    x, y = [], []
    for m in series:
        good = m[:, 4] > 0
        a = phase(m[good, 2])
        x.append(a - a.mean(0))
        y.append(m[good, 5])
    return np.linalg.lstsq(np.concatenate(x), np.concatenate(y), rcond=None)[0]


def corrected(d, beta):
    return d + phase(d) @ beta


def cross_check(series):
    passed = True
    for i, m in enumerate(series):
        beta = calibrate([a for k, a in enumerate(series) if k != i])
        d, err = m[m[:, 4] > 0, 2], m[m[:, 4] > 0, 5]
        pred = d + err
        trials = np.stack([d, corrected(d, beta)])
        delta = abs(B * F / trials - B * F / pred)
        metric = np.percentile(delta, [50, 90, 95], axis=1)
        passed &= bool((metric[:, 1] <= metric[:, 0]).all())
        print(i, beta.round(5), "phase before, after mm", metric.T.round(5))
    return calibrate(series) if passed else None


def trust(rig, frame, chart, seed):
    # Restrict to supported native sensor coordinates. Test local stereo independently
    # of the learned pattern on an offset control and other nearby anchors.
    if frame.principal != ((768, 632),) * 2:
        raise ValueError("full native images required")
    a, b = [norm(im.astype("f")) for im in frame.images]
    origin, axis = chart.camera(frame.pose)
    q = origin + axis * np.nan_to_num(seed)
    u, v, z = q
    x = np.rint(u * F / np.maximum(z, 1) + 768)
    y = np.rint(v * F / np.maximum(z, 1) + 632)
    d = F * B / np.maximum(z, 1)
    stride = max(2, min(x.shape) // 20)
    sl = np.s_[::stride, ::stride]
    good = (
        np.isfinite(seed)
        & (z >= 250)
        & (z <= 415)
        & (x - d > 14)
        & (x < 1522)
        & (y > 14)
        & (y < 1250)
    )[sl]
    mask = np.zeros_like(x[sl])
    if good.sum() > 12:
        u, v, w = (a[sl][good] for a in (x, y, d))
        ref, st, delta, shift = support(rig, a, b, u, v, w)
        checks = gate(ref, st, delta, shift, np.c_[u, v], w)
        mask[good] = checks & (ref > 0.2) & (ref - shift > 0.12) & (st > 0.5)

    # Nearest anchors, also check disparity continuity at the actual site.
    def expand(values):
        return np.repeat(np.repeat(values, stride, 0), stride, 1)[
            : x.shape[0], : x.shape[1]
        ]

    return expand(mask) * (abs(d - expand(d[sl])) < 4) * np.isfinite(seed)


def optical_terms(rig, mask, coords, z, left, right):
    (u, v), _ = coords
    a = predict(*rig, u, v, (F * B) / np.maximum(z, 1))
    a = np.clip(a, -2, 2)
    valid = mask * (a != 0) * (z >= 250) * (z <= 415)
    return valid * 2 * a * (left + right), valid * (
        left * left + right * right + 2 * a * a + 0.16
    )


if __name__ == "__main__":
    print("allow template correction", cross_check([plane(tag)["m"] for tag in "abcd"]))
    if len(sys.argv) > 1:
        p, c, h = optics()
        with open(sys.argv[1], "xb") as f:
            np.savez(f, p=p, centers=c, layers=h)
