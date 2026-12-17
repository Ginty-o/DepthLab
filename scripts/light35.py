"""Spatial projector response and independent transition support on saved D33 runs."""

import cv2
import numpy as np
from physical33 import SEQ, fixed, infer, rapid


def tiles(a):
    return cv2.resize(a.astype("f"), (12, 8), interpolation=cv2.INTER_AREA)


def response(groups):
    for e in (0, 1):

        def mean(eye, window):
            return np.mean([v[-1] for v in eye[window]], axis=0, dtype="f")

        ambient = np.array([mean(g[e], slice(5, 12)) for g in groups])
        lit = np.array([mean(g[e], slice(18, 25)) for g in groups])
        ir = lit - ambient
        ac = np.stack([a - cv2.GaussianBlur(a, (0, 0), 3) for a in ir])
        rms = np.sqrt([tiles(a * a) for a in ac])
        good = (rms.min(0) > 3) & (tiles((lit.max(0) >= 248).astype("f")) < 0.005)
        if good.sum() < 12:
            raise ValueError("inadequate unsaturated support")
        ratio = rms[2, good] / rms[0, good]
        sat = lit.max(0) >= 248
        print(
            "eye, tiles, active RMS 4000/650 p10/50/90, ambient change, clipped union/all, pattern corr",
            e,
            good.sum(),
            np.percentile(ratio, [10, 50, 90]),
            np.median(tiles(ambient[2] - ambient[0])[good]),
            sat.sum(),
            (lit.min(0) >= 248).sum(),
            np.corrcoef(ac[0, ~sat], ac[2, ~sat])[0, 1],
        )


def audit(name):
    data, labels = rapid(name)
    for e, eye in enumerate(data):
        trace = np.array([tiles(f[-1]) for f in eye]).reshape(len(eye), -1).T
        lag = []
        for i, value in enumerate(SEQ):
            n = 52 + 16 * i
            sign = np.sign(value - (SEQ[i - 1] if i else 2000))
            if labels[n + 4] != value:
                raise ValueError("unverified exposure")
            lag.extend(t - n for row in trace if (t := infer(row, n, sign)) is not None)
        print(
            name,
            e,
            "unique local changes, total, lag histogram",
            len(lag),
            96 * 8,
            np.unique(lag, return_counts=True),
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    response(fixed(["hdr33a", "hdr33b", "hdr33c"]))
    audit("hdr33t")
    audit("hdr33m")
