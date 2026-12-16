"""Do extra angular samples and sharpening preserve split depth on a common tile?"""

import cv2
import numpy as np
from finish28 import blur
from front30 import robust
from joint31 import gpu, inputs
from patch28 import peak


def views():
    b, d = inputs()
    return b, [
        dict(v, P=p)
        for v, p in zip(d, np.load("local/j31_1poses.npz")["P"], strict=True)
    ]


def evaluate(cost, pitch):
    sigma = 0.18 / pitch
    h, c = peak(blur(cost, sigma), np.arange(54, dtype="f") * 0.16 - 1.8, 0.58, 0.25)
    return robust(-h, 2), c


def main():
    b, d = views()
    results = []
    for pitch, amount in [(0.1, 0), (0.05, 0), (0.05, 0.6)]:
        origin = [-36, -36] if pitch == 0.1 else [-6, -30]
        halves = []
        for test in [False, True]:
            sub = [f for f in d if (f["fold"] == 2) == test]
            halves.append(gpu(sub, b, pitch, origin, amount))
        a, _ = evaluate(halves[0], pitch)
        c, _ = evaluate(halves[1], pitch)
        z, q = evaluate(halves[0] + halves[1], pitch)
        name = "local/phase31_" + str(len(results))
        with open(name + ".npz", "xb") as f:
            np.savez(f, z=z, confidence=q, a=a, b=c)
        err = abs(a - c)
        if pitch == 0.1:
            err = err[60:420, 300:660]
        else:
            err = err[::2, ::2]
        results.append(err)
        print(
            pitch,
            amount,
            "overlap and p50/p90",
            np.isfinite(err).mean(),
            np.nanpercentile(err, [50, 90]),
            flush=True,
        )
    common = np.isfinite(results).all(0)
    for err in results:
        print(
            "common",
            common.mean(),
            np.percentile(err[common], [50, 90]),
            "over .5",
            (err[common] > 0.5).mean(),
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
