"""D32 extrapolation check in archived PCB scans. Never use these scans in the optical fit."""

import cv2
import numpy as np
from evidence30 import older
from match32 import gate, predict, support
from pattern32 import candidates, fit, norm, plane, solve
from phase31 import views


def scores(frame, rig, x, y, z, baseline):
    u, v, w = (r * x + s * y + t * np.nan_to_num(z) + e for r, s, t, e in frame["P"])
    u = u * 1320 / w + 768
    v = v * 1320 / w + 632
    disp = float(baseline) * 1320 / w
    a, b = [
        cv2.remap(norm(im.astype("f")), u - j * disp, v, cv2.INTER_LINEAR)
        for j, im in enumerate(frame["img"])
    ]
    q = predict(*rig, u, v, disp)
    ok = np.isfinite(z) & (q != 0) & (a != 0) & (b != 0)
    if ok.sum() < 500:
        return None
    c = np.corrcoef([a[ok], b[ok], q[ok], np.roll(q, 9, axis=1)[ok]])
    return [w[ok].mean(), ok.mean(), c[0, 1], c[0, 2], c[1, 2], c[0, 3]]


def test_gate(frame, rig):
    # Image-only coarse anchors from a broad disparity search, independent of D31 poses.
    left, right = [norm(raw.astype("f")) for raw in frame["img"]]
    yy, xx = np.mgrid[420:841:36, 780:1180:36]
    centers = xx.ravel(), yy.ravel()

    ks = []
    for x, y in zip(*centers, strict=True):
        p = left[y - 8 : y + 9, x - 8 : x + 9]
        search = right[y - 8 : y + 9, x - 8 - 760 : x + 9 - 250]
        score = cv2.matchTemplate(search, p, cv2.TM_CCOEFF_NORMED)[0]
        n = score.argmax()
        ks.append(760 - n)
    d = np.array(ks)
    active = gate(*support(rig, left, right, *centers, d), np.stack(centers, axis=1), d)
    return np.array([active.sum(), (active & (d > 610)).sum(), (d > 610).sum()])


def main():
    cv2.setNumThreads(1)
    a, b, c = map(plane, "abc")
    y, x = np.mgrid[-36:36:0.2, -36:36:0.2].astype("f")
    z = np.load("local/direct31.npz")["z"][::2, ::2]
    baseline, data = views()
    scans = {
        "D28": older()[1][::6],
        "Shift": [v for v in data if v["tag"] == "a"],
        "Arc": [v for v in data if v["tag"] == "b"],
    }
    for other in [c, b]:
        centers = fit(a, other, candidates(a, other))
        rig = a["p"], centers, solve([a, c, b], centers)
        for k, d in scans.items():
            result = [
                s for v in d if (s := scores(v, rig, x, y, z, baseline)) is not None
            ]
            print(
                "eligible, eligible with stereo <210mm, all stereo <210mm",
                sum(test_gate(f, rig) for f in d),
                "of",
                len(d) * 144,
            )
            print(
                k,
                len(result),
                "median mm / fraction / stereo / left+projector / right+projector / shifted",
                np.median(result, axis=0).round(4),
            )


if __name__ == "__main__":
    main()
