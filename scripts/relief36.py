"""Hold out additional scenes to measure fine relief preservation at equal sample sites."""

import cv2
import numpy as np
from bench36 import describe
from rays32 import B, F
from scene36 import BOUNDS, CENTERS, render
from stereo36 import match
from visibility36 import assess


def sweep(seeds):
    rows = []
    for seed in seeds:
        scene = render(seed)
        masks = []
        errors = []
        for regularize in [False, True]:
            a, b = [
                match(scene.pair, k, BOUNDS, 0.12, False, False, regularize)
                for k in (0, 1)
            ]
            ok = assess(a, b, CENTERS)[0]
            masks.append(ok)
            idx = tuple(
                np.rint(q + c).astype(int)
                for q, c in [(a.y, a.principal[1]), (a.x, a.principal[0])]
            )
            truth = scene.truth[idx]
            errors.append(a.h - truth)
        q = scene.pair.pose
        z = (a.distance - truth) * F * B / a.num
        x, y, _ = np.moveaxis(
            (np.stack([a.x * z / F, a.y * z / F, z], -1) - q[:, 3]) @ q[:, :3], -1, 0
        )
        roi = (abs(x) < 16) & (abs(y) < 7)
        fine = (x > -5.86) & (x < -4.64) & (y > -3.8) & (y < 0.8) & ~scene.side[idx]
        rows.append(np.stack([*errors, *masks, truth, fine, scene.side[idx]], -1)[roi])
    d = np.concatenate(rows)
    e0, e1, m0, m1, h, fine, side = d.T
    m0, m1, fine, side = [v.astype(bool) for v in [m0, m1, fine, side]]
    for label, area in [
        ("all", np.ones_like(m0)),
        ("fine", fine),
        ("side", side),
        ("plane", abs(h) < 0.001),
    ]:
        same = m0 & m1 & area
        print(label, "count, common", area.sum(), same.sum())
        for m, e in [(m0, e0), (m1, e1)]:
            print(
                describe(e[area], m[area]).round(6),
                "same p50/95 and signed bias",
                np.percentile(abs(e[same]), [50, 95]),
                np.median(e[same]),
            )
    ok = m0 & m1 & fine
    print(
        "small ridge true, wide, robust median",
        *[np.median(v[ok]) for v in [h, h + e0, h + e1]],
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    sweep(range(300, 324))
