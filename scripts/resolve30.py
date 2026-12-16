"""Resolution diagnostics in the rectified detector and physical patch."""

import numpy as np
from evidence30 import inputs


def edges(f, eye, baseline):
    p = f["P"]
    a = f["img"][eye].astype("f")
    y, x = np.mgrid[: a.shape[0] : 2, : a.shape[1] - 5 : 2]
    x = x + 2
    # Intersect sampled pixel rays with the nominal local plane.
    c = p[:, :3].T @ (np.array([eye * baseline, 0, 0]) - p[:, 3])
    r = np.stack([(x - 768) / 1320, (y - 632) / 1320, np.ones_like(x)], -1) @ p[:, :3]
    v = c - r * c[2] / r[:, :, 2:3]
    roi = (abs(v[:, :, :2]) < 35).all(2)
    d = a[y, x + 1] - a[y, x]
    span = a[y, x + 3] - a[y, x - 2]
    ok = roi & (abs(span) > 65) & (d * span > 0) & (abs(span) >= abs(d))
    for i in range(-2, 3):
        ok &= (a[y, x + i] > 2) & (a[y, x + i] < 246)
        if i:
            ok &= abs(a[y, x + i + 1] - a[y, x + i]) < abs(d)
    width = span[ok] / d[ok]
    if len(width) < 20:
        return None
    mm = np.linalg.norm(np.diff(v, axis=1), axis=2) * 0.5
    return [np.median(width), np.median(mm[roi[:, :-1]]), len(width)]


if __name__ == "__main__":
    baseline, views = inputs()
    for tag in "ab":
        a = [edges(f, i, baseline) for f in views if f["tag"] == tag for i in range(2)]
        v = np.array([x for x in a if x is not None])
        print(
            tag,
            len(v),
            "edge width px / mm per pixel / proxy mm",
            np.median(v[:, 0]),
            np.median(v[:, 1]),
            np.median(v[:, 0] * v[:, 1]),
        )

    y, x = np.mgrid[-35:35:0.2, -35:35:0.2].astype("f")
    support = np.zeros_like(x, dtype="u2")
    for f in views:
        u, v, w = [a * x + b * y + d for a, b, _, d in f["P"]]
        col = u * 1320 / w + 768
        row = v * 1320 / w + 632
        for eye in range(2):
            i = np.rint(col - eye * baseline * 1320 / w).astype(int)
            j = np.rint(row).astype(int)
            values = f["img"][eye, j.clip(0, 1263), i.clip(0, 1535)]
            ok = (
                (i >= 0)
                & (j >= 0)
                & (i < 1536)
                & (j < 1264)
                & (values > 3)
                & (values < 246)
            )
            if eye == 0:
                valid = ok
            else:
                valid &= ok
        phase = (col % 1 * 4).astype("u2") + 4 * (row % 1 * 4).astype("u2")
        support[valid] |= 1 << phase[valid]
    print(
        "p10/50/90 distinct left phase bins on plane",
        np.percentile(np.bitwise_count(support), [10, 50, 90]),
    )
