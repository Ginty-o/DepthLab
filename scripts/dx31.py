"""Check continuous DX12 sampling against a CPU analytic bilinear evaluation."""

import numpy as np
from joint31 import gather, gpu, prepare
from phase31 import views


def check():
    b, d = views()
    sub = d[::9]
    for pitch, x0, y0 in [(0.05, -6, -30), (0.1, -36, -36)]:
        score = gpu(sub, b, pitch, [x0, y0])
        z, y, x = np.mgrid[:54, :720:21, :720:21].reshape(3, -1)
        xyz = np.stack([x0 + x * pitch, y0 + y * pitch, 1.8 - z * 0.16], 1)
        sums = np.zeros((2, len(x)))
        for f in sub:
            p = f["P"]
            u, v, w = (xyz @ p[:, :3].T + p[:, 3]).T
            l, a, *_ = gather(
                prepare(f["img"][0], 0), 1320 * u / w + 768, 1320 * v / w + 632
            )
            r, c, *_ = gather(
                prepare(f["img"][1], 0), 1320 * (u - b) / w + 768, 1320 * v / w + 632
            )
            sums += a * c * np.stack([2 * l * r, l * l + r * r + 0.08])
        err = abs(score[:, z, y, x] - sums)
        print(
            pitch, len(x), "mean/p99/max", err.mean(), np.percentile(err, 99), err.max()
        )
        assert err.mean() < 0.002 and np.percentile(err, 99) < 0.01


if __name__ == "__main__":
    check()
