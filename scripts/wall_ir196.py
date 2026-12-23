"""E196 stationary Wi-Fi IR comparison. A fixed wall patch and a broad range check."""

import sys
from pathlib import Path

import cv2 as cv
import numpy as np
from laser_records import records, require
from rig31 import fast, matrix, rect


def disparities(pair):
    # Same search area for single frames and averages, no prior on the winning shift.
    a, b = [image - cv.blur(image, (13, 13)) for image in pair]
    result = []
    for y in range(600, 1070 - 120 + 1, 44):
        for x in range(550, 980 - 120 + 1, 44):
            ref = a[y : y + 120, x : x + 120]
            search = b[y - 2 : y + 122, x - 214 : x + 120 - 16]
            score = cv.matchTemplate(search, ref, cv.TM_CCOEFF_NORMED)
            j, i = np.unravel_index(score.argmax(), score.shape)
            frac = 0.0
            if 0 < i < score.shape[1] - 1:
                u, v, w = map(float, score[j, i - 1 : i + 2])
                frac = 0.5 * (u - w) / min(-1e-6, w + u - 2 * v)
            result.append(214 - i - frac)
    return np.array(result)


def compare(path):
    frames = []
    for h, payload in records(path.read_bytes()):
        if h[:2] == (0, 16):
            im = cv.imdecode(np.frombuffer(payload, np.uint8), 0)
            require(
                im is not None and im.shape == (2528, 1536), "expected native stereo"
            )
            frames.append(im.reshape(2, 1264, 1536))
    data = np.stack(frames)
    lit = np.flatnonzero(data.mean((1, 2, 3)) > 3)
    require(
        np.array_equal(lit, np.arange(26, 33)) and len(frames) >= 53,
        "expected E196 pulse",
    )
    rig = fast()
    k = np.array([[1320.0, 0.0, 768.0], [0.0, 1320.0, 632.0], [0.0, 0.0, 1.0]])
    maps = [
        cv.initUndistortRectifyMap(matrix(l), l[4:], q, k, (1536, 1264), cv.CV_32FC1)
        for l, q in zip(rig[0], rect(rig))
    ]

    def sample(index):
        pair = data[index].mean(axis=0, dtype=np.float32)
        return np.stack([cv.remap(x, *m, cv.INTER_LINEAR) for m, x in zip(maps, pair)])

    def stats(pair):
        z = 1320 * np.linalg.norm(rig[2]) / disparities(pair)
        return int(((2500 < z) & (z < 3300)).sum()), round(np.median(z))

    avg = sample(lit)
    off = sample(np.r_[10:21, 42:53])
    print(
        path,
        "single hits",
        [stats(sample([i]))[0] for i in lit],
        "average (hits/64, median mm)",
        stats(avg),
        "average minus dark",
        stats(avg - off),
        "dark",
        stats(off),
    )


if __name__ == "__main__":
    for file in sys.argv[1:]:
        compare(Path(file))
