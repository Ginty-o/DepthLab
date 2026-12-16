"""D34 moving bracket. Independently register each usable pair to one common basis."""

import sys
from pathlib import Path

import cv2
import numpy as np
from motion33 import align, flatten, support
from physical33 import rapid, rectified


def register(name, out):
    data, raw = rapid(name)
    anchor = next(rectified(data, [92]))
    flat0 = list(flatten(anchor, support(anchor)))
    rows = []
    poses = []
    for i, imgs in zip(
        np.flatnonzero(raw), rectified(data, np.flatnonzero(raw)), strict=True
    ):
        cv2.setRNGSeed(34)
        try:
            p = support(imgs)
            t, n, e = align(flat0, list(flatten(imgs, p)))
        except ValueError as exc:
            print("rejected", i, exc, flush=True)
            continue
        rows.append([i, raw[i], n, e, *t[:2, 3]])
        poses.append(p @ t)
    if len(rows) < 6:
        raise ValueError("too few registered pairs")
    a = np.array(rows)
    print("registered", len(rows), "median match residual", np.median(a[:, 3]))
    with Path(out).open("xb") as f:
        ids = a[:, 0].astype(int)
        np.savez(
            f,
            rows=a,
            poses=poses,
            idx=ids,
            source=name,
            frame_ids=[data[0][i][0] for i in ids],
        )


if __name__ == "__main__":
    cv2.setNumThreads(2)
    register(*sys.argv[1:])
