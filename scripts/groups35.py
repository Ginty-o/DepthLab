"""Collect independent costs per time block family in a common rigid local frame."""

import sys

import cv2
import numpy as np
from evidence30 import older
from joint31 import gpu
from rays32 import B
from rebuild34 import replay
from scan34 import load


def groups(archive, new, align):
    for b, views in (older(), replay(archive)):
        for fold in range(3):
            yield b, [v for v in views if v["fold"] == fold]
    with np.load(new) as poses, np.load(align) as t:
        inv = np.linalg.inv(t["T"])
        inputs = list(load("hdr33m", poses))
        for fold in range(4):
            yield (
                B,
                [
                    {"P": (f.pose @ inv).astype("f"), "img": f.images}
                    for i, f in zip(poses["idx"], inputs, strict=True)
                    if (i - 36) // 16 % 4 == fold
                ],
            )


def collect(archive, new, align, prefix):
    for i, (b, frames) in enumerate(groups(archive, new, align)):
        if len(frames) < 5:
            raise ValueError("insufficient frames")
        print(i, len(frames), flush=True)
        a = gpu(frames, b, 0.1, [-36, -36])
        with open(prefix + str(i) + ".npz", "xb") as f:
            np.savez(f, cost=a, n=len(frames), poses=np.stack([v["P"] for v in frames]))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    collect(*sys.argv[1:])
