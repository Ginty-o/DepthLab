"""Local interactive tolerance map. Uses measured IR maps to light a synthetic scene."""

import base64
import sys
from pathlib import Path

import cv2
import numpy as np
from hdr33 import fuse
from scene33 import optics, scene, surface


def make(path):
    if path.resolve().parent != Path("local").resolve() or path.suffix != ".html":
        raise ValueError("use local/NAME.html")
    rig = optics()
    y, x = np.mgrid[-10:10:0.25, -24:24:0.25].astype("f")
    truth = np.where(surface(x, y), -1.35, 0)
    edge = (
        cv2.morphologyEx(truth.astype("f"), cv2.MORPH_GRADIENT, np.ones((7, 7), "u1"))
        > 0
    )
    layers = []
    for schedule in [[650], [2000], [4000], [650, 2000, 4000, 2000]]:
        pairs = [scene(rig, i, schedule[i % len(schedule)], 1, 315) for i in range(12)]
        z, _, _ = fuse(pairs, x, y, np.arange(-2.1, 0.81, 0.1, dtype="f"), None)
        layers.append(abs(z - truth))
    html = Path(__file__).with_suffix(".html").read_text(encoding="utf-8-sig")
    with path.open("x", encoding="utf-8") as f:
        f.write(
            html.replace(
                "@DATA@",
                base64.b64encode(
                    np.stack([edge, *layers]).astype("<f4").tobytes()
                ).decode(),
            )
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    make(Path(sys.argv[1]))
