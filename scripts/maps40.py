"""Bounded-depth native correspondence from coarse seeds for arbitrary surfaces."""

import struct
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from align38 import corrections
from stereo39 import choose, refine
from sweep25 import load


def native(images, baseline, coarse):
    # Rectified 2:1 pyramid. Only measured pixels near trusted seeds are eligible.
    h, w = images[0].shape
    prior = cv2.resize(coarse, (w, h), interpolation=cv2.INTER_NEAREST)
    out = np.zeros_like(prior)
    for y in range(0, h, 160):
        for x in range(0, w, 192):
            stop = min(x + 192, w)
            end = min(y + 160, h)
            d = prior[y:end, x:stop]
            valid = (d > 155) & (d < 550)
            if valid.sum() < 120:
                continue
            quant = np.percentile(1320 * baseline / d[valid], [2, 98])
            lo = max(1, int(quant[0]) - 7)
            span = int(np.ceil((quant[1] - lo + 7) / 16)) * 16
            left = max(lo, x - span - 8)
            right = min(w, stop + span + 8)
            if right - left < span + 16:
                continue
            sl = slice(max(0, y - 7), min(h, end + 7))
            l = images[0, sl, left:right]
            r = images[1, sl, left - lo : right - lo]

            def match(a, b, thin, span=span):
                return (
                    cv2.StereoSGBM_create(
                        0,
                        span,
                        3 if thin else 5,
                        P1=54 if thin else 160,
                        P2=240 if thin else 800,
                        uniquenessRatio=12,
                        disp12MaxDiff=1,
                        speckleWindowSize=20,
                        speckleRange=1,
                    )
                    .compute(a, b)
                    .astype("f")
                    / 16
                )

            # Tiled search with halos. The ownership rectangle is disjoint.
            wide = match(l, r, False)
            small = match(l, r, True)
            rev = match(r[:, ::-1], l[:, ::-1], True)[:, ::-1]
            mixed, _sharp = choose(wide, small, rev, 0.0)
            y0 = y - sl.start
            if stop <= left:
                continue
            j = slice(y0, y0 + end - y)
            i = slice(max(x, left) - left, stop - left)
            z = 1320 * baseline / (lo + mixed[j, i])
            ok = (
                (mixed[j, i] > 0)
                & (l[j, i] > 3)
                & (l[j, i] < 248)
                & (abs(z - prior[y:end, max(x, left) : stop]) < 2.5)
            )
            out[y:end, max(x, left) : stop] = np.where(ok, z, 0)
    return out


def archive(src, maps, graph, out, limit=96, full=False):
    b, frames = load(src)
    if not 6 <= limit <= 600 or len(frames) < 6:
        raise ValueError("need at least six views and a limit of 6 to 600")
    with np.load(maps / "links.npz") as original:
        if not np.array_equal(frames["id"], original["ids"]):
            raise ValueError("mismatched depth maps")
    picks = np.rint(np.linspace(0, len(frames) - 1, min(len(frames), limit))).astype(
        int
    )
    g = corrections(frames["id"][picks], graph)
    poses = frames["P"][picks] @ np.linalg.inv(g)

    def depth(k):
        d = np.load(maps / f"{k}.npy")
        if full:
            return native(frames[k]["img"], b, d)
        # A reciprocal half-scale result with local subpixel refinement.
        l, r = [
            cv2.resize(img, (768, 632), interpolation=cv2.INTER_AREA)
            for img in frames[k]["img"]
        ]
        seed = np.where(d > 0, 660 * b / np.maximum(1, d), 0)
        sharp = np.abs(d - cv2.medianBlur(d, 5)) > 0.6
        disp, _ = refine(l, r, seed, sharp)
        return np.where((d > 155) & (d < 550), 660 * b / np.maximum(1, disp), 0)

    with out.open("xb") as f, ThreadPoolExecutor(4) as pool:
        f.write(struct.pack("<8sII", b"DLVOL040", len(picks), 2 if full else 1))
        # Batches avoid retaining unbounded full-size frames on disk stalls.
        for first in range(0, len(picks), 8):
            for i, z in enumerate(
                pool.map(depth, picks[first : first + 8]), start=first
            ):
                f.write(poses[i].astype("<f4").tobytes())
                f.write(z.astype("<f4").tobytes())
                if i % 20 == 0:
                    print(
                        i, len(picks), np.count_nonzero(z), "depth samples", flush=True
                    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    archive(*map(Path, sys.argv[1:5]), int(sys.argv[5]), "--native" in sys.argv)
