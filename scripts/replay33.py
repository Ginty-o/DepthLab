"""Fixed-exposure negative control for D33. Operates on D32 files only."""

import argparse
import csv
from pathlib import Path

import cv2
import numpy as np
from hdr33 import Pair, fuse
from plane32 import frames, maps
from rays32 import B, F, plane


def load(name, save=None):
    mono = frames(name)
    ref = plane(name[-1])
    pose = np.eye(3, 4, dtype="f")
    # Coarse depth seed, without a spatial plane constraint.
    pose[:, 3] = [B / 2, 0, round(B * F / ref["p"][2])]
    pulses = []
    for eye in mono:
        val = np.array([r[3][::8, ::8].mean() for r in eye])
        if abs(val[-7:].mean() - val[5:12].mean()) > 1:
            raise ValueError("check return to ambient")
        pulses.append(val > val[5:12].mean() * 1.5 + 1)
    if not np.array_equal(*pulses) or pulses[0].sum() < 4:
        raise ValueError("different pulse supports")
    on = np.flatnonzero(pulses[0])
    if on.min() < 14 or on.max() > 30 or not (np.diff(on) == 1).all():
        raise ValueError("invalid pulse interval")
    ok = np.zeros(len(pulses[0]), bool)
    ok[on[1:-1]] = True
    if save:
        with (save / (name + ".csv")).open("x", newline="") as fp:
            w = csv.writer(fp)
            w.writerow(
                [
                    "pair",
                    "id",
                    "tick",
                    "raw_exposure_request",
                    "gain_request",
                    "mode",
                    "lit_observed",
                    "eligible",
                    "evidence",
                ]
            )
            for i, (fid, tick, _, _) in enumerate(mono[0]):
                w.writerow(
                    [
                        i,
                        fid,
                        tick,
                        2000,
                        400,
                        "reference",
                        int(pulses[0][i]),
                        int(ok[i]),
                        "fixed profile + brightness window",
                    ]
                )
    cams = list(maps())
    pairs = []
    for i in np.flatnonzero(ok):
        channel = tuple(
            cv2.remap(eye[i][3], *xy, cv2.INTER_LINEAR)
            for eye, xy in zip(mono, cams, strict=True)
        )
        fid, tick = mono[0][i][:2]
        pairs.append(Pair(fid, tick, 2000, 400, True, pose, channel, ((768, 632),) * 2))
    return pairs, ref["p"]


def check(name, save, compare=False):
    pairs, p = load(name, save)
    z0 = pairs[0].pose[2, 3]
    y, x = np.mgrid[-22:22:0.25, -28:28:0.25].astype("f")
    # Independent rays through each XY site, evaluated against the fitted plane.
    ref = (B * F - F * p[0] * (x + B / 2) - F * p[1] * y) / p[2]
    if len(pairs) < 4:
        raise ValueError("two groups need at least two clean pairs each")
    for k, group in enumerate([pairs[::2], pairs[1::2], pairs]):
        z, _, _ = fuse(group, x, y, np.arange(-6, 6.01, 0.1, dtype="f"), 1.7)
        err = abs(z + z0 - ref)
        print(
            name,
            len(group),
            "valid, median / p90 mm vs same-take fit",
            round(float(np.isfinite(z).mean()), 4),
            np.nanpercentile(err, [50, 90]).round(4),
        )
        if k == 2:
            if compare:
                for sigma in (3.5, 6.5, 10):
                    wide, _, _ = fuse(
                        group, x, y, np.arange(-6, 6.01, 0.1, dtype="f"), sigma
                    )
                    print(
                        "wide",
                        sigma,
                        "support",
                        round(float(np.isfinite(wide).mean()), 4),
                        "median/p90",
                        np.nanpercentile(abs(wide + z0 - ref), [50, 90]).round(4),
                    )
            continue
        if k == 0:
            first = z
        else:
            print(
                "repeat p50/90 mm", np.nanpercentile(abs(first - z), [50, 90]).round(4)
            )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", type=Path)
    parser.add_argument("--compare", action="store_true")
    args = parser.parse_args()
    if args.save:
        args.save.mkdir()
    cv2.setNumThreads(1)
    for tag in "abcd":
        check("plane32" + tag, args.save, args.compare)
