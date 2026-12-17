"""Offline diagnostic. Use changing viewpoints to test disposable coverage cells."""

import csv
import sys
from pathlib import Path

import numpy as np
from fit29 import apply
from rig31 import fast, rect
from scipy.spatial.transform import Rotation
from support151 import report, views, windows


def transform(row, axes):
    if row["status"] != "ok" or row["take"] != "1":
        raise ValueError("missing single-take pose")
    t = np.array([float(row[k]) for k in ["tx", "ty", "tz", "qx", "qy", "qz", "qw"]])
    r = Rotation.from_quat(t[3:]).as_matrix().T
    return np.column_stack((r @ axes, -r @ t[:3]))


def projection(t, points):
    x, y, z = apply(t, points).T
    u = x * 1320 / np.maximum(z, 1) + 768
    v = y * 1320 / np.maximum(z, 1) + 632
    idx = np.rint(u / 8).astype(int) + np.rint(v / 8).astype(int) * 194
    return idx, z, (u > 1) & (u < 1534) & (v > 1) & (v < 1262) & (z > 50)


def tally(records, poses, stats):
    xyz = stats["xyz"]
    seen, behind, front, agree = np.zeros((4, len(xyz)), int)
    for frame, (fid, tick, v) in enumerate(records):
        if frame % 12 != 1:
            continue
        t = poses[fid, tick]
        idx, z, valid = projection(t, v)
        # Inputs are within the recorded field of view. Allow rounding at its border.
        depth = np.full(194 * 160, np.inf, "f")
        if idx.min() < 0 or idx.max() >= len(depth):
            raise ValueError("bad projection")
        np.minimum.at(depth, idx, z)
        key, z, valid = projection(t, xyz)
        d = depth[key.clip(0, len(depth) - 1)]
        # Exclude frames close to the last sample that represents this cell.
        ok = valid & (abs(stats["end"] - frame) > 10) & np.isfinite(d)
        seen += ok
        behind += ok & (d - z > 25)
        front += ok & (d - z < -25)
        agree += ok & (abs(d - z) < 12)
    return seen, behind, front, agree


def retain(count, seen, behind, agree):
    # Only a farther observed surface argues that the query is in empty space.
    # A nearer surface may hide a real point. Preserve recurrent occluded surfaces.
    tested = seen >= 5
    return ((count >= 6) & ~(tested & (behind > 0.5 * seen))) | (
        (count >= 2) & tested & (agree > 0.6 * seen)
    )


def save(dst, v):
    with dst.open("x") as f:
        print(
            "ply",
            "format ascii 1.0",
            "comment filtered coverage diagnostic in mm",
            f"element vertex {len(v)}",
            "property float x",
            "property float y",
            "property float z",
            "end_header",
            sep=chr(10),
            file=f,
        )
        np.savetxt(f, v, fmt="%.5f")


def run(source, trace, cells, cam, dst):
    axes = rect(fast())[0]
    with trace.open() as f:
        poses = {
            (int(r["id"]), int(r["tick"])): transform(r, axes)
            for r in csv.DictReader(f)
            if r["status"] == "ok"
        }
    with np.load(cells) as file:
        stats = dict(file)
    seen, behind, front, agree = tally(views(source), poses, stats)
    keep = retain(stats["count"], seen, behind, agree)
    xyz = stats["xyz"]
    v = apply(np.linalg.inv(np.load(cam)), xyz)
    pcb = (abs(v[:, :2]) < 36).all(1) & (v[:, 2] > -7) & (v[:, 2] < 2)
    print("all", len(keep), "retained", keep.sum())
    for roi in [*windows(xyz), pcb]:
        m = roi & (seen >= 5)
        print(
            "cells, tested, majority farther, nearer, agreeing, retention",
            roi.sum(),
            m.sum(),
            *((n[m] > 0.5 * seen[m]).sum() for n in (behind, front, agree)),
            keep[roi].mean(),
        )
    save(dst, xyz[keep])
    report(stats, dst.with_suffix(".png"), keep)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
