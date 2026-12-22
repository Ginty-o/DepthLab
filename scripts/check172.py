"""Offline cross-view consistency of two Studio trajectories on identical RootSIFT matches.

Run after links38.py using the original pose CSV to generate the links.
Measurements share the recorded cameras and calibration. No ground truth is assumed.
"""
import csv
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def read(path):
    poses = {}
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            key = int(row["id"])
            if poses and key <= next(reversed(poses)):
                raise ValueError("single-take ordered unique frame IDs required")
            values = ("tx", "ty", "tz", "qx", "qy", "qz", "qw")
            pose = np.array([float(row[k] or "nan") for k in values])
            poses[key] = (int(row["tick"]), pose)
    return poses


def check(reference, replay, links):
    original = read(reference)
    updated = read(replay)
    with np.load(links, allow_pickle=False) as bundle:
        ids, edges = bundle["ids"], bundle["edges"]
    if not len(edges) or not np.isfinite(edges).all():
        raise ValueError("need finite paired 3D landmarks")
    missing = len(original.keys() - updated.keys())
    print(f"{len(original)} original frames, {missing} absent from replay trace")
    scores = []
    total = 0
    for i, j in np.unique(edges[:, :2], axis=0):
        total += 1
        block = edges[(edges[:, 0] == i) & (edges[:, 1] == j)]
        projected = []
        for index, points in [(i, block[:, 2:5]), (j, block[:, 5:8])]:
            if not 0 <= int(index) == index < len(ids):
                raise ValueError("invalid frame index")
            key = int(ids[int(index)])
            tick, a = original[key]
            if key not in updated:
                break
            other, b = updated[key]
            if tick != other or not np.isfinite(a).all():
                raise ValueError(f"invalid reference or clock mismatch at frame {key}")
            if not np.isfinite(b).all():
                break
            local = Rotation.from_quat(a[3:]).inv().apply(points - a[:3])
            projected.append(Rotation.from_quat(b[3:]).apply(local) + b[:3])
        if len(projected) == 2:
            delta = [block[:, 2:5] - block[:, 5:8], projected[0] - projected[1]]
            scores.append(np.linalg.norm(np.median(delta, axis=1), axis=1))
    print(f"{len(scores)}/{total} common view pairs, {total-len(scores)} withheld")
    if not scores:
        raise ValueError("no common pairs")
    for label, values in zip(("original", "replay"), np.array(scores).T):
        median, p90, worst = np.percentile(values, [50, 90, 100])
        print(f"{label} median {median:.3f}, p90 {p90:.3f}, max {worst:.3f} mm, "
              f">5 mm {sum(values > 5)}, >10 mm {sum(values > 10)}")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        raise SystemExit("check172.py original.poses.csv replay.csv links.npz")
    check(*map(Path, sys.argv[1:]))
