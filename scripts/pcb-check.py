"""Offline PCB sweep regression. Native coordinates, no scaling. Requires NumPy."""
import argparse
import csv
import itertools
from pathlib import Path
import numpy as np


def vertices(path):
    with open(path, encoding="ascii") as f:
        if f.readline().strip() != "ply" or f.readline().strip() != "format ascii 1.0":
            raise ValueError("expected DepthLab ASCII mesh")
        count = 0
        for line in f:
            if line.startswith("element vertex "):
                count = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        if not 0 < count <= 10_000_000:
            raise ValueError("empty or oversized")
        xyz = np.loadtxt(f, max_rows=count, usecols=(0, 1, 2), ndmin=2)
        if len(xyz) != count or not np.isfinite(xyz).all():
            raise ValueError("bad vertices")
        return xyz


def edges(points):
    """Reject a rectangle if any edge or corner lacks independent spatial support."""
    if len(points) < 200:
        return None
    # Search orientations on a sparse grid, then evaluate full-resolution support.
    sample = points[::max(1, len(points)//5000)]
    def rotate(deg):
        a = np.radians(deg)
        return np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    def area(angle):
        return np.prod(np.ptp(np.percentile(sample @ rotate(angle), [0.5, 99.5], axis=0), axis=0))
    angle = min(np.arange(-45, 45, 0.25), key=area)
    uv = points @ rotate(angle)
    lo, hi = np.percentile(uv, [0.1, 99.9], axis=0)
    if min(hi-lo) < 10:
        return None
    for axis in (0, 1):
        other = 1-axis
        for edge in (lo[axis], hi[axis]):
            coord = uv[np.abs(uv[:, axis]-edge) < 0.75, other]
            bins = np.histogram(coord, bins=24, range=(lo[other], hi[other]))[0]
            if (bins > 0).sum() < 21 or not bins[0] or not bins[-1]:
                return None
    return hi-lo


def inspect(path):
    a = vertices(path)
    x, y, z = a.T
    suspect = (x > -110) & (x < -50) & (y > 10) & (y < 110) & (z > 180) & (z < 275)
    # Fixed E114 neighborhood and plane are deliberately independent of nominal side length.
    roi = (x > -135) & (x < -53) & (y > -52) & (y < 2) & (abs(z+.226*x-1.07*y-306.63) < 9)
    n = np.array([-.226, 1.07, -1])
    u = np.array([-1., 0., .226])
    n /= np.linalg.norm(n)
    u /= np.linalg.norm(u)
    uv = a[roi] @ np.array([u, np.cross(n, u)]).T
    cells = len(np.unique(np.floor(uv), axis=0))
    print(path, "suspect vertices", sum(suspect), "ROI cells", cells)
    span = edges(uv)
    if span is None:
        print("Incomplete outline. No dimensional claim.")
    else:
        print("Apparent spans", span, "difference from 71", span-71, "verify physical edges")


def compare(before, after):
    def rows(path):
        with open(path, newline="") as f:
            return list(csv.DictReader(f))
    a, b = rows(before), rows(after)
    assert len(a) == len(b) and a
    for r, s in zip(a, b):
        assert (r["id"], r["tick"]) == (s["id"], s["tick"])
        if r != s:
            assert r["status"] == "lost" and s["status"] == "ok"
    for table in (a, b):
        frames = [r["status"] == "ok" for r in table if r["status"] != "control"]
        gaps = [len(list(g)) for ok, g in itertools.groupby(frames) if not ok]
        print(sum(frames), "/", len(frames), "longest withheld", max(gaps, default=0))


def synthetic():
    xy = np.stack(np.meshgrid(np.linspace(0,71,285), np.linspace(0,64,257)), axis=-1).reshape(-1,2)
    rot = np.array([[.8, .6], [-.6, .8]])
    assert np.allclose(sorted(edges(xy @ rot)), [64,71], atol=.3)
    assert edges(xy[xy.sum(axis=1) > 22] @ rot) is None
    assert edges(xy[:4]) is None


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--poses", nargs=2)
    parser.add_argument("mesh", nargs="*", type=Path)
    args = parser.parse_args()
    synthetic()
    if args.poses:
        compare(*args.poses)
    for mesh in args.mesh:
        inspect(mesh)
