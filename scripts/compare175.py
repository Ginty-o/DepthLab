"""Offline E175 diagnostic for the two archived board orientations.

Rigid frame only. The caliper readings never take part in alignment. The
measured span excludes unsupported rows and includes all edge artifacts.
This script is optional and is never run by Studio.
"""
import argparse
from pathlib import Path

import numpy as np


def read_scan(path):
    # E174 fixed orthographic coordinates. Read in blocks for large meshes.
    with path.open("rb") as f:
        header = [next(f).strip() for _ in range(10)]
        if header[9] != b"end_header" or not header[3].startswith(b"element vertex "):
            raise ValueError("Expected native DepthLab PLY")
        left = int(header[3].split()[-1])
        result = []
        while left:
            m = min(300000, left)
            v = np.loadtxt(f, max_rows=m, ndmin=2)
            if v.shape != (m, 3):
                raise ValueError("Incomplete vertex table")
            x, y, z = v.T
            a = x * .97657597 - y * .21517291 - 306.03615644
            b = x * .08737154 + y * .39654132 + z * .91384965 + 39.86959041
            v = np.c_[
                a * .60399245 - b * .79699004,
                a * .79699004 + b * .60399245,
                -x * .19663569 - y * .8924436 + z * .40605271 - 245,
            ]
            result.append(v[(np.abs(v) < [60, 60, 18]).all(axis=1)])
            left -= m
    return np.concatenate(result)


def frame(v, hub):
    # Fixed approximate centers, in-plane rotation and slopes from inspection.
    if hub:
        center, angle, slope = [.6, .9, .76], -.009, [.018, -.15]
    else:
        center, angle, slope = [-1.3, -6.8, -4.54], .527, [.012, -.036]
    a = np.array([np.cos(angle), np.sin(angle), 0])
    normal = np.array([-slope[0], -slope[1], 1.])
    for _ in range(4):
        normal /= np.linalg.norm(normal)
        b = np.cross(normal, a)
        b /= np.linalg.norm(b)
        x, y, z = np.stack([np.cross(b, normal), b, normal]) @ (v - center).T
        radius = np.maximum(abs(x), abs(y))
        sel = (radius > 31.9) & (radius < 34.5) & (abs(z) < .55)
        if sel.sum() < 100:
            raise ValueError("Insufficient measured rim")
        p = np.c_[v[sel, :2] - center[:2], np.ones(sel.sum())]
        slopes = np.linalg.lstsq(p, v[sel, 2], rcond=None)[0]
        normal = np.r_[-slopes[:2], 1.]
        center[2] = slopes[2]
    print("Rim vertex count", sel.sum(), "absolute residual p50 p90 mm",
          np.percentile(abs(z[sel]), [50, 90]).round(3))
    return x, y, z


def spans(u, t, z, gate):
    sel = (abs(z) < gate) & (abs(u) > 29) & (abs(u) < 39) & (abs(t) < 28)
    a, b = u[sel], t[sel]
    result = []
    for i in range(-28, 28):
        q = a[(b >= i) & (b < i + 1)]
        if (q < 0).sum() >= 4 and (q > 0).sum() >= 4:
            result.append(q.max() - q.min())
    return np.asarray(result)


def evaluate(v, hub=False):
    x, y, z = frame(v, hub)
    for u, t, axis, reference in [(x, y, "horizontal", 71.65), (y, x, "vertical", 72.)]:
        for gate in [.30, .55, .80]:
            r = spans(u, t, z, gate)
            if r.size:
                print(axis, "gate", gate, "paired strips", r.size,
                      "p10 p50 p90 mm", np.percentile(r, [10, 50, 90]).round(3),
                      "median minus caliper mm", round(float(np.median(r) - reference), 3))
            else:
                print(axis, gate, "no supported strips")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--hub", type=Path, help="D27.5 EXStar PLY")
    ap.add_argument("scans", type=Path, nargs="*", help="E174 or E175 Scan 02 PLY")
    args = ap.parse_args()
    if args.hub:
        from reference28 import reference
        evaluate(reference(args.hub)[0], True)
    for path in args.scans:
        print(path.parent.name, path.name)
        evaluate(read_scan(path))
