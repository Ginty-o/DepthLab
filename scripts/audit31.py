"""Held-out vertical residual field, depth conditioning and target controls."""

import sys

import numpy as np
from adjust31 import bundle, score
from rig31 import SITES, fast, group, metrics, read, triangulate


def field(v):
    x, y = ((v[:, 0] - [768, 632]) / [768, 632]).reshape(-1, 2).T
    return np.stack([np.ones_like(x), x, y, x * x, x * y, y * y], 1)


def grid(v, residual):
    u, vv = (v[:, 0].reshape(-1, 2) / [384, 316]).astype(int).T
    labels = vv * 4 + u
    for k in np.unique(labels):
        e = residual.ravel()[labels == k]
        print(int(k), len(e), round(e.mean(), 4), round(np.std(e), 4))


def load(name):
    d = np.load("local/" + name + "31.npz")
    return (d["lenses"], d["R"], d["t"]), d["sites"]


def audit(paths):
    rig = fast()
    shared, sites = load("shared")
    train = np.concatenate([group("e84b"), group("e85a")])
    offsets = [bundle(group(name), rig)[1] - SITES for name in ("e84b", "e85a", "e86a")]
    print(
        "separate XY target offset correlation",
        np.corrcoef([x[:, :2].ravel() for x in offsets]).round(4),
    )
    print(
        "separate Z target offset correlation",
        np.corrcoef([x[:, 2] for x in offsets]).round(4),
    )
    test = np.concatenate([group("old"), group("e86a")])
    _points, dy = triangulate(train, rig)
    a = field(train)
    beta = np.linalg.solve(a.T @ a + np.eye(6), a.T @ dy.ravel())
    m = metrics(train, rig)
    # Learn only a diagnostic depth trend in the provisional 192 mm span.
    slope = np.polyfit(m[:, 0] - 375, m[:, 3], 1)
    print("span trend", slope, "vertical field coefficients", beta.round(4))
    _, res = triangulate(test, rig)
    print("left ROI id/count/signed vertical mean/std")
    grid(test, res)
    for name, v in [("old", group("old")), ("e86a", group("e86a"))] + [
        (p, read(p)[None]) for p in paths
    ]:
        _xyz, dy = triangulate(v, rig)
        m = metrics(v, rig)
        candidate = m[:, 3] - np.polyval(slope, m[:, 0] - 375)
        residual = dy.ravel() - field(v) @ beta
        print(
            name,
            "depth, raw vs trial dy RMS, span abs median",
            np.round(
                [
                    np.median(m[:, 0]),
                    np.sqrt(np.mean(dy**2)),
                    np.sqrt(np.mean(residual**2)),
                    np.median(abs(m[:, 3])),
                    np.median(abs(candidate)),
                ],
                5,
            ),
        )
        for label, r, s in [
            ("FAST", rig, SITES),
            ("sites", rig, sites),
            ("shared", shared, sites),
        ]:
            print(label, score(v, r, s).round(5))
    for z in [190, 300, 375, 450]:
        print(
            "depth, mm per .1 disparity px",
            z,
            round(0.1 * z * z / (1320 * np.linalg.norm(rig[2])), 5),
        )


if __name__ == "__main__":
    audit(sys.argv[1:])
