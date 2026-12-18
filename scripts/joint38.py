"""Fuse infrared and RGB-D constraints on a common time line of gyro-seeded poses."""

import sys
from pathlib import Path

import numpy as np
from graph38 import PIVOT, error, eye, load_trace, move, residual, sample, save, solve


def split(source):
    with np.load(source) as f:
        ids = f["ids"].astype(int)
        edges = f["edges"]
    if ids.ndim != 1 or len(ids) < 5 or np.any(np.diff(ids) <= 0):
        raise ValueError("expected increasing frame IDs")
    if edges.ndim != 2 or edges.shape[1] != 8 or not np.isfinite(edges).all():
        raise ValueError("invalid correspondences")
    i, j = edges[:, :2].astype(int).T
    if (
        np.any(i < 0)
        or np.any(i >= j)
        or np.any(j >= len(ids))
        or not np.array_equal(edges[:, :2], np.c_[i, j])
    ):
        raise ValueError("invalid link IDs")
    held = (i * 47 + j * 31) % 5 == 0
    return ids, edges[~held], edges[held]


def remap(edge, old, new):
    a = edge.copy()
    a[:, :2] = np.searchsorted(new, old[edge[:, :2].astype(int)])
    return a


def fit(rgb, ir, *, relax=False, studio=None):
    ids = np.union1d(rgb[0], ir[0])
    a, b = [remap(s[1], s[0], ids) for s in (rgb, ir)]
    if len(np.unique(a[:, :2])) < len(rgb[0]) * 0.68:
        raise ValueError("too little color support")
    if len(np.unique(b[:, :2])) < len(ir[0]) * 0.68:
        raise ValueError("too little stereo support")
    train = np.vstack((a, b))
    seen = ids[np.unique(train[:, :2]).astype(int)]
    if np.max(np.diff(np.r_[ids[0], seen, ids[-1]])) > 160:
        raise ValueError("unconstrained gap exceeds four seconds at 40 Hz")
    weights = np.r_[np.ones(len(a)), np.full(len(b), 0.28)]
    if relax and (len(seen) < len(ids) * 0.90 or np.max(np.diff(seen)) > 40):
        raise ValueError("weakly linked trajectory cannot relax its motion prior")
    t = solve(len(ids), train, 0.3 if relax else 1.0, weights=weights, studio=studio)
    return ids, t


def score(ids, t, data):
    old, _, held = data
    if len(held) < 10 or len(np.unique(held[:, :2], axis=0)) < 3:
        raise ValueError("insufficient independent pairs")
    return np.stack((error(eye(len(old)), held), error(sample(ids, t, old), held)))


def revisit(ids, transforms, data):
    """Record gross conflicts even when the median looks excellent."""
    old, train, held = data
    pose = sample(ids, transforms, old)
    report = []
    for block in (train, held):
        d = np.linalg.norm(residual(pose, block), axis=1)
        i, j = block[:, :2].astype(int).T
        far = (old[j] - old[i]) > np.ptp(old) / 4
        bad = d > 10
        if not np.isfinite(d).all() or bad.mean() > 0.01:
            raise ValueError("too many gross trajectory conflicts")
        long = far & (d < 3)
        if long.sum() < 10:
            raise ValueError("insufficient long-baseline agreement")
        report.append(
            [len(d), bad.sum(), len(np.unique(block[bad, :2], axis=0)), long.sum()]
        )
    return np.asarray(report)


def run(rgb, ir, trace, out, *, relax=False):
    if out.with_suffix(".csv").exists() or out.with_suffix(".npz").exists():
        raise ValueError("choose a new output stem")
    data = [split(src) for src in (rgb, ir)]
    ok = [int(r["id"]) for r in load_trace(trace) if r["status"] == "ok"]
    if not ok or any(s[0][0] < ok[0] - 40 or s[0][-1] > ok[-1] + 40 for s in data):
        raise ValueError("unmatched scan")

    ids, t = fit(*data, relax=relax)
    scores = np.stack([score(ids, t, d) for d in data])
    print("RGB and IR test residuals, initial and joint", scores.round(3), flush=True)
    delta = move(t, np.tile(PIVOT, (len(t), 1))) - PIVOT
    steps = np.linalg.norm(np.diff(delta, axis=0), axis=1)
    print("p50/95/max step", np.percentile(steps, [50, 95, 100]).round(3))
    if (
        not np.isfinite(t).all()
        or np.linalg.norm(delta, axis=1).max() > 40
        or np.any(scores[:, 1, :2] >= scores[:, 0, :2])
    ):
        raise ValueError("single camera regression")
    if (
        np.max(steps / np.diff(ids)) > 3
        or ids[0] - ok[0] > 160
        or ok[-1] - ids[-1] > 160
    ):
        raise ValueError("corrections too abrupt or missing endpoints")
    checks = np.stack([revisit(ids, t, d) for d in data])
    print(
        "RGB and IR fit/test counts, >10 mm, conflicting pairs, supported revisits",
        checks,
    )
    save(trace, out.with_suffix(".csv"), ids, t)
    with out.with_suffix(".npz").open("xb") as f:
        np.savez(f, ids=ids, t=t, scores=scores, checks=checks)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
