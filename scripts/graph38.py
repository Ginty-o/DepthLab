"""Rigid loop corrections of measured trajectories. Translation in mm."""

import csv
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
from links38 import load_trace, matrix
from scipy import sparse
from scipy.sparse.linalg import spsolve
from scipy.spatial.transform import Rotation, Slerp

PIVOT = np.array([0.0, 0.0, 300.0])


def move(t, p):
    return (t[:, :3, :3] @ p[..., None])[..., 0] + t[:, :3, 3]


def eye(n):
    return np.repeat(np.eye(4)[None], n, axis=0)


def residual(T, e):
    return move(T[e[:, 0].astype(int)], e[:, 2:5]) - move(
        T[e[:, 1].astype(int)], e[:, 5:8]
    )


def skew(a):
    x, y, z = a.T
    b = np.zeros_like(x)
    return np.stack([b, -z, y, z, b, -x, -y, x, b], 1).reshape(-1, 3, 3)


def solve(n, e, scale=1.0, initial=None, weights=None, studio=None):
    """Cauchy loss on 3D correspondences. Preserve local visual-inertial increments in weak sections."""
    t = eye(n) if initial is None else initial.copy()
    i, j = e[:, :2].astype(int).T
    if np.any(i < 0) or np.any(i >= j) or np.any(j >= n) or not np.isfinite(e).all():
        raise ValueError("invalid links")
    if studio and initial is None:
        weighted = np.c_[e, np.ones(len(e)) if weights is None else weights].astype(
            "<f8"
        )
        payload = struct.pack("<IId", n, len(e), scale) + weighted.tobytes()
        result = subprocess.run(
            [studio, "--pose-graph"], input=payload, stdout=subprocess.PIPE, check=False
        )
        if result.returncode == 0 and len(result.stdout) == n * 16 * 8:
            poses = np.frombuffer(result.stdout, "<f8").reshape(n, 4, 4).copy()
            if np.isfinite(poses).all() and np.array_equal(poses[0], np.eye(4)):
                print("Rust pose graph", n, "views", flush=True)
                return poses
        print("Pose graph falling back to reference solver", flush=True)
    cols = np.column_stack(
        (i[:, None] * 6 + np.arange(6), j[:, None] * 6 + np.arange(6))
    )
    ix = np.repeat(cols, 3, axis=0).ravel()
    ptr = np.arange(len(ix) // 12 + 1) * 12
    _, pair_index, pair_counts = np.unique(
        i * n + j, return_inverse=True, return_counts=True
    )
    support = pair_counts[pair_index.ravel()]
    # Limit influence of near-duplicate views and repeated patterns.
    norm = np.minimum(1.0, 30 / support)
    if weights is not None:
        norm *= weights
    diff = sparse.diags([-np.ones(n - 1), np.ones(n - 1)], [0, 1], shape=(n - 1, n))
    pri = sparse.kron(diff, sparse.diags([4.0, 4.0, 4.0, 1.0, 1.0, 1.0])).tocsr()
    reg = (pri.T @ pri) * scale
    for cut in [20, 8, 3, 1.6, 0.9, 0.65, 0.5, 0.45]:
        x = move(t[i], e[:, 2:5])
        y = move(t[j], e[:, 5:8])
        d = x - y
        w = norm / (1 + (d * d).sum(1) / cut**2)
        mid = (x + y) * 0.5 - PIVOT
        jac = np.concatenate(
            (-skew(mid) / 150.0, np.broadcast_to(np.eye(3), (len(i), 3, 3))), axis=2
        )
        vals = np.concatenate([jac, -jac], axis=2) * np.sqrt(w)[:, None, None]
        a = sparse.csr_matrix((vals.ravel(), ix, ptr), shape=(len(i) * 3, 6 * n))
        prev = np.c_[
            Rotation.from_matrix(t[:, :3, :3]).as_rotvec() * 150,
            move(t, np.tile(PIVOT, (n, 1))) - PIVOT,
        ].ravel()
        h = a.T @ a + reg + sparse.eye(n * 6) * 1e-6
        g = a.T @ (d * np.sqrt(w[:, None])).ravel() + reg @ prev
        inc = np.r_[np.zeros(6), spsolve(h.tocsr()[6:, 6:], -g[6:])].reshape(-1, 6)
        update = eye(n)
        update[:, :3, :3] = Rotation.from_rotvec(inc[:, :3] / 150.0).as_matrix()
        update[:, :3, 3] = inc[:, 3:] + PIVOT - update[:, :3, :3] @ PIVOT
        t = update @ t
    return t


def sample(ids, t, k):
    k = np.clip(k, ids[0], ids[-1])
    result = eye(len(k))
    result[:, :3, :3] = Slerp(ids, Rotation.from_matrix(t[:, :3, :3]))(k).as_matrix()
    v = move(t, np.tile(PIVOT, (len(t), 1)))
    result[:, :3, 3] = (
        np.stack([np.interp(k, ids, x) for x in v.T], 1) - result[:, :3, :3] @ PIVOT
    )
    return result


def save(trace, out, ids, t):
    rows = load_trace(trace)
    keys = np.array([int(r["id"]) for r in rows])
    if not np.isin(ids, keys).all() or np.any(np.diff(keys) <= 0):
        raise ValueError("mismatched trace")
    d = sample(ids, t, keys)
    for row, c in zip(rows, d, strict=True):
        if row["status"] != "ok":
            continue
        r, v = matrix(row)
        vals = np.r_[
            c[:3, :3] @ v + c[:3, 3], Rotation.from_matrix(c[:3, :3] @ r).as_quat()
        ]
        for name, value in zip(
            ("tx", "ty", "tz", "qx", "qy", "qz", "qw"), vals, strict=True
        ):
            row[name] = f"{value:.10g}"
    with out.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def error(t, e):
    return np.percentile(np.linalg.norm(residual(t, e), axis=1), [50, 90, 99])


def run(src, trace, stem):
    with np.load(src) as f:
        ids = f["ids"]
        e = f["edges"]
    i, j = e[:, :2].astype(int).T
    held = (i * 47 + j * 31) % 5 == 0
    if held.sum() < 10 or len(np.unique(e[~held, :2])) < len(ids) * 0.68:
        raise ValueError("insufficient graph support")
    train = e[~held]
    t = solve(len(ids), train)
    prior = error(eye(len(ids)), e[held])
    now = error(t, e[held])
    delta = move(t, np.tile(PIVOT, (len(t), 1))) - PIVOT
    print(
        "held-out correspondences",
        held.sum(),
        "p50/90/99 mm",
        prior.round(3),
        now.round(3),
        "max move",
        np.linalg.norm(delta, axis=1).max().round(3),
        "peak step",
        np.linalg.norm(np.diff(delta, axis=0), axis=1).max().round(3),
    )
    if now[0] >= prior[0] or now[1] >= prior[1] or not np.isfinite(t).all():
        raise ValueError("no improvement in both median and p90")
    save(trace, stem.with_suffix(".csv"), ids, t)
    with stem.with_suffix(".npz").open("xb") as f:
        np.savez(f, ids=ids, t=t)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
