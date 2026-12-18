"""Rigid visual-inertial adjustment with analytic elimination of shared 3D landmarks."""

import sys
from pathlib import Path

import numpy as np
from graph38 import PIVOT, eye, move, save, skew
from gyro39 import motion
from joint38 import fit, remap, revisit, score, split
from scipy import sparse
from scipy.sparse.linalg import spsolve
from scipy.spatial.transform import Rotation


def tracks(e):
    # An observed 3D feature is referenced verbatim in each two-view link.
    nodes, key = np.unique(
        np.vstack((e[:, [0, 2, 3, 4]], e[:, [1, 5, 6, 7]])), axis=0, return_inverse=True
    )
    if not len(nodes):
        raise ValueError("empty tracks")
    parent = np.arange(len(nodes))

    def root(j):
        while parent[j] != j:
            parent[j] = parent[parent[j]]
            j = parent[j]
        return j

    for i, j in key.reshape(2, -1).T:
        u, v = root(i), root(j)
        if u != v:
            parent[v] = u
    group = np.array([root(i) for i in range(len(nodes))])
    # Ambiguous merges (multiple observations in one view) cannot vote.
    camera = nodes[:, 0].astype(int)
    _, ind, num = np.unique(
        group * (camera.max() + 1) + camera, return_index=True, return_counts=True
    )
    keep = ~np.isin(group, group[ind[num > 1]])
    _, labels = np.unique(group[keep], return_inverse=True)
    return nodes[keep], labels.ravel()


def adjustment(t, train, imu, strength=8.0):
    nodes = []
    indexes = []
    weights = []
    offset = 0
    for x, factor in zip(train, [1.0, 0.28], strict=True):
        v, label = tracks(x)
        if len(v) < 20:
            raise ValueError("insufficient unambiguous landmarks")
        indexes.append(label + offset)
        offset += label.max() + 1
        nodes.append(v)
        weights.append(np.full(len(v), factor))
    points = np.vstack(nodes)
    view = points[:, 0].astype(int)
    label = np.concatenate(indexes)
    scale = np.concatenate(weights)
    n = len(t)
    print(offset, "landmarks from", len(points), "distinct measurements", flush=True)
    # Keep well-supported link estimates at abrupt changes. An ordinary
    # smoothness prior smears a sudden tracking slip across nearby frames.
    initial = t.copy()
    jump = np.linalg.norm(np.diff(move(t, np.tile(PIVOT, (n, 1))), axis=0), axis=1)
    anchor = np.clip(
        (np.maximum(np.r_[0, jump], np.r_[jump, 0]) - 1.2) * 8.0, 0.0, 60.0
    )
    anchor += 2.0
    pose, gyro, good, _ = imu
    diff = sparse.diags([-np.ones(n - 1), np.ones(n - 1)], [0, 1], shape=(n - 1, n))
    prior = sparse.kron(diff, sparse.diags([2.0, 2.0, 2.0, 1.0, 1.0, 1.0])).tocsr()
    spin = sparse.kron(diff, sparse.eye(3, 6)).tocsr()
    group = sparse.csr_matrix(
        (np.ones(len(label)), (label, np.arange(len(label)))),
        shape=(offset, len(label)),
    )
    cols = view[:, None] * 6 + np.arange(6)
    ix = np.repeat(cols, 3, axis=0).ravel()
    ptr = np.arange(len(ix) // 6 + 1) * 6
    count = group @ np.ones(len(label))
    for cutoff in [1.2, 0.8, 0.55, 0.45, 0.4, 0.4]:
        world = move(t[view], points[:, 1:])
        landmark = group @ world / count[:, None]
        for _ in range(2):
            d = np.linalg.norm(world - landmark[label], axis=1)
            w = scale / (1 + (d / cutoff) ** 2)
            support = group @ w
            landmark = (group @ (world * w[:, None])) / support[:, None]
        # Schur complement removes the three free metric coordinates of every landmark.
        jac = np.concatenate(
            (-skew(world - PIVOT) / 150, np.broadcast_to(np.eye(3), (len(view), 3, 3))),
            axis=2,
        )
        A = sparse.csr_matrix((jac.ravel(), ix, ptr), shape=(len(view) * 3, 6 * n))
        WA = A.multiply(np.repeat(w, 3)[:, None]).tocsr()
        B = sparse.kron(group, sparse.eye(3), format="csr") @ WA
        h = A.T @ WA - B.T @ B.multiply(np.repeat(1 / support, 3)[:, None])
        g = WA.T @ (world - landmark[label]).ravel()
        penalty = np.repeat(anchor, 6)
        offset = np.c_[
            Rotation.from_matrix(
                t[:, :3, :3] @ initial[:, :3, :3].transpose(0, 2, 1)
            ).as_rotvec()
            * 150,
            move(t, np.tile(PIVOT, (n, 1))) - move(initial, np.tile(PIVOT, (n, 1))),
        ].ravel()
        h += prior.T @ prior + sparse.diags(penalty)
        g += prior.T @ (prior @ offset) + penalty * offset
        r = t[:, :3, :3] @ pose
        e = (
            Rotation.from_matrix(r[1:] @ np.swapaxes(r[:-1] @ gyro, 1, 2)).as_rotvec()
            * 150
        )
        w = good * strength / (1 + (np.linalg.norm(e, axis=1) / 0.44) ** 2)
        h += spin.T @ spin.multiply(np.repeat(w, 3)[:, None])
        g += spin.T @ (e * w[:, None]).ravel()
        step = spsolve(h.tocsr()[6:, 6:] + sparse.eye(6 * (n - 1)) * 1.0e-7, -g[6:])
        inc = np.r_[np.zeros(6), step].reshape(-1, 6)
        delta = eye(n)
        delta[:, :3, :3] = Rotation.from_rotvec(inc[:, :3] / 150.0).as_matrix()
        delta[:, :3, 3] = inc[:, 3:] + PIVOT - delta[:, :3, :3] @ PIVOT
        t = delta @ t
    return t


def filtered(ir, check):
    import hashlib

    with np.load(ir) as f, np.load(check) as v:
        keys = f["ids"].astype(int)
        if not np.array_equal(keys, v["ids"]) or v["keep"].shape != (len(f["edges"]),):
            raise ValueError("verification mismatch")
        if (
            v["keep"].dtype != bool
            or hashlib.sha256(f["edges"].tobytes()).hexdigest() != v["digest"].item()
        ):
            raise ValueError("different verified links")
        e = f["edges"][v["keep"]]
        if not len(e):
            raise ValueError("no verified stereo links")
    i, j = e[:, :2].astype(int).T
    held = (i * 47 + j * 31) % 5 == 0
    return keys, e[~held], e[held]


def run(rgb, ir, check, trace, imu, out, studio=None):
    if out.with_suffix(".npz").exists() or out.with_suffix(".csv").exists():
        raise ValueError("fresh stem required")
    data = [split(rgb), filtered(ir, check)]
    ids, t = fit(*data, studio=studio)
    inertial = motion(imu, trace, ids, t)
    train = [remap(s[1], s[0], ids) for s in data]
    new = adjustment(t, train, inertial)
    scores = np.stack([score(ids, new, s) for s in data])
    print("held-out median/p90/p99 before and after", scores.round(4), flush=True)
    checks = np.stack([revisit(ids, new, s) for s in data])
    all_ir = score(ids, new, split(ir))
    delta = move(new, np.tile(PIVOT, (len(ids), 1))) - PIVOT
    if (
        not np.isfinite(new).all()
        or np.any(scores[:, 1, :2] >= scores[:, 0, :2])
        or np.linalg.norm(delta, axis=1).max() > 40
        or (np.linalg.norm(np.diff(delta, axis=0), axis=1) / np.diff(ids)).max() > 3
    ):
        raise ValueError("unverified trajectory")
    save(trace, out.with_suffix(".csv"), ids, new)
    with out.with_suffix(".npz").open("xb") as f:
        np.savez(
            f,
            ids=ids,
            t=new,
            scores=scores,
            checks=checks,
            bias=inertial[-1],
            all_ir=all_ir,
        )
    print("unfiltered IR", all_ir.round(4), "gate counts", checks, flush=True)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
