"""Evidence-gated volume-to-mesh fusion in the frozen comparison frame."""

import sys
from pathlib import Path

import cv2
import numpy as np
from cloud29 import display
from combined34 import project
from phase25 import mesh
from volume36 import PITCH


def evidence(source):
    z, q = source["modes"][0]
    _, strength = source["modes"][1]
    blocks = source["blocks"]
    votes = (abs(blocks[:, 0, 0] - z) < 0.18) & (blocks[:, 0, 1] > 0.18)
    # Count campaigns, not frames. Alternating blocks in the same sweep
    # count as one campaign even when both agree.
    distinct = votes[:2].sum(0) + votes[2:].any(0)
    repeat = (distinct >= 2) | (votes[2] & votes[3] & (q > 0.68))
    dominant = (q > strength * 1.5) & (q > 0.35)
    return np.where(repeat & dominant, z, np.nan), distinct


def layer(source, x, y):
    measured, distinct = evidence(source)
    v, u = np.indices(measured.shape, dtype="f") * PITCH - 36
    return project(u, v, -measured, display, (x, y)), project(
        u, v, -np.where(distinct >= 2, measured, np.nan), display, (x, y)
    )


def integrate(z, first, check, multi, strict=False):
    # A second estimate with neural weights shares all raw observations. It
    # can veto a sensitive change but is never counted as an independent vote.
    agree = abs(first - check) < 0.09
    delta = abs(first - z)
    add = ~np.isfinite(z) & agree
    change = (delta < 0.105) & agree & np.isfinite(multi)
    if strict:
        # Two distinct rays may land in the same displayed cell. Match depths.
        backed = abs(first - multi) < 0.09
        change &= backed
        add &= backed
    # Bound additions to spatially coherent measured patches.
    padded = np.pad(first, 1, constant_values=np.nan)
    support = np.zeros_like(z)
    for i, j in np.ndindex(3, 3):
        support += abs(first - padded[i : i + len(z), j : j + z.shape[1]]) < 0.25
    add &= support >= 5
    result = np.where(change, 0.7 * z + 0.3 * first, z)
    return np.where(add, first, result), add, change


def run(prior, plain, weighted, out, policy="repeat"):
    if policy not in ("repeat", "campaign"):
        raise ValueError("unknown support policy")
    with np.load(prior) as base:
        x, y, z = [base[k] for k in "xyz"]
    with np.load(plain) as a, np.load(weighted) as b:
        p, multi = layer(a, x, y)
        q, _ = layer(b, x, y)
    updated, add, change = integrate(z, p, q, multi, policy == "campaign")
    print(
        "supported first, reweighted, added, cross-session additions, updated",
        np.isfinite(p).sum(),
        np.isfinite(q).sum(),
        add.sum(),
        (add & np.isfinite(multi)).sum(),
        change.sum(),
    )
    print("change p50/95/max", np.nanpercentile(abs(z - updated), [50, 95, 100]))
    with open(out + ".npz", "xb") as f:
        np.savez(
            f,
            x=x,
            y=y,
            z=updated,
            add=add,
            change=change,
            plain=p,
            check=q,
            multi=multi,
        )
    mesh(
        {"x": x, "y": y, "z": updated},
        np.isfinite(updated),
        Path(out + ".ply"),
        max_step=0.38,
        label="D36 supported measurements mm",
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
