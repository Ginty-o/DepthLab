"""Replay alternate stereo supports under identical per-frame registration."""

import sys
from pathlib import Path

import numpy as np
from audit35 import audit_mesh
from compare3611 import WINDOW, extent, heights, raster
from hub3611 import load
from phase25 import mesh
from step3611 import align, axes, grid, robust_stack


def fixed_chart(src, ref):
    # Both solvers operated on the same rectified pair. Use only the baseline
    # pose, rotation and offset, keeping all relative changes including height.
    if (
        src["idx"] != ref["idx"]
        or src["raw"] != ref["raw"]
        or not np.array_equal(src["first"], ref["first"])
        or not np.array_equal(src["second"], ref["second"])
    ):
        raise ValueError("capture or stereo region mismatch")
    a, b = src["P"], ref["P"]
    xyz = (src["points"] @ a[:, :3].T + a[:, 3] - b[:, 3]) @ b[:, :3]
    return align({"points": xyz, "fixed": ref["fixed"]})


def join(wide, other, a, b, tolerance=0.05):
    # Freeze the baseline. Add a missing cell only with repeat observation
    # in different blocks. Reject additions in conflict with either wide split.
    add = ~np.isfinite(wide) & np.isfinite(other) & (abs(a[1] - b[1]) < tolerance)
    add &= (abs(a[1] - other) < tolerance) & (abs(b[1] - other) < tolerance)
    for k in [a[0], b[0]]:
        add &= ~np.isfinite(k) | (abs(k - other) < tolerance)
    return np.where(add, other, wide), add


def export(out, name, z):
    x, y = axes(z, 0.2)
    path = out / (name + ".ply")
    mesh(
        {"x": x, "y": y, "z": z},
        np.isfinite(z),
        path,
        max_step=0.38,
        label="D36.11 locked poses in mm",
    )
    audit_mesh(path)
    h, s = heights(raster(*load(path)))
    print(name, "step", s)
    extent(h, s)


def replay(wide, small, split, out):
    dest = Path(out)
    dest.mkdir(exist_ok=False)
    sets = []
    phases = []
    exposure = []
    for p in sorted(Path(wide).glob("*.npz")):
        with np.load(p) as ref:
            try:
                pts = align(ref)
            except ValueError:
                continue
            row = [grid(pts)]
            for root in (small, split):
                with np.load(Path(root) / p.name) as src:
                    row.append(grid(fixed_chart(src, ref)))
            sets.append(row)
            phases.append(int(ref["idx"]) // 16 % 2)
            exposure.append(int(ref["raw"]))
    sets = np.array(sets)
    phases = np.array(phases)
    exposure = np.array(exposure)
    print("same views", len(sets), np.unique(exposure, return_counts=True))
    blocks = []
    for take in (phases == 0, phases == 1, phases >= 0):
        zs = [robust_stack(v)[0] for v in sets[take].transpose(1, 0, 2, 3)]
        blocks.append(zs)
    a, b, zs = blocks
    x, y = axes(zs[0], 0.2)
    core = (abs(x) < WINDOW[0] - 3) & (abs(y) < WINDOW[1] - 3)
    for i, name in enumerate(["wide", "adaptive", "split"]):
        delta = abs(a[i] - b[i])[core]
        print(
            name,
            "center paired, <=.05 fraction, p50/90",
            np.isfinite(delta).mean(),
            (delta <= 0.05).mean(),
            np.nanpercentile(delta, [50, 90]),
        )
        export(dest, name, zs[i])
    both, add = join(zs[0], zs[2], (a[0], a[2]), (b[0], b[2]))
    print("additional cells in grid", add.sum())
    np.testing.assert_equal(both[~add], zs[0][~add])
    export(dest, "extended", both)
    old = load(dest / "wide.ply")[0]
    updated = load(dest / "extended.ply")[0]
    if set(map(tuple, old)) - set(map(tuple, updated)):
        raise ValueError("an existing measured vertex moved or disappeared")
    for e in [650, 2000, 4000]:
        export(dest, "request" + str(e), robust_stack(sets[exposure == e, 0])[0])
    with (dest / "fixed.npz").open("xb") as f:
        np.savez_compressed(f, a=a, b=b, zs=zs, both=both, add=add)


if __name__ == "__main__":
    replay(*sys.argv[1:])
