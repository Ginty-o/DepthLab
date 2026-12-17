"""Check D36 replay provenance, export the moving surface and audit the meshes."""

import sys
from pathlib import Path

import numpy as np
from audit35 import audit_mesh
from phase25 import mesh


def check_cache(folder):
    rows = []
    for name in sorted(Path(folder).glob("*.npz")):
        with np.load(name) as d:
            counts = d["counts"]
            n = counts[2]
            if (
                d["X"].shape != (n, 10)
                or d["xyz"].shape != (n, 3)
                or d["w"].shape != (n,)
            ):
                raise ValueError("cache lengths")
            if not all(np.isfinite(d[key]).all() for key in ["X", "w", "P", "xyz"]):
                raise ValueError("nonfinite cache")
            rows.append(counts)
    print("stereo pairs and summed counts", len(rows), np.sum(rows, axis=0))


def export(src, output):
    with np.load(src) as d:
        a, b, h = d["a"], d["b"], d["full"]
        if not np.array_equal(
            np.where(abs(a - b) < 0.23, 0.5 * (a + b), np.nan), h, equal_nan=True
        ):
            raise ValueError("unconfirmed moving surface")
        shape = d["x"].shape
        if a.shape != shape or shape != (720, 720) or sum(d["counts"]) != 119:
            raise ValueError("wrong moving frame set")
        for tag in ["filtered", "guarded"]:
            err = abs(d["a" + tag] - d["b" + tag])
            print(
                tag,
                "all sites, no pair, <=.05, >.15",
                err.size,
                np.isnan(err).sum(),
                (err <= 0.05).sum(),
                (err > 0.15).sum(),
            )
        mesh(
            {"x": d["x"], "y": d["y"], "z": -h},
            np.isfinite(h),
            Path(output),
            max_step=0.38,
            label="D36 block agreement mm",
        )
    audit_mesh(output)


def compare(base, strict, repeat):
    with np.load(base) as prior:
        z = prior["z"]
    added = []
    for f in [strict, repeat]:
        with np.load(f) as data:
            diff = data["z"] - z
            if not np.array_equal(
                data["add"], np.isfinite(data["z"]) & ~np.isfinite(z)
            ):
                raise ValueError("added mask")
            if (
                not np.isfinite(data["z"][np.isfinite(z)]).all()
                or np.nanmax(abs(diff)) > 0.0316
                or np.any((abs(diff) > 0) & ~data["change"])
            ):
                raise ValueError("changed support or excessive displacement")
            if (
                f == strict
                and not (
                    abs(data["multi"] - data["plain"])[data["add"] | data["change"]]
                    < 0.09
                ).all()
            ):
                raise ValueError("missing cross-session agreement")
            added.append(data["add"])
            print(f, "changed/additions", data["change"].sum(), data["add"].sum())
    if (added[0] & ~added[1]).any():
        raise ValueError("strict addition without repeat")


if __name__ == "__main__":
    folder, src, output, prior, strict, repeat, *files = sys.argv[1:]
    check_cache(folder)
    compare(prior, strict, repeat)
    for name in files:
        audit_mesh(name)
    export(src, output)
