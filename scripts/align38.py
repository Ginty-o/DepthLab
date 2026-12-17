"""Tangent-frame registration from an arbitrary measured surface selection."""

import sys
import warnings
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from cloud29 import stereo
from fit29 import apply, fit, metric, pyramid, raster
from graph38 import eye, sample
from rig31 import fast, rect
from sweep25 import load


def corrections(ids, graph):
    u = np.eye(4)
    u[:3, :3] = rect(fast())[0]
    with np.load(graph) as f:
        return u.T @ sample(f["ids"], f["t"], ids.astype(int)) @ u


def build_ref(views):
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", "All-NaN slice encountered")
        surface = np.stack([raster(c) for c in views])
        z = np.nanmedian(surface, axis=0)
    return np.where(np.isfinite(surface).sum(0) >= min(5, len(views)), z, np.nan)


def register(cloud, target, ref):
    if len(cloud) < 8000:
        return None
    # Disjoint subsamples for fitting and checking. Reject a step that increases error.
    c = cloud[::10]
    before = metric(ref, cloud[3::10])
    d = fit(target, c)
    after = metric(ref, apply(d, cloud[3::10]))
    if (
        np.linalg.norm(d[:3, 3]) > 2.5
        or np.trace(d[:3, :3]) < 2.995
        or after[1] > 0.34
        or after[2] > 1.45
        or after[0] < 0.42
    ):
        return None
    if after[1] > 0.01 + before[1] and after[2] > 0.06 + before[2]:
        return np.eye(4)
    return d


def run(source, graph, base, out):
    b, frames = load(source)
    out.mkdir(exist_ok=False)
    center = np.load(base)
    if (
        center.shape != (4, 4)
        or not np.isfinite(center).all()
        or not np.allclose(center[3], [0, 0, 0, 1])
        or np.linalg.det(center[:3, :3]) <= 0
        or not np.allclose(center[:3, :3].T @ center[:3, :3], np.eye(3), atol=1.0e-5)
    ):
        raise ValueError("expected rigid patch frame")
    maps = np.linalg.inv(corrections(frames["id"], graph)) @ center

    def cloud(k):
        return stereo(frames[k], b, maps[k])[0]

    with ThreadPoolExecutor(5) as pool:
        raw = list(pool.map(cloud, range(len(frames))))
        initial = [v for v in raw if len(v) > 40000]
        if len(initial) < 10:
            raise ValueError("insufficient views")
        ref = build_ref(initial[:: max(1, len(initial) // 70)])
        valid = np.ones(len(raw), bool)
        ds = eye(len(raw))
        for step in range(2):
            target = list(pyramid(ref))

            def align(k, target=target, ref=ref):
                return register(apply(ds[k], raw[k]), target, ref)

            updates = list(pool.map(align, range(len(raw))))
            valid = np.array([z is not None for z in updates])
            for k in np.where(valid)[0]:
                ds[k] = updates[k] @ ds[k]
            chosen = np.where(valid)[0]
            if len(chosen) < 8:
                raise ValueError("insufficient agreement")
            print(
                "step",
                step,
                len(chosen),
                "of",
                len(frames),
                "translation p50/90",
                np.percentile(np.linalg.norm(ds[chosen, :3, 3], axis=1), [50, 90]),
                flush=True,
            )
            ref = build_ref(
                [apply(ds[k], raw[k]) for k in chosen[:: max(1, len(chosen) // 80)]]
            )
        maps = maps @ np.linalg.inv(ds)

        def finish(k):
            v, _ = stereo(frames[k], b, maps[k])
            if len(v) < 8000:
                return False
            m = metric(ref, v[::7])
            if m[0] < 0.45 or m[1] > 0.28 or m[2] > 1.25:
                return False
            np.save(out / f"v{k}.npy", v)
            return True

        valid[chosen] = list(pool.map(finish, chosen))
    print("final", valid.sum(), flush=True)
    np.savez(
        out / "patch.npz",
        ids=frames["id"],
        P=frames["P"] @ maps,
        valid=valid,
        ref=ref,
        d=ds,
        base=center,
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*map(Path, sys.argv[1:]))
