"""Offline narrow-band projective volume. Unknown samples never close holes."""

import sys
import time
from pathlib import Path

import cv2
import numpy as np
from cloud29 import display
from scipy.ndimage import minimum_filter
from skimage.measure import marching_cubes


def patch(c, p):
    # Camera-local perspective patch, nearest sample per detector pixel.
    a, b, z = (c @ p[:, :3].T + p[:, 3]).T
    i, j = np.rint(1320 * np.stack([a, b]) / z + [[768], [632]]).astype(int)
    valid = (i >= 0) & (i < 1536) & (j >= 0) & (j < 1264) & (z > 0)
    d = np.full((1264, 1536), np.inf, "f")
    np.minimum.at(d, (j[valid], i[valid]), z[valid])
    return d


def integrate(state, coords, points, p, mu=0.55):
    d = patch(points, p)
    a, b, z = p[:, :3] @ coords + p[:, 3, None]
    i, j = np.rint(1320 * np.stack([a, b]) / z + [[768], [632]]).astype(int)
    valid = (i >= 0) & (i < 1536) & (j >= 0) & (j < 1264) & (z > 0)
    diff = d[j.clip(0, 1263), i.clip(0, 1535)] - z
    ok = valid & (abs(diff) < mu)
    # One vote per image. Capping distant samples limits sensitivity to outliers.
    state[0, ok] += np.clip(diff[ok], -0.32, 0.32)
    state[1, ok] += 1
    state[2, ok] += diff[ok] ** 2
    state[3, ok] += float(abs(p[2, 2]) < 0.91)


def extract(field, good, origin, pitch):
    # For every face require all eight corners of its containing cube to be known.
    cells = minimum_filter(good.astype("u1"), size=2, mode="constant")
    v, f, _, _ = marching_cubes(
        field, 0, mask=cells.astype(bool), allow_degenerate=False
    )
    kept = good[tuple(np.rint(v).astype(int).T)].all() if len(v) else False
    if not kept:
        raise ValueError("unsupported crossing")
    return v[:, ::-1] * pitch + origin, f[:, ::-1]


def export(out, v, f, label="D30 multi-view volume mm"):
    with out.open("x") as file:
        print(
            f"ply\nformat ascii 1.0\ncomment {label}\nelement vertex", len(v), file=file
        )
        print(
            "property float x\nproperty float y\nproperty float z\nelement face",
            len(f),
            file=file,
        )
        print("property list uchar int vertex_indices\nend_header", file=file)
        np.savetxt(file, v, fmt="%.5f")
        np.savetxt(file, f, fmt="3 %d %d %d")


def main(prefix, pitch, *, surface=None, confidence=None):
    start = time.perf_counter()
    side = np.load("local/side30.npz")
    z = np.load("local/mix30fine.npz")["z"] if surface is None else surface
    step = round(pitch / 0.1)
    if step not in (1, 2) or abs(step * 0.1 - pitch) > 1e-6:
        raise ValueError("pitch must be .1 or .2")
    z = z[::step, ::step]
    # Allocate computation only near the observed sheet or a measured edge.
    kernel = np.ones((2 * round(0.5 / pitch) + 1,) * 2, "u1")
    low = cv2.erode(np.nan_to_num(z, nan=10), kernel)
    high = cv2.dilate(np.nan_to_num(z, nan=-10), kernel)
    depths = np.arange(-7, 2, pitch, dtype="f")
    iz, j, i = np.where(
        (depths[:, None, None] >= low - 0.55) & (depths[:, None, None] <= high + 0.55)
    )
    origin = np.array([-36, -36, -7], "f")
    coords = np.stack([i, j, iz]).astype("f") * pitch + origin[:, None]
    state = np.zeros((4, len(i)), "f")
    print("active nodes", len(i), "of", z.size * len(depths), flush=True)
    for k, (idx, p) in enumerate(zip(side["ids"], side["P"])):
        integrate(state, coords, side[str(idx)], p.astype("f"))
        if k in (9, 19, 38):
            print("views, supported nodes", k + 1, (state[1] >= 3).sum(), flush=True)
    s, count, sq, oblique = state
    delta = z[j, i] - coords[2]
    front = np.isfinite(delta) & (abs(delta) < 0.48)
    strength = 12.0 if confidence is None else confidence[::step, ::step][j, i]
    prior = np.where(front, strength, 0.0).astype("f")
    mean = s / np.maximum(1, count)
    stable = (count >= 3) & ((sq / np.maximum(1, count) - mean**2) < 0.07)
    f = (np.where(stable, s, 0) + prior * np.nan_to_num(delta)) / np.maximum(
        1, np.where(stable, count, 0) + prior
    )
    valid = front | (stable & (oblique >= 2))
    shape = (len(depths), *z.shape)
    field = np.zeros(shape, "f")
    mask = np.zeros(shape, bool)
    field[iz, j, i] = f
    mask[iz, j, i] = valid
    v, faces = extract(field, mask, origin, pitch)
    a, b, c = v[faces].transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    area = np.linalg.norm(n, axis=1) * 0.5
    steep = abs(n[:, 2]) < area
    print(
        "faces, steep count and area mm2",
        len(faces),
        steep.sum(),
        area[steep].sum(),
        "seconds",
        time.perf_counter() - start,
    )
    export(Path(prefix + ".ply"), v @ display[:3, :3].T + display[:3, 3], faces)
    with open(prefix + ".npz", "xb") as file:
        np.savez_compressed(file, v=v, faces=faces, steep=steep)


if __name__ == "__main__":
    main(sys.argv[1], float(sys.argv[2]))
