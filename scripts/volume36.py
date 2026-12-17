"""Confidence splats in 3D. Keep front, rear and steep surfaces separate."""

import sys
from pathlib import Path

import cv2
import numpy as np
from cloud29 import display
from normals36 import local
from scipy.ndimage import gaussian_filter, maximum_filter
from volume30 import export, extract

ORIGIN = np.array([-36, -36, -7.2], "f")
PITCH = 0.15
SHAPE = (64, 480, 480)


def splat(xyz, w, shape=SHAPE):
    # Cap influence in each cell within one view, even for extreme foreshortening.
    loc = (xyz - ORIGIN) / PITCH
    i, j, k = np.rint(loc).astype("i").T
    valid = (
        (i >= 0)
        & (j >= 0)
        & (k >= 0)
        & (i < shape[2])
        & (j < shape[1])
        & (k < shape[0])
        & (w > 0.035)
    )
    u = (k[valid] * shape[1] + j[valid]) * shape[2] + i[valid]
    order = np.lexsort((-w[valid], u))
    take = order[np.r_[True, u[order[1:]] != u[order[:-1]]]] if len(u) else order
    return u[take], w[valid][take]


def accumulate(folder, poses, model=None):
    with np.load(poses) as c:
        names, T = c["files"], c["T"]
    if list(names) != sorted(p.name for p in Path(folder).glob("*.npz")):
        raise ValueError("cloud cache mismatch")
    density = np.zeros((4, *SHAPE), "f")
    rays = np.zeros((3, *SHAPE), "f")
    num = np.zeros(SHAPE, "u2")
    old = np.zeros((2, *SHAPE), "f")
    for name, t in zip(names, T, strict=True):
        with np.load(Path(folder) / name) as c:
            w = c["w"]
            if model is not None:
                from neural36 import predict

                prob, _delta = predict(model, c["X"])
                w = w * (0.25 + 0.75 * prob)
            raw = local(c)
            xyz = raw @ t[:3, :3].T + t[:3, 3]
            p = c["P"]
        i, s = splat(xyz, w)
        g = int(name[0])
        group = 0 if g < 3 else 1 if g < 6 else 2 + g % 2
        density[group].flat[i] += s
        num.flat[i] += 1
        direction = t[:3, :3] @ (-p[2, :3])
        for f, a in zip(rays, direction, strict=True):
            f.flat[i] += a * s
        if g >= 6:
            index, v = splat(raw, w)
            old[g % 2].flat[index] += v
    return density, rays, num, old


def modes(volume):
    # Evaluate both height maxima, leave a 0.75 mm gap between modes.
    f = gaussian_filter(volume, (1.10, 1.05, 1.05), mode="constant")
    loc = np.zeros_like(f)
    loc[1:-1] = np.where((f[1:-1] > f[:-2]) & (f[1:-1] >= f[2:]), f[1:-1], 0)
    y, x = np.indices(f.shape[1:])
    out = []
    for _ in range(2):
        k = loc.argmax(0).clip(1, len(f) - 2)
        a, b, c = [f[k + d, y, x] for d in (-1, 0, 1)]
        peak = loc[k, y, x]
        dz = np.clip(0.5 * (c - a) / np.maximum(1e-6, 2 * b - a - c), -0.5, 0.5)
        z = (k + dz) * PITCH + ORIGIN[2]
        out.append((np.where(peak > 0.16, z, np.nan), peak))
        for d in range(-4, 5):
            loc[(k + d).clip(0, len(f) - 1), y, x] = 0
    return np.array(out, "f")


def sheet_pair(a, b):
    def valid(t):
        return np.where((t[0, 1] > 0.32) & (t[0, 1] > t[1, 1] * 1.4), t[0, 0], np.nan)

    err = abs(valid(a) - valid(b))
    return (
        np.isfinite(err).mean(),
        (err <= 0.05).mean(),
        np.nanpercentile(err, [50, 95]),
    )


def field(data, rays, num, sigma=1.45):
    # A local density ridge is at the zero of directional derivative along
    # the eigenvector of strongest negative curvature. Use log-density so
    # normal direction is stable away from the band centre.
    rho = gaussian_filter(data, sigma, mode="constant")
    direction = np.array([gaussian_filter(a, sigma, mode="constant") for a in rays])
    kernel = maximum_filter(num, size=3, mode="constant")
    ok = (rho > 0.21) & (kernel >= 3)
    for d in [ok, ok.transpose(1, 0, 2), ok.transpose(2, 0, 1)]:
        d[:1] = d[-1:] = False
    l = np.log(np.maximum(1e-6, rho))
    field = np.zeros(data.shape, "f")
    kept = np.zeros_like(ok)
    coords = np.argwhere(ok)
    for i in range(0, len(coords), 80000):
        points = coords[i : i + 80000]
        index = tuple(points.T)
        basis = np.eye(3, dtype="i")[::-1]
        gradient = np.zeros((len(points), 3), "f")
        H = np.zeros((len(points), 3, 3), "f")

        def read(d, p=points):
            return l[tuple((p + d).T)]

        for j, u in enumerate(basis):
            gradient[:, j] = (read(u) - read(-u)) * 0.5
            H[:, j, j] = read(u) + read(-u) - 2 * l[index]
            for k, v in enumerate(basis[:j]):
                H[:, j, k] = H[:, k, j] = 0.25 * (
                    read(u + v) - read(u - v) - read(v - u) + read(-u - v)
                )
        eig, mat = np.linalg.eigh(H)
        n = mat[:, :, 0]
        look = direction[(slice(None), *index)].T
        facing = (look * n).sum(1) / rho[index]
        delta = (gradient * n).sum(1) * np.sign(facing)
        good = (
            (eig[:, 0] < -0.092)
            & (eig[:, 1] - eig[:, 0] > 0.041)
            & (abs(facing) > 0.12)
            & (abs(delta) < 0.65)
        )
        field[index] = delta
        kept[index] = good
    return field, kept


def clean(v, t, transform):
    # Reject collapsed slivers in the serialized PLY coordinate system too.
    xyz = v @ transform[:3, :3].T + transform[:3, 3]
    for points in (v, np.rint(xyz.astype(float) * 1e5)):
        a, b, c = points[t].transpose(1, 0, 2)
        keep = np.linalg.norm(np.cross(b - a, c - a), axis=1) > 0
        t = t[keep]
    ids, inv = np.unique(t.ravel(), return_inverse=True)
    return v[ids], inv.reshape(-1, 3)


def run(folder, poses, out, weights=None):
    net = dict(np.load(weights)) if weights else None
    d, rays, num, before = accumulate(folder, poses, net)
    print("occupied, multi-view", np.sum(num > 0), np.sum(num >= 3), flush=True)
    for k, corpus in enumerate([before, d[2:]]):
        a, b = [modes(x) for x in corpus]
        print("split", k, sheet_pair(a, b), flush=True)
    blocks = np.stack([modes(g) for g in d])
    modes_all = modes(d.sum(0))
    pair = np.isfinite(modes_all[1, 0]) & (modes_all[1, 1] > 0.40)
    print("second layer sites", pair.sum(), flush=True)
    with open(out + ".npz", "xb") as f:
        np.savez(f, modes=modes_all, blocks=blocks)
    sf, ok = field(d.sum(0), rays, num)
    v, t = extract(sf, ok, ORIGIN, PITCH)
    v, t = clean(v, t, display)
    a, b, c = v[t].transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    area = np.linalg.norm(n, axis=1) * 0.5
    steep = abs(n[:, 2]) < area
    print(
        "supported nodes, faces, area, steep area",
        ok.sum(),
        len(t),
        area.sum(),
        area[steep].sum(),
    )
    with open(out + "surf.npz", "xb") as f:
        np.savez(f, v=v, faces=t, steep=steep)
    export(
        Path(out + ".ply"),
        v @ display[:3, :3].T + display[:3, 3],
        t,
        "D36 density ridges mm",
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
