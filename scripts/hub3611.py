"""Local checks of completed D36.11 exports. No device or GUI commands."""

import sys
from pathlib import Path

import numpy as np


def load(path):
    with path.open("rb") as f:
        if (
            f.readline().strip() != b"ply"
            or f.readline().strip() != b"format ascii 1.0"
        ):
            raise ValueError("expected ASCII PLY")
        n = m = 0
        for line in f:
            if line.startswith(b"element vertex "):
                n = int(line.split()[2])
            if line.startswith(b"element face "):
                m = int(line.split()[2])
            if line.strip() == b"end_header":
                break
        if min(n, m) <= 0:
            raise ValueError("empty mesh")
        v = np.loadtxt(f, dtype="f", max_rows=n, usecols=(0, 1, 2))
        tri = np.loadtxt(f, dtype=np.int32, ndmin=2)
    if (
        v.shape != (n, 3)
        or not np.isfinite(v).all()
        or tri.shape != (m, 4)
        or np.any(tri[:, 0] != 3)
    ):
        raise ValueError("nonfinite or incomplete mesh")
    faces = tri[:, 1:]
    if faces.min() < 0 or faces.max() >= n:
        raise ValueError("invalid indices")
    print(path.name, len(v), "vertices", len(faces), "triangles")
    return v, faces


def vendor(v):
    # Approximate position and frame from the observed backing plane and its
    # opening in this specific scan. No ICP against DepthLab or scale fit.
    c = np.array([58.0374, -72.41764, 317.56975])
    nz = np.array([0.29608658, 0.30479664, 0.90522468])
    nz /= np.linalg.norm(nz)
    y = np.cross([0, 1, 0], nz)
    y /= np.linalg.norm(y)
    x = np.cross(y, nz)
    mat = np.column_stack([x, y, nz])
    p = (v - c) @ mat - [0.66, -0.22, 0]
    a = np.deg2rad(-1.12)
    p[:, :2] = p[:, :2] @ np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    return p


def crop(v, f):
    m = np.all(abs(v) < [26, 26, 5], axis=1)
    remap = np.cumsum(m) - 1
    return v[m], remap[f[np.all(m[f], axis=1)]]


def extract(folder, out):
    dest = Path(out)
    dest.mkdir(exist_ok=False)
    asc = Path(folder) / "D3611_adapter_scan_Project_1.asc"
    raw = np.loadtxt(asc, dtype="f", usecols=(0, 1, 2))
    if not np.isfinite(raw).all() or raw.shape != (3944045, 3):
        raise ValueError("wrong ASC")
    points = vendor(raw)
    pts = points[(abs(points) < [26, 26, 5]).all(1)]
    v, f = load(Path(folder) / "D3611_adapter_mesh.ply")
    if (len(v), len(f)) != (2604109, 5167686):
        raise ValueError("wrong reference mesh")
    v, f = crop(vendor(v), f)
    print("ROI", len(pts), len(v), len(f))
    if min(len(v), len(pts), len(f)) < 1000:
        raise ValueError("incorrect crop")
    with (dest / "vendor.npz").open("xb") as h:
        np.savez_compressed(h, raw=pts, v=v, f=f)


if __name__ == "__main__":
    extract(*sys.argv[1:])
