"""Score the E151 PCB crop without filling holes or independently rescaling meshes."""

import sys
from pathlib import Path

import cv2
import numpy as np
from cloud29 import display
from compare3611 import raster
from fit29 import apply
from view3611 import label

TIMES = (15, 30, 60, 120)
WHITE = (248, 242, 234)
MUTED = (197, 179, 156)
TEAL = (185, 224, 101)
VOID = (12, 8, 5)


def project(path, camera):
    """Read an ASCII XYZ triangle PLY from the DepthLab exporters."""
    with path.open() as f:
        h = [next(f).strip() for _ in range(10)]
        if h[0:2] != ["ply", "format ascii 1.0"] or h[9] != "end_header":
            raise ValueError("expected an ASCII DepthLab PLY")
        nv, nf = (int(h[i].split()[-1]) for i in (3, 7))
        v = np.loadtxt(f, max_rows=nv, ndmin=2)
        faces = np.loadtxt(f, dtype=np.int32, ndmin=2)
    if (
        v.shape != (nv, 3)
        or faces.shape != (nf, 4)
        or not np.isfinite(v).all()
        or not (faces[:, 0] == 3).all()
        or faces.min() < 0
        or faces.max() >= nv
    ):
        raise ValueError("invalid geometry")
    pts = apply(np.linalg.inv(camera), v)
    near = (np.abs(pts[:, :2]) < 38).all(1) & (pts[:, 2] > -7) & (pts[:, 2] < 2)
    f = faces[:, 1:]
    return raster(pts, f[near[f].all(1)], 0.1, 720)


def cells(g):
    a = g.reshape(144, 5, 144, 5).transpose(0, 2, 1, 3).reshape(144, 144, -1)
    return np.ma.median(np.ma.masked_invalid(a), axis=2).filled(np.nan)


def compare(grids):
    med = [cells(g) for g in grids]
    common = np.isfinite(med).all(0)
    if not common.any():
        raise ValueError("no common support")
    scores = [
        (
            np.isfinite(g).mean(),
            *np.percentile(abs(z[common] - med[0][common]), [50, 90]),
        )
        for g, z in zip(grids, med)
    ]
    return common.sum(), np.array(scores)


def light(g, size):
    # Depth increases away from the viewer. Estimate display normals only.
    valid = np.isfinite(g).astype("f")

    def blur(z, s):
        return cv2.GaussianBlur(z, (0, 0), s)

    def surface(s):
        return blur(np.nan_to_num(g), s) / np.maximum(0.00001, blur(valid, s))

    z = surface(1.75)
    y, x = np.gradient(z, 0.1)
    norm = np.sqrt(1 + x * x + y * y)
    diffuse = (0.58 - 0.55 * x - 0.60 * y) / norm
    specular = np.clip((0.89 - 0.31 * x - 0.33 * y) / norm, 0, 1) ** 20
    intensity = np.clip(
        0.29
        + 0.52 * diffuse
        + 0.12 * specular
        + 0.14 * np.clip(surface(8) - z, -1, 1)
        - 0.03 * z,
        0.14,
        1,
    )
    rgb = (
        np.stack((intensity * 232 + 15, intensity * 205 + 6, intensity * 153), -1)
        .clip(0, 255)
        .astype("u1")
    )
    rgb[valid == 0] = VOID
    return cv2.resize(rgb[::-1, ::-1], (size, size), interpolation=cv2.INTER_AREA)


def sheet(columns, rows, grids, side, title):
    gap = 24
    width = 80 + len(columns) * (side + gap) - gap
    height = 152 + len(rows) * (side + 72) + 62
    page = np.full((height, width, 3), (38, 27, 18), "u1")
    label(page, 40, 45, "DEPTHLAB     /     PCB     /     IR STEREO", 0.56, TEAL, 1)
    label(page, 38, 93, title, 1.14, WHITE, 2)
    for i, name in enumerate(columns):
        left = 40 + i * (side + gap)
        label(page, left, 136, name, 0.72, WHITE, 2)
        for j, method in enumerate(rows):
            top = 152 + j * (side + 72)
            g = grids[len(columns) * j + i]
            page[top : top + side, left : left + side] = light(g, side)
            label(
                page,
                left,
                top + side + 37,
                f"{np.isfinite(g).mean():.1%}",
                0.78,
                TEAL,
                2,
            )
            label(page, left + 99, top + side + 36, method, 0.58, WHITE, 1)
    cv2.line(page, (40, height - 61), (width - 40, height - 61), (83, 68, 49))
    label(
        page,
        40,
        height - 25,
        "Same 72 x 72 mm window and lighting. Percentages show projected surface coverage. Black indicates gaps.",
        0.60,
        MUTED,
        1,
    )
    return page


def write(out, im):
    with out.open("xb") as dest:
        dest.write(cv2.imencode(".png", im)[1].tobytes())


def main(directory, hub, out, patches=None):
    patches = patches or directory
    camera = np.load(directory / "cam.npy")
    ref = project(hub, display)
    studio = [
        project(directory / ("full.ply" if t == 120 else f"full.{t}s.ply"), camera)
        for t in TIMES
    ]
    local = [project(patches / f"mode-{t}.ply", np.eye(4)) for t in TIMES]
    strict = [project(patches / f"board-{t}.ply", np.eye(4)) for t in TIMES]
    for group in ([ref, studio[-1], local[-1]], [ref, *studio, *local, *strict]):
        n, scores = compare(group)
        print(
            f"{n} common cells. Reference, then Studio, local, strict where present. Coverage / p50 / p90 (mm)"
        )
        print(scores.round(5))
    out.mkdir(exist_ok=False)
    write(
        out / "pcb-comparison.png",
        sheet(
            [
                "Studio   /   120 s",
                "Local fusion   /   120 s",
                "EXStar   /   earlier scan",
            ],
            ["coverage"],
            [studio[-1], local[-1], ref],
            480,
            "Surface detail on the same board",
        ),
    )
    write(
        out / "pcb-progress.png",
        sheet(
            [f"{t} seconds" for t in TIMES],
            ["Studio", "Local fusion"],
            studio + local,
            360,
            "How the surface changes with scan time",
        ),
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main(*map(Path, sys.argv[1:]))
