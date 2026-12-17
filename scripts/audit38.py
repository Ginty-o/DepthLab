"""Reproduce the E152 comparison using existing meshes only. Never called by the solver."""

import runpy
import sys
from pathlib import Path

import cv2
import numpy as np
from cloud29 import display
from compare151 import MUTED, TEAL, WHITE, cells, compare, project, sheet, write
from detail28 import compare as relief
from fit29 import apply, fit, pyramid, raster, target
from support151 import side, windows
from view3611 import label


def summary(xyz, frame):
    local = apply(np.linalg.inv(frame), xyz)
    roi = local[
        (abs(local[:, :2]) < 36).all(1) & (local[:, 2] > -7) & (local[:, 2] < 2)
    ]
    count = len(np.unique(np.floor(roi[:, :2] + 36), axis=0))
    return [len(xyz), *(int(mask.sum()) for mask in windows(xyz)), len(roi), count]


def picture(clouds, bases):
    page = np.full((588, 1570, 3), (38, 27, 18), "u1")
    label(page, 32, 42, "DEPTHLAB     /     120 S     /     POINT PREVIEW", 0.58, TEAL)
    label(page, 32, 92, "Same take, two changes to point placement", 1.14, WHITE, 2)
    for i, (xyz, base, name) in enumerate(
        zip(
            clouds,
            bases,
            ["Earlier preview", "Support filter", "Filter + corrected poses"],
            strict=True,
        )
    ):
        left = 32 + i * 510
        label(page, left, 140, name, 0.76, WHITE, 2)
        scene = np.full((306, 486, 3), (16, 12, 7), "u1")
        x, y = (np.floor(axis * 0.65).astype(int) for axis in side(xyz))
        ok = (x >= 0) & (y >= 0) & (x < 486) & (y < 306)
        far = np.clip((xyz[ok, 2] - 150) / 340, 0, 1)
        scene[y[ok], x[ok]] = np.c_[100 + 155 * far, 209 - 75 * far, 233 - 151 * far]
        page[160:466, left : left + 486] = scene
        total, top, bottom, points, n = summary(xyz, base)
        print(
            name,
            "total, upper, lower, PCB slab, occupied 1 mm cells",
            total,
            top,
            bottom,
            points,
            n,
        )
        label(page, left, 504, f"{points:,} PCB-region points", 0.66, TEAL, 2)
        label(page, left, 539, f"{n:,} of 5,184 cells at 1 mm", 0.58, MUTED)
    label(
        page,
        32,
        575,
        "Side elevation. Counts use the board window in 3D. Some background surfaces are real.",
        0.53,
        MUTED,
    )
    return page


def vertices(path):
    with path.open() as f:
        h = [next(f) for _ in range(10)]
        if h[9].strip() != "end_header":
            raise ValueError("expected DepthLab PLY")
        return np.loadtxt(f, max_rows=int(h[3].split()[-1]))


def score(old, base, scene, original, corrected, hub, step, dst, local, *others):
    # E151 crop and E133 reference coordinates are for evaluation only.
    dst.mkdir(exist_ok=False)
    camera = np.load(old / "cam.npy")
    patch = np.load(base)
    before = np.load(old / "support.npz")["xyz"]
    clouds = [before] + [
        np.loadtxt(path, skiprows=10)[:, :3] for path in [original, corrected]
    ]
    write(dst / "preview.png", picture(clouds, [camera, camera, patch]))
    ref = project(hub, display)
    whole = [ref, project(old / "full.ply", camera), project(scene, patch)]
    print("unaltered scene placement", compare(whole))
    write(
        dst / "scene.png",
        sheet(
            ["Original poses", "Corrected poses", "EXStar   /   earlier scan"],
            ["coverage"],
            [whole[1], whole[2], ref],
            480,
            "Board window   /   scene reconstruction",
        ),
    )
    reference = list(pyramid(raster(target())))
    evaluate = runpy.run_path(str(Path(__file__).with_name("hq-pcb.py")))["evaluate"]
    cad = np.load(step)
    print("EXStar")
    evaluate(vertices(hub), cad)
    grids = [ref]
    for path in (old / "mode-120.ply", local, *others):
        pts = vertices(path)
        rigid = fit(reference, pts[:: max(1, len(pts) // 30000)])
        g = project(path, np.linalg.inv(rigid))
        grids.append(g)
        print(path, "registration shift mm", rigid[:3, 3])
        evaluate(apply(display @ rigid, pts), cad)
    print("reference, earlier, D38 and variants", compare(grids))
    common = np.isfinite([cells(x) for x in grids]).all(0)
    for grid in grids[1:]:
        relief(cells(ref), cells(grid), common)
    write(
        dst / "detail.png",
        sheet(
            [
                "Earlier local fusion",
                "D38   /   local fusion",
                "EXStar   /   earlier scan",
            ],
            ["coverage"],
            [grids[1], grids[2], ref],
            480,
            "PCB detail   /   aligned to a prior DepthLab scan",
        ),
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    score(*map(Path, sys.argv[1:]))
