"""Measure the recorded E153 controls independently from reconstruction."""

import runpy
import sys
from pathlib import Path

import numpy as np
from audit38 import vertices
from cloud29 import display
from compare151 import cells, compare, project, sheet, write
from compare3611 import extent, panel, review
from compare3611 import raster as grid
from detail28 import compare as relief
from fit29 import apply, fit, pyramid, raster, target
from hub3611 import load
from view3611 import label, muted


def report(old, current, hub, step, output, latest):
    """The general scene remains in the first camera's frame. Local crops allow rigid registration."""
    output.mkdir(exist_ok=False)
    ref = project(hub, display)
    old_scene = project(old / "corrected.ply", np.load(old / "region.npy"))
    scenes = [ref, old_scene]
    for mesh in [current / "relief0.38.ply", current / "extra.ply", latest]:
        scenes.append(project(mesh, np.load(current / "base.npy")))
    print(
        "global coverage and disagreement, EXStar / D38 / 96 / 191 / final",
        compare(scenes),
    )
    ref_cad = runpy.run_path(str(Path(__file__).with_name("hq-pcb.py")))["evaluate"]
    model = list(pyramid(raster(target())))
    patch = [ref]
    with np.load(step) as cad:
        print("EXStar")
        ref_cad(vertices(hub), cad)
        for folder in [old / "main.10", current / "standard10", current / "main-10"]:
            path = folder / "local.ply"
            pts = vertices(path)
            transform = fit(model, pts[:: max(1, len(pts) // 30000)])
            patch.append(project(path, np.linalg.inv(transform)))
            print(folder.name, "CAD")
            ref_cad(apply(display @ transform, pts), cad)
    print(
        "local coverage and disagreement, EXStar / D38 / broad / adaptive",
        compare(patch),
    )
    mask = np.isfinite([cells(v) for v in patch]).all(0)
    for v in patch[1:]:
        relief(cells(ref), cells(v), mask)
    write(
        output / "detail.png",
        sheet(
            ["Whole scene / 0.38 mm", "Local detail / 0.10 mm", "EXStar Hub"],
            ["coverage"],
            [scenes[-1], patch[-1], ref],
            440,
            "PCB geometry from two separate scans",
        ),
    )
    write(
        output / "scene.png",
        sheet(
            ["Earlier whole scene", "New whole scene", "EXStar Hub"],
            ["coverage"],
            [old_scene, scenes[-1], ref],
            440,
            "PCB detail in the full reconstruction",
        ),
    )


def adapter(current, dest):
    with np.load("local/hub3611/vendor.npz") as data:
        views = [grid(data["v"], data["f"])]
    views += [
        grid(*load(f))
        for f in [Path("local/fixed3611/wide.ply"), current / "full0.38.ply"]
    ]
    sheet = np.full((815, 1548, 3), 249, "u1")
    label(sheet, 30, 49, "SD adapter    /    Thickness above the backing", 1.0, thick=2)
    label(
        sheet,
        30,
        86,
        "Caliper reading   2.00 mm      /      Separate IR scans      /      White corners delimit a 26 x 18 mm window",
        0.63,
        muted,
    )
    for i, (key, v) in enumerate(
        zip(["EXStar Hub", "Earlier DepthLab", "New DepthLab"], views, strict=True)
    ):
        h, _, rise, _ = review(key, v)
        _, rim, center = extent(h, rise)
        x = 30 + i * 504
        label(sheet, x, 137, key, 0.8, thick=2)
        sheet[156:636, x : x + 480] = panel(h)
        label(
            sheet,
            x,
            677,
            f"{rise:.3f} mm    /    Error {rise - 2.0:+.3f} mm",
            0.68,
            thick=2,
        )
        label(
            sheet, x, 717, f"Center {center:.1%}      Outer band {rim:.1%}", 0.59, muted
        )
    label(
        sheet,
        30,
        779,
        "Blue shows the backing. Green and yellow show raised surfaces. Gray marks missing measurements.",
        0.64,
        muted,
    )
    write(dest, sheet)


if __name__ == "__main__":
    old, current, latest, dest = map(Path, sys.argv[1:])
    report(old, current, Path("local/hub28.ply"), Path("local/map16.npz"), dest, latest)
    adapter(current, dest / "adapter.png")
