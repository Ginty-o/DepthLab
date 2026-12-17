"""Offline-only D38 driver. Always write into a new workspace."""

import argparse
import subprocess
from pathlib import Path

import align38
import cv2
import fuse38
import joint38
import links38
import narrow38
import numpy as np
import stereo38


def tangent(selection):
    """Return camera-from-patch. Positive depth goes into the selected surface."""
    center, normal, along = np.asarray(selection, float).reshape(3, 3)

    def unit(vec):
        length = np.linalg.norm(vec)
        if not np.isfinite(length) or length < 1.0e-6:
            raise ValueError("degenerate selection")
        return vec / length

    if not np.isfinite(center).all():
        raise ValueError("invalid center")
    z = unit(normal)
    x = unit(along - z * (z @ along))
    base = np.eye(4)
    base[:3] = np.column_stack((x, np.cross(z, x), z, center))
    return base


def run(args):
    cv2.setNumThreads(1)
    if not all(x.is_file() for x in (args.studio, args.take, args.poses)):
        raise ValueError("need Studio executable, raw take and original pose table")
    if args.narrow and args.region is None and args.patch is None:
        raise ValueError("narrow stereo needs a patch")
    out = args.output
    out.mkdir(exist_ok=False)

    def studio(*cmd):
        subprocess.run([str(args.studio.resolve()), *(str(v) for v in cmd)], check=True)

    rgb, rays, ir, fit = out / "rgb", out / "stereo.rays", out / "ir", out / "corrected"
    studio("--rgbd", args.take, args.poses, rgb)
    links38.run(rgb, args.poses, out / "color.npz")
    studio("--rays", args.take, args.poses, rays, 12)
    stereo38.run(rays, ir)
    joint38.run(out / "color.npz", ir / "links.npz", args.poses, fit, relax=args.relax)
    csv = fit.with_suffix(".csv")
    if args.scene != "skip":
        studio(
            "--adaptive-mesh" if args.scene == "adaptive" else "--mesh-poses",
            args.take,
            csv,
            out / "scene.ply",
        )
    if args.points:
        studio("--point-replay", args.take, csv, out / "preview.ply", 550)
    base = args.region
    if args.patch is not None:
        base = out / "region.npy"
        np.save(base, tangent(args.patch))
    if base is not None:
        views = out / "views"
        align38.run(rays, fit.with_suffix(".npz"), base, views)
        fuse38.fuse(views, args.pitch, out / "surface")
        if args.narrow:
            narrow38.run(rays, views, out / "narrow")
            fuse38.fuse(out / "narrow", args.pitch, out / "alternative")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("take", "poses", "output"):
        p.add_argument(name, type=Path)
    p.add_argument(
        "--studio", type=Path, default=Path("target/release/depthlab-studio.exe")
    )
    p.add_argument(
        "--scene", choices=("standard", "adaptive", "skip"), default="standard"
    )
    p.add_argument(
        "--relax",
        action="store_true",
        help="test a weaker motion prior on well-linked views",
    )
    p.add_argument("--points", action="store_true")
    loc = p.add_mutually_exclusive_group()
    loc.add_argument(
        "--region",
        type=Path,
        help="4x4 camera-from-patch matrix in corrected native left coordinates (.npy)",
    )
    loc.add_argument(
        "--patch",
        type=float,
        nargs=9,
        help="XYZ center in mm, inward unit normal, local X direction in corrected native left coordinates",
    )
    p.add_argument("--pitch", type=float, choices=(0.15, 0.10, 0.05), default=0.10)
    p.add_argument(
        "--narrow",
        action="store_true",
        help="also test narrow reciprocal matching on the same aligned views",
    )
    run(p.parse_args())
