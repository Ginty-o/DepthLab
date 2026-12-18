"""Offline markerless Finish for a single DLFR with synchronized color, stereo and IMU."""

import shutil
import subprocess
import sys
from pathlib import Path

import bundle39
import cv2
import links38
import maps40
import stereo38
import verify39
from graph38 import load_trace


def run(take, poses, out, studio):
    cv2.setNumThreads(1)

    def progress(stage, label):
        if (out / "cancel.request").exists():
            raise SystemExit("Detail cancelled at stage boundary")
        (out / "stage.txt").write_text(f"{stage} {label}", encoding="ascii")

    progress(2, "Checking recording and disk space")
    rows = load_trace(poses)
    if len(rows) > 7200 or any(r.get("take", "1") != "1" for r in rows):
        raise ValueError("experimental detail needs one take up to 7200 stereo pairs")

    # Depth maps, RGB-D evidence, native views and ASCII PLY. Keep a margin
    # for the final mesh and refuse early if scratch space is clearly short.
    need = (2 << 30) + len(rows) * 1_500_000
    if shutil.disk_usage(out).free < need:
        raise ValueError(f"Detail needs about {need / 1e9:.1f} GB free for this take")

    def replay(mode, *args):
        print(mode, flush=True)
        subprocess.run([studio, mode, take, *args], check=True)

    rgb, stem, rays = out / "color", out / "capture", out / "capture.rays"
    motion, links = rgb / "motion.csv", out / "color.npz"
    maps, gate = out / "capture-ir", out / "gates.npz"
    fit = out / "corrected"
    progress(3, "Reading color and motion")
    replay("--rgbd-motion", poses, rgb)
    progress(4, "Linking overlapping views")
    links38.run(rgb, poses, links)
    progress(5, "Reading native stereo frames")
    replay("--rays", poses, rays, "12")
    progress(6, "Matching stereo detail")
    stereo38.run(rays, maps)
    progress(7, "Verifying surface support")
    verify39.verify(links, stem, gate)
    progress(8, "Aligning accepted views")
    bundle39.run(links, maps / "links.npz", gate, poses, motion, fit)
    progress(9, "Combining depth measurements")
    maps40.archive(
        rays, maps, fit.with_suffix(".npz"), out / "depth.vol", limit=400, full=True
    )


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
