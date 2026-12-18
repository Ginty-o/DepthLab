"""Verified markerless finish. Depth is computed in Rust on the selected GPU."""

import csv
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import bundle39
import cv2
import dense158
import links38
import numpy as np
import verify39
from graph38 import load_trace
from joint38 import split


def interval(rows):
    # Decide on temporal coverage before fitting, without looking at residuals.
    # Never interpolate across a gap the independent motion check cannot bridge.
    ids = np.array([int(r["id"]) for r in rows], dtype=np.int64)
    if len(ids) == 0 or np.any(np.diff(ids) <= 0):
        raise ValueError("Expected an ordered pose trace")
    if any(r["status"] not in {"ok", "control", "weak", "lost"} for r in rows):
        raise ValueError("Unknown pose status")
    valid = ids[[r["status"] == "ok" for r in rows]]
    if len(valid) < 72:
        raise ValueError(
            "Too few tracked pairs for detail. Keep the target in view longer."
        )
    groups = np.split(valid, np.where(np.diff(valid) > 160)[0] + 1)
    best = max(groups, key=len)
    if len(best) < max(72, 0.60 * len(valid)):
        raise ValueError(
            "Tracking gaps split the scan. Repeat with slower motion and more overlap."
        )
    return int(best[0]), int(best[-1]), len(best), len(valid)


def selection(rows, out):
    first, last, used, total = interval(rows)
    if used < total:
        note = (
            f"Partial detail from {used} of {total} tracked pairs "
            f"(frames {first} to {last}). Standard includes the other tracked views."
        )
        print(note, flush=True)
        (out / "partial.txt").write_text(note, encoding="ascii")
    path = out / "window.csv"
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        for row in rows:
            if not first <= int(row["id"]) <= last:
                row = dict(row, status="control")
            writer.writerow(row)
    return path


def check_color(path):
    ids, train, _ = split(path)
    seen = len(np.unique(train[:, :2]))
    need = int(np.ceil(0.68 * len(ids)))
    print(f"Color support {seen}/{len(ids)}, need {need}", flush=True)
    if seen < need:
        raise ValueError(
            f"Only {seen} of {len(ids)} color views linked. Need {need}. "
            "Keep textured surfaces in view and move more slowly."
        )


def run(take, poses, out, studio):
    cv2.setNumThreads(1)
    start = time.perf_counter()
    previous = 0

    def progress(stage, label):
        nonlocal previous
        if (out / "cancel.request").exists():
            raise SystemExit("Detail cancelled at stage boundary")
        if stage != previous:
            print(f"{time.perf_counter() - start:.2f}s   {stage} {label}", flush=True)
            previous = stage
        (out / "stage.txt").write_text(f"{stage} {label}", encoding="ascii")

    progress(2, "Checking tracking and disk space")
    rows = load_trace(poses)
    if len(rows) > 7200 or any(r.get("take", "1") != "1" for r in rows):
        raise ValueError(
            "Detail requires one take with at most 7,200 stereo pairs."
        )
    poses = selection(rows, out)
    # Color imagery, rays, native and coarse maps, final volume and mesh.
    need = (2 << 30) + len(rows) * 2_300_000
    if shutil.disk_usage(out).free < need:
        raise ValueError(f"Detail needs about {need / 1e9:.1f} GB free for this take")

    rgb, stem, rays = out / "color", out / "capture", out / "capture.rays"
    motion, links = rgb / "motion.csv", out / "color.npz"
    maps, gate = out / "capture-ir", out / "gates.npz"
    fit, matched = out / "corrected", out / "matched.bin"
    progress(3, "Reading stereo, color and motion together")
    subprocess.run([studio, "--detail-inputs", take, poses, rgb, rays], check=True)
    workers = dense158.workers()
    print("Feature workers", workers, flush=True)
    progress(4, "Matching stereo on GPU and linking color views")
    with ThreadPoolExecutor(1) as pool:
        gpu = pool.submit(
            subprocess.run, [studio, "--stereo-depth", rays, matched], check=True
        )
        links38.run(rgb, poses, links, workers=workers)
        check_color(links)
        progress(5, "Checking matched stereo frames")
        gpu.result()
    frames, data = dense158.read(matched, rays)
    dense158.describe_ir(frames, data, maps, progress)
    progress(7, "Verifying surface support")
    verify39.verify(links, stem, gate, data["half"])
    progress(8, "Aligning accepted views")
    bundle39.run(links, maps / "links.npz", gate, poses, motion, fit)
    progress(9, "Combining depth measurements")
    dense158.archive(frames, data, fit.with_suffix(".npz"), out / "depth.vol", progress)
    print(f"{time.perf_counter() - start:.2f}s   Verified volume ready", flush=True)


if __name__ == "__main__":
    try:
        run(*map(Path, sys.argv[1:]))
    except (ValueError, OSError, subprocess.CalledProcessError) as e:
        Path(sys.argv[3], "error.txt").write_text(str(e), encoding="utf8")
        raise
