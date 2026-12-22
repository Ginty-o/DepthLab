"""Bind the Rust/DX12 depth results to their original frame and sensor clock."""

import os
import struct
from concurrent.futures import ThreadPoolExecutor

import cv2
import features159
import numpy as np
from align38 import corrections
from rig31 import fast, rect
from stereo38 import describe, link_frames
from sweep25 import load


def workers():
    # OpenCV and BLAS each have one worker per outer job.
    return max(1, min(12, (os.cpu_count() or 2) // 2))


FORMAT = np.dtype(
    [
        ("id", "<u4"),
        ("tick", "<u4"),
        ("half", "<f4", (632, 768)),
        ("full", "<f4", (1264, 1536)),
    ]
)


def read(path, rays):
    baseline, frames = load(rays, compact=True)
    with path.open("rb") as f:
        header = f.read(16)
        if len(header) != 16:
            raise ValueError("Incomplete GPU depth header")
        magic, count, b = struct.unpack("<8sIf", header)
    if (
        magic != b"DLMATCH1"
        or count != len(frames)
        or not 5 <= count <= 600
        or path.stat().st_size != 16 + FORMAT.itemsize * count
        or b != baseline
        or abs(b - np.linalg.norm(fast()[2])) > 0.001
    ):
        raise ValueError("GPU stereo archive does not match the camera or recording")
    data = np.memmap(path, mode="r", offset=16, dtype=FORMAT, shape=(count,))
    for name in ("id", "tick"):
        if not np.array_equal(data[name], frames[name]):
            raise ValueError("GPU depth is out of sync")
    return frames, data


def describe_ir(frames, data, maps, progress, studio=None):
    axes = rect(fast())[0]
    maps.mkdir(exist_ok=False)

    def view(i):
        d = data["half"][i]
        if not np.isfinite(d).all() or d.min() < 0 or d.max() > 700:
            raise ValueError("invalid stereo measurement")
        l = (
            frames["left"][i]
            if "left" in frames.dtype.names
            else cv2.resize(
                frames["img"][i][0], (768, 632), interpolation=cv2.INTER_AREA
            )
        )
        left = np.clip(np.log1p(l.astype("f")) * 48, 0, 255).astype("u1")
        if studio:
            return features159.detect(left)
        return describe({"P": frames["P"][i], "axes": axes}, left, d)

    with ThreadPoolExecutor(workers()) as pool:
        seq = []
        for i, item in enumerate(pool.map(view, range(len(frames)))):
            seq.append(item)
            if i % 30 == 0:
                progress(5, f"Locating surface features   /   {i + 1} of {len(frames)}")
        progress(6, "Linking overlapping infrared views")
        if studio:
            seq = features159.infrared(
                studio, seq, frames, axes, maps.parent / "matched.bin"
            )
        link_frames(seq, frames, maps, pool, studio)


def archive(frames, data, graph, out, progress):
    picks = np.rint(np.linspace(0, len(frames) - 1, min(len(frames), 400))).astype(int)
    g = corrections(frames["id"][picks], graph)
    poses = frames["P"][picks] @ np.linalg.inv(g)
    with out.open("xb") as f:
        f.write(struct.pack("<8sII", b"DLVOL041", len(picks), 2))
        for i, k in enumerate(picks):
            if i % 20 == 0:
                progress(9, f"Combining measurements   /   {i + 1} of {len(picks)}")
            f.write(poses[i].astype("<f4").tobytes())
            data["full"][k].tofile(f)
            left = frames["left"][k] if "left" in frames.dtype.names else cv2.resize(
                frames["img"][k][0], (768, 632), interpolation=cv2.INTER_AREA
            )
            if left.shape != (632, 768) or left.dtype != np.uint8:
                raise ValueError("Invalid infrared weight image")
            left.tofile(f)
