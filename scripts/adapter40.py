"""Caliper comparison. Freeze D36.11 view selection and rigid charts, then rematch the raw stereo."""

import struct
import sys
from pathlib import Path

import cv2
import numpy as np
from compare3611 import extent, raster, review
from hub3611 import load
from links38 import rigid
from physical33 import rapid, rectified
from rays32 import B
from step3611 import align
from stereo39 import compute


def build(path, mode="local"):
    from maps40 import native
    from stereo38 import match

    data, raw = rapid("sd36m")
    poses = {}
    for i in np.flatnonzero(raw):
        f = Path("local/move3611") / f"{i:03d}.npz"
        if not f.is_file():
            continue
        with np.load(f) as frame:
            try:
                adjusted = align(frame)
            except ValueError:
                continue
            if frame["idx"] != i or frame["raw"] != raw[i]:
                raise ValueError("mismatched source")
            r, t = rigid(frame["points"][::20].astype(float), adjusted[::20])
            a = np.eye(4)
            a[:3, :3] = r.T
            a[:3, 3] = t[0]
            poses[i] = frame["P"] @ np.linalg.inv(a)
    print(len(poses), "accepted charts", flush=True)
    with path.open("xb") as f:
        f.write(struct.pack("<8sII", b"DLVOL040", len(poses), 2))
        for p, images in zip(poses.values(), rectified(data, poses), strict=True):
            if mode == "native":
                pair = np.stack(images)
                d, _ = match({"img": pair, "P": p, "axes": np.eye(3)}, B)
                depth = native(pair, B, d)
                # Evaluate the same observed area as the local search.
                j, i = np.where(depth > 0)
                cam = (
                    np.c_[(i - 768) / 1320, (j - 632) / 1320, np.ones(len(i))]
                    * depth[j, i, None]
                )
                v = (cam - p[:, 3]) @ p[:, :3]
                keep = (np.abs(v[:, :2]) < 39).all(1) & (v[:, 2] > -7) & (v[:, 2] < 2)
                depth[j[~keep], i[~keep]] = 0
                f.write(p.astype("<f4").tobytes())
                f.write(depth.astype("<f4").tobytes())
                continue
            cloud, _ = compute(np.stack(images), p, B, np.zeros((720, 720), "f"))
            x, y, z = (cloud @ p[:, :3].T + p[:, 3]).T
            i = np.rint(1320 * x / z + 768).astype(int)
            j = np.rint(1320 * y / z + 632).astype(int)
            depth = np.zeros((1264, 1536), "<f4")
            depth[j, i] = z
            f.write(p.astype("<f4").tobytes())
            f.write(depth.tobytes())


def split(source, out):
    # Same accept/reject and frame order as build(). These are request
    # groups, not a guarantee about the exposure applied by the device.
    requests = []
    for file in sorted(Path("local/move3611").glob("*.npz")):
        with np.load(file) as frame:
            try:
                align(frame)
            except ValueError:
                continue
            requests.append(int(frame["raw"]))
    dtype = np.dtype([("P", "<f4", (3, 4)), ("D", "<f4", (1264, 1536))])
    with source.open("rb") as f:
        if f.read(16) != struct.pack("<8sII", b"DLVOL040", len(requests), 2):
            raise ValueError("expected matching adapter views")
    data = np.memmap(source, mode="r", offset=16, dtype=dtype)
    if len(data) != len(requests):
        raise ValueError("wrong adapter view count")
    masks = {f"p{r}": np.array(requests) == r for r in np.unique(requests)}
    first = np.arange(len(data)) < len(data) // 2
    masks.update(first=first, last=~first)
    out.mkdir(exist_ok=False)
    for name, mask in masks.items():
        if mask.sum() < 6:
            continue
        with (out / f"{name}.vol").open("xb") as dst:
            dst.write(struct.pack("<8sII", b"DLVOL040", int(mask.sum()), 2))
            for k in np.flatnonzero(mask):
                dst.write(data[k].tobytes())


def score(files):
    with np.load("local/hub3611/vendor.npz") as h:
        refs = {"EXStar": raster(h["v"], h["f"])}
    for file in [Path("local/fixed3611/wide.ply"), *files]:
        refs[file.stem] = raster(*load(file))
    for name, g in refs.items():
        h, _mask, step, _ = review(name, g)
        extent(h, step)
        print(name, "error from calipers", round(step - 2.0, 5))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if sys.argv[1] in ("build", "native"):
        build(Path(sys.argv[2]), sys.argv[1])
    elif sys.argv[1] == "split":
        split(Path(sys.argv[2]), Path(sys.argv[3]))
    else:
        score(list(map(Path, sys.argv[1:])))
