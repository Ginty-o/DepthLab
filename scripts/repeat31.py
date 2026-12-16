"""Disjoint 20-triplet stationary checks using the release CLI on verified USB data."""

import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from adjust31 import score
from audit31 import load
from rig31 import align, fast, metrics, read, triangulate


def windows(path):
    exe = "target/release/depthlab.exe"
    subprocess.run([exe, "sensor-replay", path], check=True, stdout=subprocess.DEVNULL)
    with open(path, "rb") as f, TemporaryDirectory(dir="local") as tmp:
        if f.read(8) != b"DLFR0002":
            raise ValueError("expected USB session")
        buf = bytearray()
        nbytes = 20 * (1941504 + 1941505 + 3456065)
        while header := f.read(22):
            n = int.from_bytes(header[18:], "little")
            if header[1] == 1:
                buf.extend(f.read(n))
                f.seek(8, 1)
            else:
                f.seek(n + 8, 1)
            if len(buf) >= nbytes:
                raw = Path(tmp) / "frames.bin"
                dest = raw.with_suffix(".csv")
                raw.write_bytes(buf[:nbytes])
                del buf[:nbytes]
                subprocess.run([exe, "board", raw, dest], check=True)
                yield read(dest)
                dest.unlink()


if __name__ == "__main__":
    v = np.stack(list(windows("local/check31d.dlfr")))
    assert len(v) == 2
    rig = fast()
    pts, _ = triangulate(v, rig)
    r, c = align(*pts)
    error = np.linalg.norm(pts[0] @ r.T + c - pts[1], axis=1)
    print(
        "pixel p50,90 by camera",
        np.percentile(np.linalg.norm(v[1] - v[0], axis=2), [50, 90], axis=1),
    )
    print("rigid 3D repeat p50,p90,max", np.percentile(error, [50, 90, 100]))
    print(metrics(v, rig))
    print("sites diagnostic", score(v, rig, load("shared")[1]))
