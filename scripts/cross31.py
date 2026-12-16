"""Match the Rust half-scale board check using the independent camera model."""

import subprocess
from pathlib import Path

import numpy as np
from rig31 import fast, pixels, read, rect


def rust_style(v, rig):
    lenses, _r, t = rig
    a, b = rect(rig)
    u = pixels(v[0], lenses[0], a)
    w = pixels(v[1], lenses[1], b)
    dy = (u[:, 1] - w[:, 1]) / 2
    # Rust board() uses the left y coordinate and only the first row.
    q = (
        np.c_[u - [768, 632], np.full(40, 1320)]
        * (np.linalg.norm(t) / (u[:, 0] - w[:, 0]))[:, None]
    )
    return np.array(
        [np.sqrt(np.mean(dy**2)), max(abs(dy)), np.linalg.norm(q[0] - q[6])]
    )


def check():
    files = []
    for folder in ["e84b", "e85a", "e86a"]:
        for i in range(1, 16):
            files.append(
                next(
                    p
                    for tag in ["selected", "pose"]
                    if (p := Path("local") / folder / f"{tag}-{i:02}.csv").exists()
                )
            )
    files.extend(
        Path("local") / p
        for p in [
            "e70a-final82.csv",
            "e70b-final82.csv",
            "e82c.csv",
            "e83b.csv",
            "e83c/pose-01.csv",
            "e106center.csv",
            "check31d.csv",
        ]
    )
    text = subprocess.check_output(
        ["target/release/depthlab-studio.exe", "--board-check", *files], text=True
    )
    lines = text.splitlines()
    errors = []
    for path, line in zip(files, lines, strict=True):
        row = line.split()
        actual = np.asarray([row[-5], row[-3], row[-1]], float)
        errors.append(abs(actual - rust_style(read(path), fast())))
    print(len(files), "max RMS, peak and first width mismatch", np.max(errors, 0))
    assert np.max(errors) < 0.00051


if __name__ == "__main__":
    check()
