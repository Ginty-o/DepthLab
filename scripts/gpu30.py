"""Private file adapter and numerical replay check for the Rust example."""

import sys

import numpy as np
from evidence30 import inputs, normalize


def pack(path):
    b, d = inputs()
    with open(path, "xb") as f:
        f.write(b"D30TEST1")
        for v in d:
            np.array([*v["P"].ravel(), b, 0, 0, 0], "<f4").tofile(f)
            for raw in v["img"]:
                normalize(raw).astype("<f4").tofile(f)


def compare(path):
    ref = np.load("local/new30.npz")["scores"]
    result = np.fromfile(path, "<f4").reshape(-1, 720, 720, 2).transpose(3, 0, 1, 2)
    err = np.abs(result - ref)
    print("mean/p99/max score delta", err.mean(), np.percentile(err, 99), err.max())

    def peak(a):
        return np.argmax(a[0] / np.maximum(a[1], 1), axis=0)

    match = np.mean(peak(ref) == peak(result))
    print("identical winning bins", match)
    assert np.isfinite(result).all() and match > 0.98 and err.mean() < 0.05


if __name__ == "__main__":
    {"pack": pack, "compare": compare}[sys.argv[1]](sys.argv[2])
