"""Re-match only accepted views, keeping their optimized poses fixed."""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from cloud29 import stereo
from sweep25 import load


def run(src, patch, dst):
    b, frames = load(src)
    with np.load(patch / "patch.npz") as f:
        ids = f["ids"]
        valid = f["valid"]
        matrices = f["P"]
    if not np.array_equal(frames["id"], ids):
        raise ValueError("mismatched views")
    dst.mkdir(exist_ok=False)

    def extract(k):
        v, _ = stereo(
            {"img": frames[k]["img"], "P": matrices[k]}, b, np.eye(4), narrow=True
        )
        if len(v) < 8000:
            return False
        np.save(dst / f"v{k}.npy", v)
        return True

    chosen = np.flatnonzero(valid)
    with ThreadPoolExecutor(5) as pool:
        valid[chosen] = list(pool.map(extract, chosen))
    print("narrow matches", valid.sum(), flush=True)
    np.savez(dst / "patch.npz", valid=valid, ids=ids, P=matrices)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*map(Path, sys.argv[1:]))
