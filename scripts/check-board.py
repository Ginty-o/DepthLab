"""Offline cross-check of Rust site IDs against E70 contours and E49 binary camera records."""
from pathlib import Path
import base64
import runpy
import struct
import sys

import cv2 as cv
import numpy as np

legacy = runpy.run_path(str(Path(__file__).with_name("board-observations.py")))
grid = legacy["grid"]
points = np.column_stack((grid, np.zeros(len(grid))))
root = Path("local/e49")


def profile(stage):
    return [legacy["cam"](root / stage, name) for name in ("Left", "Right", "Tex")]


def metadata(folder):
    field = base64.b64decode((folder / "board").read_bytes(), validate=True)
    name, x, y = (root / "after/FAST/board.txt").read_bytes().split()
    if len(field) != 23 or field[:15] != name:
        raise ValueError("Unexpected board record")
    values = struct.unpack("<ff", field[15:])
    np.testing.assert_allclose(values, [float(x), float(y)], atol=.005, rtol=0)
    print("Board prefix matches, scalar fields", values)
    folder = root / "after/FAST"
    a, b = [np.fromfile(folder / f"TexCCF{k}_bin.txt", "<f8") for k in ("", "Sample")]
    np.testing.assert_allclose(b[:4], a[:4] * 2 / 3, atol=1e-8, rtol=0)
    np.testing.assert_allclose(a[4:], b[4:], atol=1e-10, rtol=0)


def independent(label):
    obs = []
    for channel, images in legacy["frames"](label).items():
        blurred = cv.GaussianBlur(np.mean(images[-20:], axis=0), (5, 5), 1)
        levels = range(16, 43, 2) if channel == "luma" else range(3, 11)
        candidates = [legacy["assign"](legacy["rings"](blurred, k)) for k in levels]
        candidates = [x for x in candidates if x is not None]
        q = np.array([np.median([v[i] for mask, v in candidates if mask[i]], axis=0)
                      for i in range(40)])
        obs.append(([1919, 1199] if channel == "luma" else [1535, 1263]) - q)
    return np.array(obs)


def residual(obs, cameras, pitch=32.):
    # Estimate pose from the left view only. Predict the other views without refitting.
    left = cameras[0]
    ok, rot, t = cv.solvePnP(points, obs[0], *left[:2])
    if not ok or t[2, 0] <= 0:
        raise ValueError("invalid pose")
    errors = []
    for (k, d, r, tr), measured in zip(cameras, obs):
        rel = r @ left[2].T
        pred = cv.projectPoints(points * pitch, rel @ cv.Rodrigues(rot)[0],
                                rel @ (t * pitch - left[3]) + tr, k, d)[0].reshape(-1, 2)
        errors.append(np.sqrt(np.mean(np.sum((pred - measured)**2, axis=1))))
    return np.array(errors)


def check(label, path):
    rows = np.loadtxt(path, delimiter=",", skiprows=1).reshape(3, 40, 6)
    for i, view in enumerate(rows):
        np.testing.assert_array_equal(view[:, 0], i)
        np.testing.assert_array_equal(view[:, 1], np.arange(40))
        np.testing.assert_array_equal(view[:, 2:4], grid)
    obs = rows[:, :, 4:].copy()
    dif = np.linalg.norm(obs - independent(label), axis=2)
    print(label, "contour comparison median/max", np.median(dif, axis=1), dif.max(axis=1))
    cams = profile("after")
    omit = obs.copy()
    omit[:2, :, 1] -= 1
    for name, sample, model in [
        ("after", obs, cams), ("before", obs, profile("before")),
        ("swap", obs[[1, 0, 2]], cams), ("omit mono row", omit, cams),
        ("rotate", np.array([[[1535, 1263]], [[1535, 1263]], [[1919, 1199]]]) - obs, cams),
        ("no distortion", obs, [(k, d*0, r, t) for k, d, r, t in cams])
    ]:
        print(name, "RMS", residual(sample, model).round(4))
    pitch = min(np.arange(31., 33., .005), key=lambda p: residual(obs, cams, p)[1])
    print("best right pitch", round(pitch, 3))
    if not np.isfinite(dif).all() or dif.max() > 2 or not np.all(residual(obs, cams) < 1.2):
        raise ValueError("board regression")


if __name__ == "__main__":
    metadata(Path(sys.argv[1]))
    for key, path in zip(("e70a", "e70b"), sys.argv[2:4], strict=True):
        check(key, path)
    for path in sys.argv[4:]:
        check(Path(path).stem, path)
