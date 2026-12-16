"""Deterministic synthetic calibration, gradients and confidence checks."""

from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from adjust31 import bundle, project
from fusion31 import confidence
from joint31 import linearize, move
from rig31 import SITES, metrics, read, triangulate
from super31 import sampling, solve


def camera():
    rng = np.random.default_rng(31)
    l = np.array(
        [
            [1318, 1317, 801, 615, -0.06, 0.01, 0.0001, 0.0002, -0.02],
            [1320, 1321, 710, 626, -0.05, 0.005, -0.0003, 0.0001, 0.01],
        ]
    )
    r = cv2.Rodrigues(np.array([0.004, 0.12, 0.005]))[0]
    rig = (l, r, -r @ np.array([96.0, 0.2, 8.0]))
    truth = []
    observed = []
    for _ in range(14):
        p = SITES @ cv2.Rodrigues(rng.uniform(-0.25, 0.25, 3))[0].T + rng.uniform(
            [0, -15, 335], [65, 15, 440]
        )
        truth.append(p)
        uv, j, k = project(p, l[0])
        observed.append([uv, project(p @ r.T + rig[2], l[1])[0], uv])
    views = np.array(observed)
    points, dy = triangulate(views, rig)
    assert np.max(abs(points - truth)) < 1e-6 and np.max(abs(dy)) < 1e-7
    for values, jac in [(p, j), (l[0], k)]:
        for i in range(jac.shape[2]):
            step = np.zeros_like(values)
            step[..., i] = 1e-5

            def predict(q, values=values):
                return project(q, l[0])[0] if values is p else project(p, q)[0]

            np.testing.assert_allclose(
                (predict(values + step) - predict(values - step)) / 2e-5,
                jac[:, :, i],
                atol=1e-6,
            )
    start = (l.copy(), r.copy(), rig[2].copy())
    start[0][1, 3] += 0.6
    fitted, _sites = bundle(views[:10], start, False)
    before = metrics(views[10:], start)[:, 1].mean()
    after = metrics(views[10:], fitted)[:, 1].mean()
    print("held dy RMS", before, after)
    assert after < before * 0.1
    assert abs(np.linalg.norm(start[2]) - np.linalg.norm(fitted[2])) < 1e-9
    with TemporaryDirectory() as td:
        path = Path(td) / "bad.csv"
        np.savetxt(path, np.zeros((120, 6)), delimiter=",", header="bad ids")
        try:
            read(path)
        except ValueError:
            pass
        else:
            raise AssertionError("duplicate sites accepted")


def derivative():
    rng = np.random.default_rng(40)
    p = np.c_[np.eye(3), [48.25, 1.25, 300]]
    xyz = rng.uniform([-10, -10, -1], [10, 10, 1], (60, 3))
    im = rng.uniform(-1, 1, (1264, 1536, 2))
    im[:, :, 1] = 1
    pair = [im, im]
    _a, w, j = linearize(pair, 96, p, xyz)
    assert (w == 1).all()
    for i, d in enumerate(np.eye(6) * 1e-7):
        left = linearize(pair, 96, move(p, -d), xyz)[0]
        right = linearize(pair, 96, move(p, d), xyz)[0]
        np.testing.assert_allclose((right - left) / 2e-7, j[:, i], atol=1e-5)
    values = confidence(
        {
            "a": np.array([1.0, 1.0, 1.0]),
            "b": np.array([1.0, 2.0, np.nan]),
            "confidence": np.ones(3),
        }
    )
    assert values[0] > 0.99 and values[1] < 0.02 and values[2] == 0


if __name__ == "__main__":
    xy = np.random.default_rng(31).uniform(0, 62, (20000, 2)).astype("f")
    field = np.ones((64, 64), "f")
    field[20:44, 25:39] += 0.2
    seed = cv2.GaussianBlur(field, (0, 0), 2)
    targets = sampling(xy, field.shape) @ seed.ravel()
    recovered = solve(seed, xy, targets, 2.0)
    assert np.mean(abs(recovered - field)) < np.mean(abs(seed - field))
    camera()
    derivative()
    print(
        "PASS projection, rigid baseline, self-calibration, missing IDs, gradients, confidence"
    )
