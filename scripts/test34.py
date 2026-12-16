"""Synthetic D33/D34 regression tests. No calibration files or USB required."""

import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
from bundle34 import solve
from combined34 import combine
from match34 import candidates, resolve, sweep
from motion33 import tracks
from optics34 import calibrate, corrected
from patch34 import Chart, select, triangles, visibility, write_mesh, zbuffer
from physical33 import SEQ, segment
from rays32 import B, F
from scene33 import scene


def fixture():
    rng = np.random.default_rng(98)
    noise = rng.normal(size=(2, 1264, 1536)).astype("f")
    for v in noise:
        v[:] = cv2.GaussianBlur(v, (9, 9), 1.3)
        v *= 0.65 / v.std()
    return np.array([0, 0, B * F / 315]), np.array([[32, 5, 7], [32, -5, 7]]), noise


class Capture(unittest.TestCase):
    def test_infer(self):
        trace = np.zeros((2, 240)) + np.arange(240)[None, :] * 0.04
        req = []
        for j, raw in enumerate(SEQ):
            n = 52 + j * 16
            trace[:, n + 2 :] += ([1, -1, -1, 1][j % 4]) * -1.8
            req.append((n, raw))
        self.assertEqual(segment(trace, req), [n + 2 for n, _ in req])
        trace[0] = np.roll(trace[0], 1)
        with self.assertRaises(ValueError):
            segment(trace, req)
        with self.assertRaises(ValueError):
            segment(trace * 0, req)

    def test_bias(self):
        d = np.linspace(310, 324, 2048, endpoint=False)
        bias = 0.027 * np.sin(d * 2 * np.pi)
        m = np.zeros((len(d), 6))
        m[:, 2] = d
        m[:, 4] = 1
        m[:, 5] = bias
        beta = calibrate([m])
        np.testing.assert_allclose(corrected(d, beta), d + bias, atol=1e-6)

    def test_joint(self):
        rng = np.random.default_rng(6)
        m = 800
        cam = rng.normal(0, 0.05, (8, 6))
        cam -= cam.mean(0)
        depths = rng.normal(0, 0.04, m)
        blocks = []
        for dx in cam:
            J = rng.normal(size=(m, 6))
            blocks.append((-J @ dx - J[:, -1] * depths, np.ones(m), J))
        x, y = solve(blocks, np.ones(6), 0.005)
        self.assertLess(abs(x - cam).max(), 0.002)
        self.assertLess(abs(y - depths).max(), 0.002)
        with self.assertRaises(ValueError):
            solve([(blocks[0][0], -np.ones(m), blocks[0][2])], np.ones(6), 0.005)


class Geometry(unittest.TestCase):
    def test_no_texture(self):
        blank = np.zeros((120, 180), "u1")
        with self.assertRaises(ValueError):
            tracks(blank, blank)

    def test_cross_scan(self):
        old = np.zeros((20, 20), "f")
        old[:, 10:] = 1
        new = old + 0.04
        old[8, 4] = np.nan
        old[6, 10] = np.nan
        old[4, 15] = np.nan
        new[4, 15] = np.nan
        new[11, 7] = 1
        value, add, _ = combine(old, new)
        self.assertEqual(add.sum(), 1)
        self.assertTrue(add[8, 4])
        self.assertEqual(value[11, 7], 0.0)
        self.assertTrue(np.isnan(value[6, 10]))

    def test_chart(self):
        y, x = np.mgrid[:12, :18].astype("f") * 0.25
        c = Chart.create([1, 2, 3], [1, -2, 1], [0.3, 0.4, 1], x, y)
        P = np.c_[cv2.Rodrigues(np.array([0.7, 0.4, -1]))[0], [5, 7, 250]]
        q = c.local_pose(P, 0.25)
        local = np.stack([x, y, x * 0 - 1]).reshape(3, -1)
        a = q[:, :3] @ local + q[:, 3, None]
        b = P[:, :3] @ c.world(1).reshape(3, -1) + P[:, 3, None]
        np.testing.assert_allclose(a, b, atol=0.0001)
        with self.assertRaises(ValueError):
            Chart.create([1, 2, 3], [1, 0, 0], [-1, 0, 0], x, y)
        with self.assertRaises(ValueError):
            c.local_pose(P, 0.2)

    def test_occlusion_either_eye(self):
        d = np.array([[10.0, 14.0]], "f")
        u = np.array([[4.0, 4.0]], "f")
        v = u.copy()
        a = zbuffer(u, v, d, (12, 12))
        clear = np.full_like(a, 1e6)
        for maps in ([a, clear], [clear, a]):
            w = visibility(maps, [(u, v), (u, v)], d)
            self.assertEqual(w[0, 0], 1)
            self.assertLess(w[0, 1], 0.1)

    def test_modes(self):
        scores = np.zeros((18, 4, 4), "f") + 0.1
        scores[[3, 9, 14]] = np.array([0.88, 0.84, 0.7])[:, None, None]
        levels = np.arange(18, dtype="f") * 0.1
        peaks = candidates(scores, levels)
        np.testing.assert_allclose(peaks[:, 0, 0, 0], [0.3, 0.9, 1.4])
        weights = np.ones_like(scores) * 4
        z = resolve(np.stack([scores * weights, weights, weights]), levels, penalty=0)[
            0
        ]
        self.assertFalse(np.isfinite(z).any())
        scores[9] = 0.61
        z = resolve(np.stack([scores * weights, weights, weights]), levels, penalty=0)[
            0
        ]
        np.testing.assert_allclose(z, 0.3, atol=0.001)
        z = resolve(
            np.zeros((3, *scores.shape), "f"),
            levels,
            extra=np.stack([weights, weights]),
        )[0]
        self.assertFalse(np.isfinite(z).any())

    def test_thin(self):
        y, x = np.mgrid[:5, :12].astype("f")
        a = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y)
        b = Chart.create([0, 4, 0.18], [0, 0, 1], [1, 0, 0], x, y)
        z = np.zeros_like(x)
        z[:, 5:7] = 1.4
        pts, faces = triangles(a, z, 0.3)
        self.assertEqual(np.ptp(pts[faces, 2], axis=1).max(), 0)
        self.assertEqual((pts[:, 2] < -1).sum(), 10)
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "test.ply"
            v, t = write_mesh(p, [(a, z), (b, z * 0)])
            self.assertEqual(v, 120)
            self.assertEqual(t, len(faces) + 88)
            all_t = np.loadtxt(p, skiprows=10 + v, dtype=int)[:, 1:]
            self.assertTrue(((all_t < 60).all(1) | (all_t >= 60).all(1)).all())
            with self.assertRaises(FileExistsError):
                write_mesh(p, [(a, z)])

    def test_rotated_stereo_opposite(self):
        rig = fixture()
        frames = [scene(rig, i, 650, 3, fixed_pulse=True) for i in range(12)]
        y, x = np.mgrid[-7:7:0.2, -6:6:0.2].astype("f")
        origin = np.array([2, -3, 8])
        R = cv2.Rodrigues(np.array([0.6, -0.32, 0.8]))[0]

        def change(f):
            p = f.pose
            r = p[:, :3] @ R.T
            return replace(
                f, pose=np.column_stack((r, p[:, 3] - r @ origin)).astype("f")
            )

        rotated = [change(f) for f in frames]
        base = Chart.create(origin, -R[:, 2], R[:, 0], x, y)
        other = Chart.create(origin + R[:, 2] * 0.2, R[:, 2], R[:, 0], x, y)
        seed = x * 0
        self.assertFalse(np.any(select(other, rotated, seed, 8)))
        with self.assertRaises(ValueError):
            select(base, [rotated[0]] * 2, seed, 1)
        levels = np.arange(-0.8, 2.1, 0.1, dtype="f")
        acc, _, _ = sweep(rotated, base, levels, seed, 9)
        z, _, _ = resolve(acc, levels, 1.35, minimum=0.6)
        ridge = z[(abs(x) < 0.5) & (abs(y) < 4)]
        flat = z[(abs(x) > 1.8) & (abs(x) < 3.5)]
        self.assertGreater(np.isfinite(flat).mean(), 0.8)
        self.assertLess(np.nanmedian(abs(flat)), 0.05)
        self.assertGreater(np.isfinite(ridge).mean(), 0.65)
        # Report the failure of the initial .09 mm ridge target explicitly.
        self.assertLess(np.nanmedian(abs(ridge - 1.35)), 0.11)
        alt = resolve(acc, levels, 1.35, minimum=0.6, recenter=True)[0]
        self.assertLess(
            np.nanmedian(abs(alt[(abs(x) < 0.5) & (abs(y) < 4)] - 1.35)), 0.09
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    unittest.main()
