"""Small, deterministic camera-free tests for the D36.11 checks."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from compare3611 import raster
from hub3611 import load
from paired3611 import fixed_chart, join
from rays32 import B, C, F
from reference3611 import chart, correct, spans, stereo_pose, supported, surface
from step3611 import align, crossings, grid, measure, robust_stack
from stereo36 import split_response


class StepCases(unittest.TestCase):
    def test_front_surface_and_no_fill(self):
        v = np.array([[-1.0, -1.0, 0], [1, -1, 0.1], [-1, 1, 0.1]])
        f = np.array([[0, 1, 2], [3, 4, 5], [1, 1, 2]])
        z = raster(np.vstack([v, v - [0, 0, 2]]), f, 0.2, 20)
        self.assertTrue(np.isnan(z[0, 0]))
        self.assertTrue(np.isnan(z[14, 14]))
        self.assertAlmostEqual(z[9, 9], -1.91, places=6)

    def test_preserve_and_veto(self):
        missing = np.nan
        w = np.array([1.0, missing, missing, missing, missing])
        alt = np.zeros(5)
        a = (np.array([1.0, 1.0, missing, missing, missing]), np.zeros(5))
        b = (w, np.array([0.0, 0.0, 0.0, 0.35, missing]))
        out, ok = join(w, alt, a, b)
        np.testing.assert_equal(ok, [False, False, True, False, False])
        np.testing.assert_equal(out, [1.0, missing, 0.0, missing, missing])
        a = (np.array([np.nan]), np.array([0.20]))
        b = (a[0], np.array([0.21]))
        _, ok = join(a[0], np.array([0.27]), a, b)
        self.assertFalse(ok.any())

    def test_frozen_pose(self):
        ref = {
            "idx": 3,
            "raw": 400,
            "first": 1,
            "second": 2,
            "fixed": np.zeros((2, 2, 2, 5)),
            "P": np.eye(3, 4),
        }
        src = {**ref, "points": np.array([[1.0, 2.0, 3.0]]), "P": np.eye(3, 4)}
        src["P"][2, 3] = 0.4
        np.testing.assert_allclose(fixed_chart(src, ref), [[1.0, 2.0, 3.4]])
        src["idx"] = 2
        with self.assertRaises(ValueError):
            fixed_chart(src, ref)

    def test_mesh_index_rejection(self):
        with TemporaryDirectory() as folder:
            f = Path(folder) / "mesh.ply"
            f.write_text(
                "ply\nformat ascii 1.0\nelement vertex 3\nelement face 2\nend_header\n0 0 0\n0 1 0\n1 0 0\n3 0 1 2\n3 0 2 3\n"
            )
            with self.assertRaisesRegex(ValueError, "invalid indices"):
                load(f)

    def setUp(self):
        y, x = np.mgrid[-22:22:0.2, -22:22:0.2] + 0.1
        self.half = np.array([13.0, 9.0])
        self.xy = np.c_[x.ravel(), y.ravel()]
        self.inner = np.all(abs(self.xy) < self.half, axis=1)
        self.d = np.array([0.023, -0.013])
        self.h = 1.43
        z = (
            self.xy @ self.d
            + 2.6
            - self.inner * self.h * np.linalg.norm(np.r_[self.d, 1.0])
        )
        self.points = np.c_[self.xy, z]

    def test_step_and_outliers(self):
        p = self.points.copy()
        p[::13, 2] += 1.3
        step, _, _, _, _ = measure(p, self.half)
        self.assertAlmostEqual(step, self.h, places=5)

    def test_no_step(self):
        p = self.points.copy()
        p[:, 2] = 0
        with self.assertRaises(ValueError):
            measure(p, self.half)

    def test_cross_and_gap(self):
        step, _, _, _, base = measure(self.points, self.half)
        cross = crossings(self.points, self.half, step, base)
        np.testing.assert_allclose(cross[:, 2], 2 * self.half, atol=0.012)
        remaining = self.points[abs(self.points[:, 0] - self.half[0]) > 1.1]
        cross = crossings(remaining, self.half, step, base)
        self.assertEqual(cross[0, 0], 0)
        self.assertTrue(np.isnan(cross[0, 2]))

    def test_sparse(self):
        with self.assertRaises(ValueError):
            surface(
                self.points, np.ones(len(self.points)), np.arange(len(self.points)) < 5
            )

    def test_chart_is_rigid(self):
        a = np.array([[-9, -6, 310], [10, -6, 310], [10, 5, 310], [-9, 5, 310]])
        uv = a[:, :2] * F / a[:, 2, None] + C
        p, local = stereo_pose(uv, uv[:, 0] - F * B / a[:, 2])
        q = chart(p, np.r_[self.d, 0])
        np.testing.assert_allclose(q[:, :3].T @ q[:, :3], np.eye(3), atol=1e-6)
        np.testing.assert_allclose(local + np.array([0.5, -0.5]), a[:, :2], atol=1e-5)
        with self.assertRaises(ValueError):
            stereo_pose(uv, uv[:, 0])

    def test_grid_and_layers(self):
        a = grid(
            np.array([[0.1, 0.1, 0.4], [0.1, 0.1, 0.6], [0.1, 0.1, 0.5], [8, 8, 4]]),
            0.25,
            4,
        )
        self.assertEqual(np.isfinite(a).sum(), 1)
        self.assertAlmostEqual(a[2, 2], 0.5)
        out, n = robust_stack([a, a, a, a + 3])
        self.assertEqual(n[2, 2], 3)
        self.assertAlmostEqual(out[2, 2], 0.5)
        out, n = robust_stack([a, a, a + 3, a + 3])
        self.assertFalse(np.isfinite(out).any())

    def test_shadow(self):
        t = np.linspace(-10, 10, 201)
        s = np.arange(-2.0, 2.01, 0.025)
        v = np.zeros((len(t), len(s)))
        v[:, 80] = 1
        v[:, 130] = 3
        self.assertAlmostEqual(supported(t, s, v, 0, 1)[1], 0, places=6)
        self.assertTrue(np.isnan(supported(t, s, v * 0, 0, 1)).all())

    def test_projected_edge(self):
        lines = np.zeros((1, 2, 2, 5))
        lines[0, :, :, 1] = [[-9, 10], [-6, 6]]
        fixed = correct(lines, np.array([[50, 0, -200]]), 1.5)
        np.testing.assert_allclose(spans(fixed), [[18.7, 12.0]])
        self.assertTrue(np.isnan(correct(lines, np.zeros((1, 3)), np.nan)).all())
        with self.assertRaises(ValueError):
            align({"fixed": np.tile(lines, (2, 1, 1, 1)) + np.nan})

    def test_split_texture(self):
        a = np.full((60, 80), 10, "u1")
        a[:, 40:] = 90
        response, contrast, mask = split_response(a, np.s_[:, :])
        self.assertTrue((mask[:, :40] == 0).all() and (mask[:, 40:] == 1).all())
        self.assertLess(abs(response).max(), 0.001)
        self.assertLess(abs(contrast).max(), 0.01)


if __name__ == "__main__":
    unittest.main()
