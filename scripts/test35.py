"""Hardware-free D35 regression and negative controls. No personal data needed."""

import unittest

import cv2
import numpy as np
from contrast35 import classify
from drift35 import sample, update
from finish35 import combine, inside
from learn35 import fit, predict, scenario
from light35 import tiles
from peaks35 import peaks
from precision35 import denoise
from sampling35 import blur, kernel, phases, simulated
from scipy.special import ndtr
from sheets35 import consensus, separate
from silhouette35 import boundary, gap, intersect, line, peak, rays
from walls35 import disks, tangent
from wide35 import balance, origins


class Geometry(unittest.TestCase):
    def test_labels(self):
        labels = classify(
            np.array([0.0, 0.06, 0.55, 0.60, 0.61, 0.2]),
            np.array([1, 0, 0, 1, 1, 1], bool),
            np.ones(6, bool),
            np.array([0, 0, 0, 1, 0, 0], bool),
            np.array([0, 0, 0, 0, 1, 0], bool),
        )
        np.testing.assert_array_equal(labels, [1, 2, 3, 0, 4, 0])

    def test_fractional_edges(self):
        u = np.arange(35)
        exact = np.array([6.14, 22.44, 18.96])
        x, _ = peak(100 - (u[None] - exact[:, None]) ** 2)
        np.testing.assert_allclose(x, exact, atol=0.001)
        y, x = np.indices((720, 860))
        im = 80 - 60 * ndtr((x - 62.43 - 0.013 * (y - 415)) / 2.4)
        f = line(im, (0, 28, 110, -1, 170, 660))
        self.assertLess(abs(f[0] + 28 - 6.243), 0.01)
        self.assertTrue(np.isnan(line(im * 0, (0, 28, 110, -1, 170, 660))).all())

    def test_rays(self):
        # Independent projections of two known edges 56.35 mm apart.
        cam = np.zeros((48, 3))
        cam[:, 0] = np.linspace(-80, 90, len(cam))
        cam[:, 2] = -290
        dims = []
        for c, d in [(-25.10, 1.9), (31.25, 3.1)]:
            plane = np.array([0, 0, 5.0])
            projected = (285 * c + cam[:, 0] * d) / (285 + d)
            obs = np.c_[projected, np.zeros(len(cam))]
            k = rays(cam, obs, 0, plane)
            projected[::13] += 1.2
            (edge, depth), _ = intersect(k, projected)
            dims.append(np.array([edge, 0]))
            self.assertLess(abs(depth - d), 0.04)
        self.assertLess(abs(gap(*dims, plane, 0) - 56.35), 0.02)
        self.assertIsNone(intersect(k * 0.01, projected))

    def test_edge_disagreement(self):
        k = np.linspace(-0.2, 0.15, 36)[:, None] + np.array([0.0, 0.31])
        x = 6.0 + 1.8 * k
        np.testing.assert_allclose(boundary(k, x), [6, 1.8])
        x[:, 1] += 0.27
        self.assertIsNone(boundary(k, x))

    def test_walls(self):
        rng = np.random.default_rng(3504)
        q = rng.uniform(-0.4, 0.4, (2, 480, 3))
        q[0, :, 0] *= 0.02
        q[1, :, 2] *= 0.02
        idx = np.tile(np.arange(480) % 5, (2, 1))
        cams = np.tile([-40.0, 0.0, -50.0], (5, 1))
        p, n, ok = tangent(q, idx, cams)
        np.testing.assert_array_equal(ok, [True, False])
        self.assertFalse(tangent(q, idx * 0, cams)[2].any())
        v, f = disks(p[ok], n[ok], q[ok])
        self.assertEqual(len(f), 4)
        self.assertLess(abs(v[:, 0]).max(), 0.005)
        self.assertFalse(len(disks(p[ok], n[ok], q[ok] * 0.1)[1]))

    def test_camera_clipping(self):
        pair = [np.ones((1264, 1536, 2), "f")] * 2
        p = np.eye(3, 4)[None]
        with self.assertRaisesRegex(ValueError, "outside common"):
            sample([pair], p, np.array([[200.0, 0.0, 300.0]]))
        values, j = sample([pair], p, np.array([[50.0, 0.0, 300.0]]))
        self.assertEqual(j.shape, (1, 2, 3))
        np.testing.assert_array_equal(values, 1)

    def test_modes(self):
        h = np.array([1, 1.01, 0.99, 3.5, 3.51])[:, None, None]
        w = np.ones_like(h)
        a, m, _ = consensus(h, w, h[0])
        b, q = separate(h, w, a)
        self.assertGreater(m.item(), q.item())
        self.assertLess(abs(a.item() - 1), 0.005)
        self.assertLess(abs(b.item() - 3.505), 0.005)

    def test_global_alignment(self):
        rng = np.random.default_rng(35)
        J = rng.normal(0, 0.1, (5, 1200, 3))
        J[:, :, 0] *= 30
        expected = np.array([0.001, 0.08, -0.04])
        a = np.zeros(J.shape[:2])
        a[1] = J[1] @ expected
        estimated = update(a, J, np.ones(len(a)))
        self.assertLess(np.linalg.norm(estimated[1] + expected), 0.04)
        p = np.repeat(np.eye(3, 4)[None], 5, axis=0)
        p[:, :, 3] = np.c_[np.arange(5) * 25, np.zeros(5), np.ones(5) * 300]
        centers = origins(p)
        np.testing.assert_allclose(centers[:, 0], -p[:, :, 3])
        np.testing.assert_allclose(balance(centers[:, 0, 0]), 1.0)

    def test_projection_tiles(self):
        np.testing.assert_allclose(tiles(np.full((80, 120), 17.0)), 17.0, atol=1e-5)

    def test_finite_aperture(self):
        k = kernel(0.18)
        self.assertAlmostEqual(float(k.sum()), 1.0, places=5)
        np.testing.assert_allclose(k, k[::-1])
        impulse = np.zeros((50, 50), "f")
        impulse[25, 25] = 1
        self.assertAlmostEqual(float(blur(impulse, k).sum()), 1.0, places=5)
        obs = np.ones((4, 12, 12))
        np.testing.assert_array_equal(phases(obs, obs).sum(0), 1)
        for s in (0.14, 0.18, 0.26):
            a, b = simulated(s)
            self.assertTrue((b < a).all())
            self.assertLess(b[1], 0.05)

    def test_scores(self):
        z = np.arange(54, dtype="f") * 0.16 - 1.8
        s = np.maximum(0.94 - (z - 1.02) ** 2, 0.57 - (z - 3.44) ** 2)
        p = peaks(s[:, None], np.ones((54, 1)), z)
        np.testing.assert_allclose(p[:, 0, 0], [1.02, 3.44], atol=0.001)
        self.assertLess(p[1, 2, 0], 0)
        rng = np.random.default_rng(351)
        w = fit(*scenario(35, 4000))
        features, truth = scenario(350, 2000, True)
        score = predict(features, w)
        self.assertTrue(np.isfinite(score).all())
        errors = abs(features[0] - truth)
        self.assertLess(
            np.median(errors[score > np.median(score)]),
            np.median(errors[rng.permutation(len(score))]),
        )

    def test_no_hidden_fill(self):
        z = np.zeros((32, 32), "f")
        z[:, 15:] = 1
        z[8:10, 8:10] = np.nan
        z[14:18, 14:16] = np.nan
        a = denoise(z)
        np.testing.assert_allclose(a, z, equal_nan=True)
        h, added, changed = combine(z, z, z + 2.0)
        self.assertFalse((added | changed).any())
        np.testing.assert_allclose(h, z, equal_nan=True)
        v, m = inside(z)
        self.assertTrue(m[8, 8])
        self.assertTrue(np.isnan(v[15, 15]))

    def test_fine_detail(self):
        _, x = np.indices((100, 160), dtype="f")
        truth = 0.15 * (abs(x - 60) < 3.1)
        noise = np.random.default_rng(215).normal(0, 0.023, x.shape)
        noisy = (truth + noise).astype("f")
        h = denoise(noisy)
        self.assertLess(np.std(h[:, :40]), np.std(noisy[:, :40]))
        self.assertLess(abs(np.median(h[:, 58:63]) - 0.15), 0.02)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    unittest.main()
