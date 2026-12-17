"""Hardware-free geometry, evidence and negative controls for D36."""

import unittest
from dataclasses import replace

import cv2
import numpy as np
from bench36 import describe, observation
from cloud36 import reconstruct
from controls36 import audit, ms
from direct36 import adjust
from flat36 import evaluate, pose
from fusion36 import evidence, integrate
from neural36 import fit, predict
from normals36 import align, reference, rigid
from preserve36 import preserve
from rays32 import B, F
from repeat36 import fuse, local_maps
from scene36 import BOUNDS, CENTERS, box, render
from stereo36 import aggregate, match, normal, refine
from visibility36 import occluded, roundtrip
from volume36 import ORIGIN, PITCH, clean, field, modes, splat


class MatchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = render(927, 260, 0.12)
        cls.m = match(cls.scene.pair, 0, BOUNDS)

    def test_pair_geometry(self):
        im = self.m
        q = im.points()
        np.testing.assert_allclose(
            (q[..., 0] - B) * F / q[..., 2], im.other(), atol=0.00014
        )
        p = self.scene.pair.pose
        h = -(q - p[:, 3]) @ p[:, 2]
        np.testing.assert_allclose(h, im.h, atol=0.0001)
        self.assertTrue((im.delta != 0).any())
        self.assertTrue((im.narrow > 0.1).any())
        with self.assertRaises(ValueError):
            roundtrip(im, im)
        with self.assertRaises(ValueError):
            match(self.scene.pair, 2, BOUNDS)

    def test_empty(self):
        pair = self.scene.pair
        for value in (0, 255):
            blank = tuple(np.full_like(x, value) for x in pair.images)
            r = reconstruct(replace(pair, images=blank), CENTERS, BOUNDS)
            self.assertEqual(len(r["xyz"]), 0)

    def test_support(self):
        X, y, s, m, w = observation(self.scene)
        self.assertTrue((s[:, 2] <= s[:, 1]).all() and (s[:, 1] <= s[:, 0]).all())
        self.assertTrue(np.isfinite(X).all() and np.isfinite(y).all())
        self.assertTrue(np.all((w[s[:, 2]] > 0) & (w[s[:, 2]] <= 1)))
        self.assertGreater(s[:, 2].mean(), 0.35)
        self.assertGreater(m[:, 0].sum(), 0)
        self.assertGreater(m[:, 1].sum(), 0)
        self.assertGreater(m[:, 2].sum(), 0)
        # Simulated unsampled irradiance can exceed the glare threshold while
        # noise lowers a pixel below it. Gate on actual sensor counts.
        im = self.scene.pair.images[0]
        ix = tuple(
            np.rint(q + c).astype(int)
            for q, c in [
                (self.m.y, self.m.principal[1]),
                (self.m.x, self.m.principal[0]),
            ]
        )
        self.assertTrue(np.any(im[ix] >= 248))
        self.assertFalse(np.any(self.m.valid & (im[ix] >= 248)))
        self.assertEqual(X.shape[1], 10)

    def test_tilt(self):
        y, x = np.indices((32, 38), dtype="f")
        h = 0.03 * x - 0.08 * y
        for g, v in zip(normal(h, np.ones_like(h)), [0.03, -0.08], strict=True):
            np.testing.assert_allclose(g[5:-5, 5:-5], v, atol=1e-6)
        x = np.arange(-1, 2)
        self.assertAlmostEqual(refine(*(-((x - 0.34) ** 2)))[0], 0.34)

    def test_coplanar(self):
        X = np.full((96, 84), 3.0, "f")
        X[:, 40:] = 0.03
        z = aggregate(X, np.ones_like(X), np.ones_like(X, bool))
        # The kernel may perturb a shoulder (<10 microns), but the jump
        # itself must be preserved and must not be bridged.
        np.testing.assert_allclose(z, X, atol=0.01)
        np.testing.assert_allclose(z[:, 39:41], X[:, 39:41], atol=0.00001)
        x, y = np.indices((100, 100), dtype="f")
        err, hold = evaluate(np.dstack([x, y, 0.03 * x + 0.05 * y]), x >= 0)
        self.assertLess(err[hold].max(), 0.0001)
        p = pose(np.array([0.015, -0.01, 350]))
        np.testing.assert_allclose(p[:, :3].T @ p[:, :3], np.eye(3), atol=0.00001)
        self.assertAlmostEqual(
            F * B / p[2, 3], 350 + 0.015 * F * p[0, 3] / p[2, 3], places=3
        )

    def test_occlusion(self):
        p = np.array([[[0, 0, 200], [0, 0, 201], [4, 0, 203]]], "f")
        v = np.array([[True, False, True]])
        np.testing.assert_array_equal(occluded(p, v, [0, 0, 0]), [[False, True, False]])
        self.assertFalse(occluded(p, ~v, [0, 0, 0]).any())
        with self.assertRaises(ValueError):
            occluded(p, v, [0, 0, 250])
        d, _ = box(
            np.zeros(3), np.array([[1, 0, 0], [-1, 0, 0]]), [2, -1, -1], [4, 1, 1]
        )
        np.testing.assert_array_equal(d, [2, np.inf])


class Reconstruction(unittest.TestCase):
    def test_preserve(self):
        z = np.ones((60, 60), "f")
        z[:, 30:] += 0.5
        raw = z + 0.10
        z[14:22, 13:21] = np.nan
        result = preserve(z, raw, z)
        np.testing.assert_array_equal(np.isnan(result), np.isnan(z))
        np.testing.assert_array_equal(result[:, 27:32], z[:, 27:32])
        self.assertGreater(result[40, 45], z[40, 45])
        self.assertLess(np.nanmax(abs(result - z)), 0.045)

    def test_pose(self):
        t = rigid(np.array([0.01, 0.02, 0, 0.1, 0.2, 0.3]))
        self.assertAlmostEqual(np.linalg.det(t[:3, :3]), 1)
        ref = reference(np.zeros((720, 720), "f"))
        y, x = np.indices((90, 90), dtype="f") * 0.65 - 27
        pts = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, 0.12)])
        t, s = align(pts, ref)
        self.assertTrue(s[-1])
        self.assertAlmostEqual(t[2, 3], -0.12, places=3)
        np.testing.assert_equal(align(pts[:10], ref)[0], np.eye(4))
        np.testing.assert_equal(align(pts + [0, 0, 4], ref)[0], np.eye(4))

    def test_modes(self):
        v = np.zeros((30, 26, 26), "f")
        v[5] = 5
        v[17] = 3
        z = modes(v)
        np.testing.assert_allclose(
            z[:, 0, 10, 10], ORIGIN[2] + PITCH * np.array([5, 17]), atol=0.0001
        )
        r = np.zeros((3, *v.shape), "f")
        r[2] = -v
        f, m = field(v, r, v)
        self.assertTrue(m[5, 13, 13])
        self.assertLess(f[4, 13, 13] * f[6, 13, 13], 0)
        v[:] = 0
        self.assertFalse(np.isfinite(modes(v)[:, 0]).any())

    def test_splat(self):
        p = np.array([[1, 1, 1], [1, 1, 1], [100, 100, 100]]) * PITCH + ORIGIN
        i, w = splat(p, np.array([0.45, 0.9, 0.95]), (5, 5, 5))
        np.testing.assert_array_equal(i, [31])
        self.assertAlmostEqual(w[0], 0.9)
        self.assertEqual(len(splat(p, w[0] * np.zeros(3), (5, 5, 5))[0]), 0)

    def test_serialized_mesh(self):
        points = np.array([[0.0, 0, 0], [0, 1, 0], [1, 0, 0], [1e-7, 0, 0]])
        v, t = clean(points, np.array([[0, 1, 2], [0, 1, 3]]), np.eye(4))
        self.assertEqual(t.shape, (1, 3))
        self.assertEqual(len(v), 3)

    def test_evidence_policy(self):
        block = np.zeros((4, 2, 2, 8, 8), "f")
        block[2:, 0, 1] = 1
        z, n = evidence({"modes": block[2], "blocks": block})
        self.assertEqual(n.max(), 1)
        self.assertTrue(np.isfinite(z).all())
        prior = np.full_like(z, np.nan)
        a, add, c = integrate(prior, z, z, prior, True)
        self.assertFalse(add.any() or c.any())
        self.assertFalse(np.isfinite(a).any())
        block[1, 0, 1] = 1
        _, n = evidence({"modes": block[2], "blocks": block})
        self.assertEqual(n.min(), 2)
        self.assertFalse(integrate(prior, z, z + 0.4, z)[1].any())
        added = integrate(prior, z, z, z, True)[1]
        self.assertTrue(added[1:-1, 1:-1].all())
        self.assertEqual(
            added.sum(), added.size - 4
        )  # corners have only four neighbours including self
        self.assertFalse(integrate(z + 0.5, z, z, z)[2].any())

    def test_correction(self):
        v = np.ones((12, 16), "f")
        v[7] = np.nan
        step = adjust(v, np.ones((3, 12, 16), "f") * 50)
        self.assertLessEqual(float(abs(step).max()), 0.090001)
        self.assertEqual(abs(step[7]).max(), 0)
        p = np.full_like(v, np.nan)
        self.assertFalse(fuse(p, v)[1].any())
        y, x = np.indices(v.shape, dtype="f") * 0.14
        h, _ = local_maps(np.empty((0, 4), "f"), (x, y))
        self.assertFalse(np.isfinite(h).any())


class Evidence(unittest.TestCase):
    def test_counts(self):
        report = describe(
            np.array([0.01, 1, 0.02, 0.03]), np.array([True, True, False, False])
        )
        self.assertEqual(report[0], 0.5)
        self.assertEqual(report[1], 0.25)

    def test_model(self):
        X = np.random.default_rng(36).normal(size=(512, 10)).astype("f")
        y = X[:, 0] * 0.12
        net = fit(X, y, epochs=3)
        score, d = predict(net, X)
        np.testing.assert_array_equal(score, predict(fit(X, y, 3), X)[0])
        self.assertTrue(((score >= 0) & (score <= 1) & (abs(d) <= 0.09001)).all())
        with self.assertRaises(ValueError):
            fit(X, np.full_like(y, np.nan))

    def test_archive(self):
        start = "2026-12-16 00:07:01.102 setProperty start cmd:  "
        pre = start + '"CameraExposure" QVariant(qlonglong, 0) QVariant(qlonglong, 500)'
        req = start + '"SpeckleLuminance" QVariant(qlonglong, 400)'
        tx = 'HID Senddata "30031023070190"'
        rx = 'rev hid mes success,data= "03102306"'
        end = "setProperty finish errCode:  0"
        row = audit([pre, req, tx, rx, end])[0]
        self.assertTrue(all(row[4:]))
        self.assertEqual((row[2][1], row[1]), (500, 400))
        self.assertEqual(ms(row[0]), 421102)
        self.assertFalse(audit([req, tx, pre, rx, end])[0][5])
        self.assertFalse(audit([req, rx, tx, end])[0][5])
        self.assertFalse(audit([req, tx.replace("0190", "0191"), rx, end])[0][4])


if __name__ == "__main__":
    cv2.setNumThreads(1)
    unittest.main()
