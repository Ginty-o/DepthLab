"""D37-D38 deterministic CPU tests without private captures, references or hardware."""

import csv
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
from align38 import build_ref, register
from fit29 import pyramid
from fuse38 import fuse, mode, polish, project
from graph38 import eye, move, sample, save, solve
from joint38 import fit, revisit, score, split
from links38 import check, links
from pipeline38 import tangent
from scipy.spatial.transform import Rotation
from stereo38 import match

cv2.setNumThreads(1)


class Graph(unittest.TestCase):
    def test_global_metric_loop_with_false_links(self):
        rng = np.random.default_rng(42)
        n = 16
        original = rng.uniform([-60, -70, 235], [70, 50, 375], (50, 3))
        shift = eye(n)
        phase = np.linspace(0, 1, n)
        shift[:, :3, :3] = Rotation.from_rotvec(
            phase[:, None] * [0.05, -0.02, 0.015]
        ).as_matrix()
        shift[:, :3, 3] = phase[:, None] * [1, 12, 3]
        frames = np.array([original @ d[:3, :3].T + d[:3, 3] for d in shift])
        pairs = []
        for j in range(n):
            for i in range(j):
                a = frames[i] + rng.normal(0, 0.015, original.shape)
                b = frames[j] + rng.normal(0, 0.015, original.shape)
                b[:3] += rng.uniform(-18, 18, (3, 3))
                pairs.append(np.c_[np.tile([i, j], (len(a), 1)), a, b])
        edges = np.vstack(pairs)
        # Dense graph supports the optional relaxed prior. Check the
        # conservative fit separately, including its larger endpoint bias.
        conservative = solve(n, edges, 1.0)
        self.assertLess(
            np.linalg.norm(
                move(conservative, frames[:, 0]) - original[0], axis=1
            ).max(),
            0.1,
        )
        correction = solve(n, edges, 0.3)
        corrected = move(correction, frames[:, 0])
        self.assertLess(np.linalg.norm(corrected - original[0], axis=1).max(), 0.05)
        np.testing.assert_allclose(np.linalg.det(correction[:, :3, :3]), 1, atol=1e-9)
        np.testing.assert_allclose(correction[0], np.eye(4), atol=1e-10)
        interp = sample(np.arange(n), correction, np.array([-1, 0, 3.5, n]))
        np.testing.assert_allclose(interp[[0, 1, 3]], correction[[0, 0, -1]], atol=1e-9)

    def test_flat_repeated_descriptors_cannot_trigger_revisit(self):
        pts = np.random.default_rng(3).normal(size=(12, 3)) * 40
        desc = np.ones((12, 16)) * 0.25
        self.assertIsNone(links([(pts, desc)] * 2, (0, 1)))
        line = np.arange(25)[:, None] * np.array([12, 0, 0])
        self.assertIsNone(check(line, line, 2))
        self.assertTrue(check(pts, pts + [0.2, 0.3, 1.1], 2).all())

    def test_split_whole_pairs_and_reject_missing_links(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "links.npz"
            idx = np.array(
                [(i, j) for j in range(10) for i in range(j) for _ in range(4)]
            )
            e = np.c_[idx, np.zeros((len(idx), 6))]
            np.savez(src, ids=np.arange(10), edges=e)
            ids, train, test = split(src)
            self.assertTrue(len(test) > 0)
            self.assertFalse(
                set(map(tuple, train[:, :2])) & set(map(tuple, test[:, :2]))
            )
            with self.assertRaises(ValueError):
                fit((ids, train[:3], test), (ids, train, test))
            with self.assertRaises(ValueError):
                score(ids, eye(10), (ids, train, test[:8]))
            with self.assertRaises(ValueError):
                fit((ids * 200, train, test), (ids * 200, train, test))
            for bad in [-1, 1.5, 10, float("nan")]:
                e[0, 0] = bad
                np.savez(src, ids=ids, edges=e)
                with self.assertRaises(ValueError):
                    split(src)

    def test_bad_revisits_cannot_hide_in_good_median(self):
        ids = np.arange(20)
        edges = np.zeros((100, 8))
        edges[:, 1] = np.arange(100) % 12 + 8
        good = (ids, edges, edges)
        self.assertEqual(revisit(ids, eye(20), good)[1, 3], 100)
        edges[:2, 5] = 18
        with self.assertRaises(ValueError):
            revisit(ids, eye(20), good)
        edges[:, 1] = 1
        edges[:, 5] = 0
        with self.assertRaises(ValueError):
            revisit(ids, eye(20), good)

    def test_control_rows_never_promoted(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "original.csv"
            dst = Path(tmp) / "new.csv"
            src.write_text(
                "id,status,tx,ty,tz,qx,qy,qz,qw\n1,control,,,,,,,\n2,ok,0,0,0,0,0,0,1\n3,lost,,,,,,,\n4,ok,0,0,0,0,0,0,1\n"
            )
            t = eye(2)
            t[1, 0, 3] = 2.0
            with self.assertRaises(ValueError):
                save(src, dst, np.array([2, 5]), t)
            save(src, dst, np.array([2, 4]), t)
            with dst.open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([r["tx"] for r in rows], ["", "0", "", "2"])
            with self.assertRaises(FileExistsError):
                save(src, dst, np.array([2, 4]), t)

    def test_known_stereo_and_saturation(self):
        rng = np.random.default_rng(177)
        l = rng.integers(15, 210, (1264, 1536), dtype=np.uint8)
        r = np.roll(l, -400, axis=1)
        l[:250] = 255
        frame = {"img": (l, r), "P": np.eye(4)[:3], "axes": np.eye(3)}
        z, _ = match(frame, 80.0)
        self.assertEqual(z[10:108].max(), 0)
        self.assertGreater(np.mean(abs(z[190:540, 280:680] - 264.0) < 0.15), 0.95)


class Surface(unittest.TestCase):
    def test_no_hallucinated_surface_and_no_filled_holes(self):
        depth = np.array([[0, -1, 0]] * 6 + [[1.5, -4, 1.5]] * 2, "f")
        weights = np.ones_like(depth)
        weights[:, 2] = 0
        z, n = mode(depth, weights)
        np.testing.assert_allclose(z[:2], [0, -1], atol=0.001)
        self.assertTrue(np.isnan(z[2]))
        self.assertEqual(n[0], 6)
        self.assertTrue(np.isnan(mode(depth[:3], weights[:3])[0]).all())
        grid = np.tile(np.r_[np.zeros(5), np.nan, -np.ones(5)], (8, 1))
        np.testing.assert_allclose(polish(grid, 0.1), grid, atol=0.0001, equal_nan=True)

    def test_curved_target_fractional_phase_and_outlier_views(self):
        pitch = 0.10
        n = 96
        y, x = np.indices((n, n)) * pitch + pitch / 2

        def height(x, y):
            return 0.032 * (x - 4.5) ** 2 + 0.01 * y - 0.75 - (x > 5) * 1.3

        observations = []
        for k in range(14):
            xx = x[::2, ::2] + (k % 5) * 0.036
            yy = y[::2, ::2] + (k % 7) * 0.026
            zz = height(xx, yy)
            if k < 2:
                zz -= 1.7
            observations.append(
                project(np.c_[xx.ravel() - 36, yy.ravel() - 36, zz.ravel()], pitch, n)
            )
        h, w = np.array(observations).reshape(14, 2, -1).transpose(1, 0, 2)
        z = polish(mode(h, w)[0].reshape(n, n), pitch)
        region = (abs(x - 5) > 0.35) & (x > 0.5) & (y > 0.5) & (x < 9) & (y < 9)
        self.assertLess(np.max(abs(z - height(x, y))[region]), 0.025)
        # Evaluate each shoulder 0.25 mm away from the discontinuity.
        # Missing samples at the discontinuity stay unsupported.
        self.assertTrue(np.isfinite(z[:, [47, 52]]).all())
        truth = height(x, y)
        # The curved baseline rises 0.016 mm between these two samples.
        expected = truth[:, 47] - truth[:, 52]
        self.assertLess(abs(np.median(z[:, 47] - z[:, 52] - expected)), 0.05)
        self.assertGreater(np.nanmedian(z[:, 49] - z[:, 50]), 1.1)

    def test_invalid_selection_and_insufficient_support(self):
        f = tangent([1, 2, 3, 1, 1, 0, 3, 2, 1])
        self.assertAlmostEqual(np.linalg.det(f[:3, :3]), 1)
        for normal in ([0, 0, 0], [0, 0, 1]):
            with self.assertRaises(ValueError):
                tangent([1, 1, 1, *normal, 0, 0, 1])
        with self.assertRaises(ValueError):
            fuse(None, 0.01, None)
        ref = build_ref([np.zeros((5, 3))] * 5)
        self.assertIsNone(register(np.zeros((5, 3)), list(pyramid(ref)), ref))


if __name__ == "__main__":
    unittest.main()
