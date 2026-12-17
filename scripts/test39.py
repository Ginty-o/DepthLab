"""Deterministic visual-inertial and stereo controls. No sensor or local rig required."""

import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
from bench39 import run
from bundle39 import adjustment, filtered, tracks
from graph38 import eye, residual
from gyro39 import integrate, motion
from maps40 import native
from scipy.spatial.transform import Rotation
from stereo39 import choose, refine
from verify39 import gate


class Checks(unittest.TestCase):
    def test_spin_and_missing_interval(self):
        times = np.arange(55) * 12
        rate = np.tile([0.23, -0.13, 0.08], (55, 1))
        edges = np.array([1, 152, 407, 624])
        rot, good = integrate(times, rate, edges)
        self.assertTrue(good.all())
        np.testing.assert_allclose(
            rot.as_rotvec(), np.diff(edges)[:, None] * rate[0] / 1e4, atol=1e-12
        )
        _, good = integrate(np.delete(times, 25), rate[:-1], edges)
        self.assertEqual(good.tolist(), [True, False, True])
        for invalid in [np.array([-1, 0]), edges[::-1], np.array([2, 700])]:
            with self.assertRaises(ValueError):
                integrate(times, rate, invalid)

    def test_gyro_axes_bias_and_sign(self):
        t = np.arange(21) * 2500
        rate = np.array([0.19, 0.14, -0.21])
        bias = np.array([0.005, -0.003, 0.002])
        w = (rate + bias)[[1, 0, 2]] * [1, -1, 1] / 0.00013335648
        ticks = np.arange(0, t[-1] + 12, 12)
        pose = Rotation.from_rotvec(t[:, None] / 1e4 * rate).as_quat()
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "motion.csv"
            trace = Path(d) / "pose.csv"
            np.savetxt(
                path,
                np.c_[ticks, np.zeros((len(ticks), 3)), np.tile(w, (len(ticks), 1))],
                delimiter=",",
                header="synthetic",
            )
            trace.write_text(
                "id,tick,status,tx,ty,tz,qx,qy,qz,qw\n"
                + "".join(
                    f"{k},{tick},ok,0,0,0," + ",".join(map(str, q)) + "\n"
                    for k, (tick, q) in enumerate(zip(t, pose, strict=True))
                )
            )
            _, _, good, observed = motion(path, trace, np.arange(len(t)), eye(len(t)))
            self.assertTrue(good.all())
            # First-order bias from orientation residuals. The axes rotate
            # slightly within each interval. Budget 0.075 mrad per 250 ms.
            self.assertLess(np.linalg.norm(observed - bias) * 0.25, 7.5e-5)

    def test_conflict_needs_training_consensus_and_depth(self):
        # A corrected single-view offset appears on many edges. One false
        # revisit has a plausible depth ratio but no other agreeing endpoints.
        pairs = [[0, i] for i in range(1, 10)] + [[1, 2], [3, 4], [2, 3]]
        stats = np.array([[i, j, 125, 0.9, 8.0] for i, j in pairs])
        stats[-2, 3] = 0.1
        stats[-2:, 4] = 0
        links = np.zeros((len(pairs), 8))
        links[:, :2] = pairs
        links[:-2, 2] = 8
        spans = np.arange(len(pairs) + 1)
        good = gate(stats, links, eye(10), spans)
        self.assertEqual(good.tolist(), [True] * 9 + [False, False, True])
        self.assertFalse(gate(stats[:5], links[:5], eye(10), spans[:6]).any())

    def test_foreign_verification(self):
        with tempfile.TemporaryDirectory() as d:
            a = Path(d) / "a.npz"
            b = Path(d) / "b.npz"
            np.savez(a, ids=[1, 2], edges=np.zeros((1, 8)))
            np.savez(b, ids=[1, 2], keep=np.ones(1, bool), digest="different")
            with self.assertRaises(ValueError):
                filtered(a, b)

    def test_discard_ambiguous_landmark(self):
        v, _ = tracks(np.array([[0, 1, 1, 2, 3, 5, 6, 7], [0, 1, 1, 2, 4, 5, 6, 7]]))
        self.assertEqual(len(v), 0)

    def test_joint_fit(self):
        rng = np.random.default_rng(39)
        n = 15
        cloud = rng.normal(size=(75, 3)) * [60, 60, 20] + [0, 0, 300]
        delta = np.linspace(0, 1, n)
        v = (
            cloud[None, :, :]
            + delta[:, None, None] * np.array([1, -0.7, 0.2])
            + rng.normal(scale=0.008, size=(n, len(cloud), 3))
        )
        links = np.vstack(
            [
                np.c_[
                    np.full(len(cloud), k), np.full(len(cloud), k + 1), v[k], v[k + 1]
                ]
                for k in range(n - 1)
            ]
        )
        init = eye(n)
        r = init[:, :3, :3]
        solved = adjustment(
            init, [links, links], (r, r[:-1], np.ones(n - 1, bool), np.zeros(3))
        )
        np.testing.assert_allclose(np.linalg.det(solved[:, :3, :3]), 1, atol=1e-8)
        np.testing.assert_allclose(solved[0], np.eye(4))
        self.assertLess(
            np.linalg.norm(residual(solved, links)),
            0.53 * np.linalg.norm(residual(init, links)),
        )

    def test_no_color_only_relief_or_unmatched_points(self):
        a = np.full((12, 28), 7.0, "f")
        x, n = choose(a, a + 0.2, a, np.ones_like(a))
        self.assertTrue((x[:, 12:] == 7).all())
        self.assertFalse(n.any())
        d, _ = choose(a, a, np.zeros_like(a), 1.0)
        self.assertFalse(d.any())
        self.assertFalse(
            native(
                np.zeros((64, 80, 2), "u1").transpose(2, 0, 1),
                96.0,
                np.zeros((32, 40), "f"),
            ).any()
        )

    def test_fractional_shift(self):
        rng = np.random.default_rng(20)
        a = cv2.GaussianBlur(rng.uniform(20, 200, (96, 180)).astype("f"), (5, 5), 0.85)
        y, x = np.indices(a.shape, dtype="f")
        b = cv2.remap(a, x + 9.32, y, cv2.INTER_CUBIC).clip(0, 255)
        d, valid = refine(a, b, np.full_like(a, 9.0), np.zeros_like(a, bool))
        self.assertGreater(valid.mean(), 0.65)
        self.assertLess(np.median(abs(d[valid] - 9.32)), 0.16)
        _, valid = refine(a, b, np.zeros_like(a), np.zeros_like(a, bool))
        self.assertFalse(valid.any())

    def test_native_search_across_tile_seams(self):
        rng = np.random.default_rng(4)
        left = rng.uniform(10, 238, (480, 960)).astype("u1")
        right = np.roll(left, -400, axis=1)
        right[:, -400:] = 0
        seed = np.full((240, 480), 316.8, "f")
        pair = np.stack([left, right])
        d = native(pair, 96.0, seed)
        for strip in [d[157:164, 450:915], d[5:-5, 573:580], d[5:-5, 765:772]]:
            self.assertGreater((abs(strip - 316.8) < 0.1).mean(), 0.99)
        seed[:, 286:291] = 0
        d = native(pair, 96.0, seed)
        self.assertFalse(d[:, 572:582].any())

    def test_unsupported_take_fails_before_child_process(self):
        from pipeline40 import run as finish

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            trace = root / "poses.csv"
            for rows in ["1\n2\n", "1\n" * 7201]:
                trace.write_text("take\n" + rows)
                with self.assertRaisesRegex(ValueError, "one take"):
                    finish(root / "missing.dlfr", trace, root, root / "absent.exe")

    def test_ridge_transfer(self):
        a = run(2)
        self.assertTrue(np.isfinite(a).all())
        self.assertGreater(np.median(a[:, 1, -1]), 0.87)
        self.assertLess(np.median(a[:, 1, 0]), 0.4)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    unittest.main()
