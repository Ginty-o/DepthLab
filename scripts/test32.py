"""D32 / D33 regression tests. Run without scanner, calibration file or private images."""

import unittest
from dataclasses import replace

import cv2
import numpy as np
from hdr33 import fuse, normalize, recommend
from match32 import angular_map, gate
from plane32 import fit_plane
from rays32 import B, F, fit, project
from scene33 import scene, surface
from timing33 import analyze


def log(right=16):
    text = "change ms=775 offset=300 op=18 selector=8 value=650\n"
    for k in range(32):
        for i, eye in enumerate(("mono0", "mono16")):
            val = 60 if k < (16 if not i else right) else 20
            text += f"frame,{20 * k + i},{eye},{k},{k * 500},{val},0\n"
    return text


class Optics(unittest.TestCase):
    def test_project(self):
        start = {"p": np.array([0.01, -0.012, 420])}
        end = {"p": np.array([-0.05, 0.03, 319])}
        center = np.array([32, 5, 7])
        uv = np.array([[765, 640], [956, 396], [1040, 720]], float)
        moved = project(start, end, uv, center)
        np.testing.assert_allclose(project(end, start, moved, center), uv, atol=0.00001)
        d = (uv - [768, 632]) @ start["p"][:2] + 420
        np.testing.assert_allclose(
            np.stack(angular_map(end["p"], center, *uv.T, d), 1), moved, atol=0.0001
        )

    def test_centers(self):
        # Two latent centers and unrelated peaks. No user measurements.
        rng = np.random.default_rng(329)
        start = {"p": np.array([0.01, -0.012, 410.0])}
        end = {"p": np.array([-0.02, 0.015, 309.0])}
        xy = rng.uniform([650, 350], [1250, 900], size=(280, 2))
        expected = np.array([[31, -5, 7], [32, 6, 6]])
        observations = []
        for center in expected:
            uv = project(start, end, xy, center) + rng.normal(0, 0.05, xy.shape)
            observations.append(
                np.c_[xy, uv, np.full(len(xy), 0.6), np.zeros((len(xy), 2))]
            )
        clutter = observations[0].copy()
        clutter[:, 2:4] += rng.uniform(-50, 50, xy.shape)
        found = fit(start, end, np.concatenate([*observations, clutter]))
        np.testing.assert_allclose(found[np.argsort(found[:, 1])], expected, atol=0.09)

    def test_plane(self):
        im = np.random.default_rng(32).normal(60, 15, (1264, 1536)).astype("f")
        p, _ = fit_plane(im, np.roll(im, -352, axis=1))
        np.testing.assert_allclose(p, [0, 0, 352], atol=0.001)
        with self.assertRaises(ValueError):
            fit_plane(im, im * 0)

    def test_local_gate(self):
        xy = np.column_stack((np.arange(30), np.zeros(30)))
        good = np.ones(30)
        match = gate(
            np.r_[np.ones(15), np.zeros(15)],
            good,
            good,
            good * 0,
            xy,
            np.repeat([420, 700], 15),
        )
        np.testing.assert_array_equal(match, np.arange(30) < 15)
        self.assertFalse(gate(good, good, good, good, xy, good).any())

    def test_metadata(self):
        rows, events = analyze(log())
        self.assertEqual(events, [(650, 15, 16, 16)])
        self.assertEqual(rows[14]["evidence"], "transition")
        self.assertEqual(rows[18]["effective_estimate_raw"], 650)
        self.assertEqual(analyze(log(17))[0][19]["effective_estimate_raw"], "")
        with self.assertRaises(ValueError):
            analyze(log().replace("mono0,20,", "mono0,21,"))
        with self.assertRaises(ValueError):
            analyze(log().replace("mono0,20,10000", "mono0,20,10042"))

    def test_scheduler(self):
        black = np.zeros((12, 12), "u1")
        sat = black + 255
        self.assertEqual(recommend([sat, black], 2000), [2000] * 4)
        self.assertEqual(
            recommend([sat, black], 2000, 0, True), [650, 2000, 4000, 2000]
        )
        self.assertEqual(recommend([black, black], 2000, 0, True), [4000, 2000] * 2)
        self.assertEqual(recommend([sat, sat], 2000, 0, True), [650, 2000] * 2)
        self.assertEqual(recommend([sat, black], 2000, 2, True), [650] * 4)
        for im in [black, sat, black + 50]:
            self.assertFalse(normalize(im, 2000)[:, :, 1].any())

    def test_fusion(self):
        rng = np.random.default_rng(34)
        noise = rng.normal(size=(2, 1264, 1536)).astype("f")
        for v in noise:
            v[:] = cv2.GaussianBlur(v, (9, 9), 1.3)
            v *= 0.65 / v.std()
        rig = (
            np.array([0, 0, B * F / 315]),
            np.array([[32, 5, 7], [32, -5, 7]]),
            noise,
        )
        imgs = [scene(rig, i, [650, 2000, 4000, 2000][i % 4]) for i in range(12)]
        y, x = np.mgrid[-10:10:0.25, -24:24:0.25].astype("f")
        z0 = np.where(surface(x, y), -1.35, 0)

        def depth(frames):
            return fuse(frames, x, y, np.arange(-2.1, 0.81, 0.1), None)[0]

        z = depth(imgs)
        self.assertGreater(np.isfinite(z).mean(), 0.9)
        self.assertLess(np.nanmedian(abs(z - z0)), 0.05)
        shifted = depth([replace(i, pose=imgs[0].pose) for i in imgs])
        self.assertGreater(np.nanmedian(abs(shifted - z0)), 0.5)
        self.assertFalse(
            np.isfinite(depth([replace(i, valid=False) for i in imgs])).any()
        )
        with self.assertRaises(ValueError):
            depth([imgs[0], imgs[0]])
        with self.assertRaises(ValueError):
            depth([replace(imgs[0], raw=99)])
        with self.assertRaises(ValueError):
            depth([replace(imgs[0], pose=np.zeros((2, 3)))])


if __name__ == "__main__":
    cv2.setNumThreads(1)
    unittest.main()
