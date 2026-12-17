"""Synthetic checks for the continuous PCB replay. No local recordings required."""

import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np
from compare151 import compare
from patch151 import combine, fusion, project
from register151 import level
from support151 import views, votes
from visibility151 import retain, tally


class TestSupport(unittest.TestCase):
    def test_distinct_frames_and_negative_grid_boundary(self):
        a = np.array([[-1.5, 0, 90], [-1.8, 0, 90], [1.49, 0, 90]], "f")
        b = np.array([[-2.0, 0, 90], [1.5, 0, 90]], "f")
        r = votes([(1, 2, a), (2, 3, b)])
        self.assertEqual(r["observations"], 5)
        np.testing.assert_array_equal(r["count"], [2, 1, 1])
        np.testing.assert_array_equal(r["xyz"][0], b[0])

    def test_terminator_required(self):
        with tempfile.TemporaryDirectory() as folder:
            src = Path(folder) / "samples.bin"
            blob = b"DLCOVER1" + struct.pack("<IIIfff", 1, 2, 1, 0.0, 1.0, 2.0)
            for end in [b"", bytes(11), bytes(13)]:
                src.write_bytes(blob + end)
                with self.assertRaises(ValueError):
                    list(views(src))
            src.write_bytes(blob + bytes(12))
            self.assertEqual(len(list(views(src))), 1)

    def test_hidden_points_are_different_from_empty_space(self):
        count = np.array([10, 10, 10, 2, 1, 6])
        seen = np.array([10, 10, 10, 7, 7, 4])
        far = np.array([9, 0, 0, 0, 0, 4])
        same = np.array([1, 0, 9, 6, 7, 0])
        np.testing.assert_array_equal(
            retain(count, seen, far, same), [False, True, True, True, False, True]
        )

    def test_nearest_competing_depth_and_timing(self):
        stats = {
            "xyz": np.array(
                [[0.0, 0, 140], [0.0, 0, 230], [0.0, 0, 300], [0.0, 0, 140]]
            ),
            "end": np.array([20, 20, 20, 1]),
        }
        records = [
            (0, 0, np.zeros((1, 3))),
            (1, 10, np.array([[0.0, 0, 310], [0.0, 0, 231]])),
        ]
        seen, behind, front, agree = tally(records, {(1, 10): np.eye(4)}, stats)
        np.testing.assert_array_equal(seen, [1, 1, 1, 0])
        np.testing.assert_array_equal(behind, [1, 0, 0, 0])
        np.testing.assert_array_equal(front, [0, 0, 1, 0])
        np.testing.assert_array_equal(agree, [0, 1, 0, 0])


class TestPatch(unittest.TestCase):
    def test_unsupported_and_bimodal(self):
        a = np.full((10, 41, 2), np.nan, dtype="f")
        a[:3, 0, 0] = 0
        a[:, 40, 1] = -2
        a[:4, 40, 1] = 1
        for method in (combine, fusion):
            out = method(a)
            self.assertEqual(np.isfinite(out).sum(), 1)
            self.assertAlmostEqual(out[40, 1], -2, places=4)

    def test_boundary_and_bad_coordinates(self):
        v = np.array([[37, 1, -0.1], [0, -40, 0], [1, 1, -9]], "f")
        self.assertFalse(np.isfinite(project(v, True)).any())
        v[0, 0] = np.inf
        with self.assertRaises(ValueError):
            project(v, False)

    def test_rigid_surface_level(self):
        y, x = np.mgrid[-30:31, -30:31].reshape(2, -1)
        c = np.stack((x, y, 0.05 * x - 0.1 * y + 0.4), 1)
        t = level(c)
        self.assertAlmostEqual(np.linalg.det(t[:3, :3]), 1)
        self.assertLess(abs(c @ t[2, :3] + t[2, 3]).max(), 1e-6)

    def test_projection_compares_only_shared_cells(self):
        a = np.full((720, 720), np.nan)
        b = a.copy()
        a[5, 5] = 0
        a[0, 1] = 0
        b[5, 5] = -0.2
        n, scores = compare([a, b])
        self.assertEqual(n, 1)
        self.assertAlmostEqual(scores[1, 1], 0.2)
        with self.assertRaises(ValueError):
            compare([a, np.flip(b)])


if __name__ == "__main__":
    unittest.main()
