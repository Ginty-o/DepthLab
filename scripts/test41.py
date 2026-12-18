"""No camera access. Synthetic exposure, rigid registration and mesh checks."""

import struct
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from compare41 import local, stl
from exposure41 import blend, response


class FixedRig(unittest.TestCase):
    def test_offset_vs_pattern(self):
        x = np.indices((48, 48)).sum(0) % 2
        fields = np.stack([28 + 40 * x, 38 + 40 * x, 50 + 40 * x])
        result = response(fields)
        np.testing.assert_allclose(result[:, 0], [-10, 0, 12], atol=0.001)
        np.testing.assert_allclose(result[:, 1], 1, atol=0.001)
        with self.assertRaises(ValueError):
            response(fields * 0 + 255)

    def test_missing_and_mixed_surfaces(self):
        z = np.array(
            [[2, 2, 2, 2, 2], [2.1, 0, 0, 2.5, 2.1], [9, np.nan, 2.08, 1.5, 2.2]]
        )
        w = np.array([[0.1, 1, 1, 1, 1], [0.1, 1, 0, 1, 1], [1, 1, 1, 1, 0]])
        np.testing.assert_allclose(blend(z, w), [2.05, 0, 2.04, 0, 2.05])

    def test_register_without_rescaling(self):
        a, b = np.mgrid[-25:26, -20:21]
        xyz = np.c_[a.ravel(), b.ravel(), np.zeros(a.size)]
        top = xyz[(abs(xyz[:, 0]) <= 14) & (abs(xyz[:, 1]) <= 10)].copy()
        top[:, 2] = -1.7
        data = np.vstack((xyz, top)) + [55, -7, 300]
        result = local(data)[len(xyz) :]
        np.testing.assert_allclose(np.ptp(result, axis=0), [28, 20, 0], atol=1e-4)
        np.testing.assert_allclose(result[:, 2], -1.7, atol=1e-4)

    def test_bad_stl(self):
        with TemporaryDirectory() as d:
            p = Path(d) / "test.stl"
            p.write_bytes(bytes(80) + struct.pack("<I", 1) + bytes(49))
            with self.assertRaises(ValueError):
                stl(p)
            p.write_bytes(
                bytes(80)
                + struct.pack("<I", 1)
                + struct.pack("<12fH", 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0)
            )
            v, f = stl(p)
            self.assertEqual(len(v), 3)
            np.testing.assert_array_equal(v[f[0]], [[0, 0, 0], [1, 0, 0], [0, 1, 0]])


if __name__ == "__main__":
    unittest.main()
