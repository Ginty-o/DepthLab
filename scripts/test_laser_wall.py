"""Offline checks for E196. Synthetic data only."""

import struct
import unittest

import laser_records as records
import numpy as np
from laser_wall import candidates, fit, repeat, supported_stripes, triangulate, unique


def pair(n, step=0, disparity=42.65):
    rng = np.random.default_rng(196)
    xs = (
        325 + np.arange(n) * step
        if step
        else np.sort(rng.choice(np.arange(310, 1190, 9), size=n, replace=False))
    )
    xy = np.array([(x, y) for y in range(210, 1000, 3) for x in xs], float)
    d = (
        disparity + 0.002 * (xy[:, 0] - 768) + 0.001 * (xy[:, 1] - 632)
        if not step
        else disparity
    )
    other = xy.copy()
    other[:, 0] -= d
    if not step:
        other[:, 0] += rng.normal(0, 0.1, len(other))
        other = other[rng.random(len(other)) > 0.20]
    return candidates(xy, other)


class TestLines(unittest.TestCase):
    def test_no_distance_prior(self):
        fb = 127665.6
        for z in [1520, 3011, 4270]:
            a = pair(17, disparity=fb / z)
            plane, ids, _ = fit(a)
            self.assertLess(abs(fb / plane[2] - z), 1.5)
            self.assertGreater(len(ids), 3000)
            p = triangulate(a, ids, fb)
            self.assertGreater(np.std(p @ plane - fb), 1)  # no snapping

    def test_adjacency_alias(self):
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            fit(pair(17, step=33))

    def test_duplicate_and_empty(self):
        p = np.array([[518, 510], [519, 610], [520, 720]], float)
        a = candidates(p, np.array([[478, 510], [478.2, 510], [479, 610]], float))
        self.assertEqual(unique(a, [0, 0, 40], 0.65).tolist(), [2])
        with self.assertRaises(ValueError):
            fit(a)
        with self.assertRaises(ValueError):
            candidates(p, p + 3)

    def test_repeats_and_fragments(self):
        xyz = np.c_[np.zeros(400), np.arange(400), np.full(400, 1320.0)]
        other = xyz + [20, 0, 0]
        result = repeat([xyz, xyz, xyz, other, other])
        self.assertTrue(np.array_equal(xyz, result))
        with self.assertRaises(ValueError):
            repeat([np.vstack((xyz, xyz)), xyz, xyz, other, other])
        self.assertTrue(
            np.array_equal(xyz, supported_stripes(np.vstack((xyz, other[:9]))))
        )

    def test_framing(self):
        h = (
            b"=@"
            + struct.pack(">BBIII", 4, 0, 101, 4, 42)
            + bytes(40)
            + b"\xfe\x01" * 4
        )
        wire = h + b"\xfe\x01" * 2
        self.assertEqual(len(list(records.records(wire))), 1)
        for bad in (wire[:-1], wire + b"x", wire[:-1] + b"x", b"z" + wire[1:]):
            with self.assertRaises(ValueError):
                list(records.records(bad))

    def test_compressed_coordinates(self):
        # Synthetic three channels of positive unit deltas, no exceptions.
        raw = (
            struct.pack("<II", 768, 25)
            + b"\xff" * 96
            + struct.pack("<I", 6)
            + b"\x01\x00" * 3
            + bytes(6)
        )
        body = (
            struct.pack("<QIII", len(raw) // 4, 256, 16, 0xFEBBEACC)
            + b"\xff" * 97
            + raw
        )
        body += struct.pack("<IQ", 0xFEBBEAEE, len(body) + 12)
        xy = records.coordinates(body)
        np.testing.assert_allclose(xy, np.arange(1, 257)[:, None] * [2500 / 65535, 1])
        for bad in (body[:-1], body[1:], body[:121] + b"\xff" * 4 + body[125:]):
            with self.assertRaises(ValueError):
                records.coordinates(bad)


if __name__ == "__main__":
    unittest.main()
