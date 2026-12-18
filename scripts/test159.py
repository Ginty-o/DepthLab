"""Synthetic cross-checks for the native reconstruction workers. No scanner."""

import io
import os
import struct
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

import dense158
import features159
import graph38
import links38
import numpy as np
import stereo38
import sweep25

STUDIO = os.environ.get("DEPTHLAB_STUDIO")


class Formats(unittest.TestCase):
    def test_compact_luma(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "capture.rays"
            image = np.arange(768 * 632, dtype="u1").reshape(632, 768)
            header = struct.pack("<8sfII", b"DLPYRA01", 100.0, 41, 9635)
            path.write_bytes(
                header + np.eye(3, 4, dtype="<f4").tobytes() + image.tobytes()
            )
            with self.assertRaises(ValueError):
                sweep25.load(path)
            b, f = sweep25.load(path, compact=True)
            self.assertEqual(
                (b, len(f), f["id"][0], f["tick"][0]), (100.0, 1, 41, 9635)
            )
            np.testing.assert_array_equal(f["left"][0], image)
            del f
            path.write_bytes(header + b"x")
            with self.assertRaises(ValueError):
                sweep25.load(path, compact=True)


@unittest.skipUnless(STUDIO, "set DEPTHLAB_STUDIO to the release executable")
class Workers(unittest.TestCase):
    def test_motion_reference(self):
        rng = np.random.default_rng(159)
        edges = []
        for a, b in [(0, 1), (1, 2), (2, 3), (0, 3), (1, 3)]:
            p = rng.normal([0, 0, 300], [20, 20, 9], (42, 3))
            q = p + [0.75, -1.1, 0.3] + rng.normal(scale=0.14, size=p.shape)
            q[3] += 22
            edges.extend([[a, b, *x, *y] for x, y in zip(p, q, strict=True)])
        e = np.asarray(edges)
        w = rng.uniform(0.4, 1, len(e))
        ref = graph38.solve(4, e, weights=w)
        with redirect_stdout(io.StringIO()) as log:
            t = graph38.solve(4, e, weights=w, studio=STUDIO)
        self.assertIn("Rust pose graph", log.getvalue())
        np.testing.assert_allclose(t, ref, atol=1e-7, rtol=1e-8)

    def test_ir_landmarks(self):
        rng = np.random.default_rng(711)
        d = np.empty(1, dtype=dense158.FORMAT)
        d["half"] = 310.0
        d["half"][0, 200:215] = 0.0
        d["id"] = 7
        d["tick"] = 975
        frame = {"P": np.eye(3, 4), "axes": np.eye(3), "id": 7, "tick": 975}
        image = rng.integers(0, 256, (632, 768), dtype="u1")
        k, desc = features159.detect(image)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "matched.bin"
            with path.open("wb") as f:
                f.write(struct.pack("<8sIf", b"DLMATCH1", 1, 100.0))
                d.tofile(f)
            pos, des = features159.infrared(
                STUDIO, [(k, desc)], [frame], frame["axes"], path
            )[0]
        p, norm = stereo38.describe(frame, image, d["half"][0])
        np.testing.assert_allclose(pos, p, atol=1e-10)
        np.testing.assert_array_equal(np.sqrt(des / des.sum(1, keepdims=True)), norm)

    def test_bidirectional_matches(self):
        rng = np.random.default_rng(159)
        p = rng.normal([0.0, 0.0, 300.0], [30.0, 25.0, 8.0], size=(75, 3))
        d = rng.integers(0, 65, (75, 128)).astype("f")
        order = rng.permutation(75)
        seq = [(p, d), (p[order] + 0.5, d[order]), None]
        norm = [(x, np.sqrt(v / v.sum(1, keepdims=True))) for x, v in seq[:2]]
        ref = links38.links(norm, (0, 1))
        with (
            ThreadPoolExecutor(1) as pool,
            patch("links38.links", side_effect=AssertionError("unexpected fallback")),
        ):
            got = features159.associate(STUDIO, seq, [(0, 1), (1, 2)], pool)
        self.assertEqual(len(got), 1)
        np.testing.assert_array_equal(got[0], ref)
