"""Offline regressions for detail selection and the GPU depth handoff."""

import csv
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import dense158
import numpy as np
import pipeline40


def rows(*groups):
    result = []
    i = 0
    for size in groups:
        result.extend(
            {"id": k, "status": "ok", "tick": 250 * k} for k in range(i, i + size)
        )
        i += size + 160
    return result


class DetailTests(unittest.TestCase):
    def test_recovery_does_not_retime_or_relabel_the_original(self):
        data = rows(80, 220, 30)
        data[150]["status"] = "lost"
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            path = pipeline40.selection(data, out)
            with path.open() as f:
                recorded = list(csv.DictReader(f))
            self.assertIn("219 of 329", (out / "partial.txt").read_text())
            self.assertEqual(recorded[0]["status"], "control")
            self.assertEqual(recorded[-1]["status"], "control")
            self.assertEqual(recorded[150]["status"], "lost")
            self.assertEqual(recorded[80]["status"], "ok")
            self.assertEqual(data[0]["status"], "ok")
            self.assertEqual(
                [int(r["tick"]) for r in recorded], [r["tick"] for r in data]
            )

    def test_gap_and_majority_boundary(self):
        self.assertEqual(pipeline40.interval(rows(90, 60)), (0, 89, 90, 150))
        data = rows(80, 80)
        for r in data[80:]:
            r["id"] -= 1
        self.assertEqual(pipeline40.interval(data), (0, 318, 160, 160))
        for invalid in [[], rows(71), rows(80, 80), rows(99)[::-1], rows(72) * 2]:
            with self.assertRaises(ValueError):
                pipeline40.interval(invalid)

    def test_color_support_after_holdout(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "rgb.npz"
            for n in (131, 134):
                edges = np.zeros((n - 1, 8))
                edges[:, 1] = np.arange(1, n)
                # Place every node in the training split at least once.
                edges[4::5, 0] = 1
                np.savez(src, ids=np.arange(197), edges=edges)
                if n == 131:
                    with self.assertRaisesRegex(ValueError, "131 of 197.*134"):
                        pipeline40.check_color(src)
                else:
                    pipeline40.check_color(src)

    def test_stereo_must_match_sensor_time_and_frame(self):
        # Small mock maps keep this independent of a physical camera or GPU.
        small = np.dtype([("id", "<u4"), ("tick", "<u4")])
        data = np.array([(k, k * 250) for k in range(5)], dtype=small)
        header = struct.pack("<8sIf", b"DLMATCH1", 5, 96.0)
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(dense158, "FORMAT", small),
            patch.object(dense158, "fast", return_value=(0, 0, [96.0])),
            patch.object(dense158, "load", return_value=(96.0, data)),
        ):
            path = Path(tmp) / "matched.bin"
            good = header + data.tobytes()
            path.write_bytes(good)
            _, mapped = dense158.read(path, None)
            self.assertTrue(np.array_equal(mapped, data))
            del mapped
            for bad in (
                b"fake",
                good[:-1],
                b"?" + good[1:],
                good + b"?",
                header + data[::-1].tobytes(),
                good[:-1] + b"x",
            ):
                path.write_bytes(bad)
                with self.assertRaises(ValueError):
                    dense158.read(path, None)
