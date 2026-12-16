"""Replay logged exposure commands into per-stereo-pair metadata. No device calls."""

import argparse
import csv
import itertools
import re
from pathlib import Path

import numpy as np


def parse(text):
    eyes = [[], []]
    events = []
    for line in text.splitlines():
        if line.startswith("change "):
            m = re.fullmatch(
                r"change ms=(\d+) offset=(\d+) op=18 selector=8 value=(\d+)", line
            )
            if not m:
                raise ValueError("only mono exposure experiments supported")
            events.append(tuple(map(int, m.groups())))
        if line.startswith("frame,"):
            _, offset, eye, fid, t, mean, *_ = line.split(",")
            if eye == "luma":
                continue
            eyes[["mono0", "mono16"].index(eye)].append(
                (int(fid), int(t), int(offset), float(mean))
            )
    a, b = eyes
    if (
        not events
        or len(a) < 18
        or len(a) != len(b)
        or any(x[:2] != y[:2] for x, y in zip(a, b, strict=True))
    ):
        raise ValueError("expected matched mono sequence with changes")
    for eye in eyes:
        for x, y in itertools.pairwise(eye):
            if (
                (y[0] - x[0]) % 2**32 != 1
                or abs((y[1] - x[1]) % 2**32 - 500) > 1
                or y[2] <= x[2]
            ):
                raise ValueError("gap or unordered frames")
    return eyes, events


def transition(stream, start, end):
    # Measure a stationary brightness transition independently for each eye.
    # Avoid labeling a transient when there is no visible level change.
    if start < 6 or end - start < 9:
        raise ValueError("insufficient plateau")
    old, new = stream[start - 5 : start - 1], stream[start + 6 : end - 1]
    before, after = np.median(old), np.median(new)
    if abs(after - before) < max(0.05, 5 * max(old.std(), new.std())):
        return None
    norm = (stream - before) / (after - before)
    for t in range(start - 1, end - 3):
        if np.all(abs(norm[t : t + 3] - 1) < 0.2) and abs(norm[t - 1]) < 0.2:
            return t
    return None


def analyze(text):
    (left, right), events = parse(text)
    pos = np.array([p[2] for p in left])
    values = np.array([[p[3] for p in eye] for eye in (left, right)])
    if not np.isfinite(values).all():
        raise ValueError("non-finite means")
    if any(a[1] >= b[1] or a[0] >= b[0] for a, b in itertools.pairwise(events)):
        raise ValueError("unordered events")
    starts = [int(np.searchsorted(pos, e[1])) for e in events] + [len(pos)]
    profiles = np.full(len(pos), 2000)
    states = ["inferred"] * len(pos)
    states[:5] = ["startup"] * 5
    changes = []
    for k, (ms, offset, value) in enumerate(events):
        start, end = starts[k : k + 2]
        if value not in (650, 2000, 4000, 8000):
            raise ValueError("unknown exposure")
        hit = [transition(v, start, end) for v in values]
        changes.append((value, start, *hit))
        profiles[start:end] = value
        states[start - 1 : end] = ["transition"] * (end - start + 1)
        if hit[0] is not None and hit[0] == hit[1]:
            first = max(start, hit[0]) + 2
            states[first:end] = ["inferred"] * (end - first)
    for i in range(len(pos) - 2, len(pos)):
        states[i] = "tail"
    rows = []
    for k, (fid, t, offset, mean) in enumerate(left):
        event = np.searchsorted(starts, k, side="right") - 1
        ms, byte, _ = events[event] if event >= 0 else ("", "", 2000)
        rows.append(
            {
                "pair": k,
                "id": fid,
                "tick": t,
                "mono_offset": offset,
                "change_host_ms": ms,
                "change_offset": byte,
                "request_raw": profiles[k],
                "effective_estimate_raw": profiles[k]
                if states[k] == "inferred"
                else "",
                "gain_request": 400,
                "left_mean": mean,
                "right_mean": right[k][3],
                "evidence": states[k],
            }
        )
    return rows, changes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", type=Path)
    args = parser.parse_args()
    if args.save:
        args.save.mkdir()
    for name in ["steps-05-mono", "chart-04"]:
        text = Path("local", name + ".txt").read_text(encoding="utf-8-sig")
        rows, changes = analyze(text)
        print(
            name, len(rows), "setting / first packet at offset / response L R", changes
        )
        print(
            "host stream status",
            "timing warning" if "discontinuity" in text else "see log",
        )
        for setting in [650, 2000, 4000, 8000]:
            group = [
                (r["left_mean"], r["right_mean"])
                for r in rows
                if r["effective_estimate_raw"] == setting
            ]
            if group:
                print(setting, len(group), np.median(group, 0).round(4))
        if args.save:
            with (args.save / (name + ".csv")).open("x", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)


if __name__ == "__main__":
    main()
