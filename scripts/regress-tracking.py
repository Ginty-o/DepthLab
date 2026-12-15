"""Score scheduled Rapid slots and audit stereo vs gyro. Requires NumPy."""
import argparse
import csv
import itertools
from pathlib import Path
import struct
import subprocess
import numpy as np


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def pose(row):
    x, y, z, w = (float(row["q"+k]) for k in "xyzw")
    s = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    r = np.eye(3) + 2*(w*s + s@s)
    t = np.array([float(row["t"+k]) for k in "xyz"])
    if not np.isfinite(t).all() or abs(x*x+y*y+z*z+w*w-1) > .001:
        raise ValueError("invalid measured pose")
    return r, t


def gyro(path, pairs, label="adjacent 5+ match rotations"):
    # Already verified USB replay only. Integrate on device time, no host timestamps.
    samples = []
    with open(path, "rb") as f:
        if f.read(8) != b"DLFR0002":
            raise ValueError("USB DLFR2 required")
        while h := f.read(22):
            n = int.from_bytes(h[18:], "little")
            if h[1] != 2:
                f.seek(n+8, 1)
                continue
            packet = f.read(n+8)
            for i in range(68, 228, 16):
                hi, lo, x, y, z = struct.unpack_from("<HH6xhhh", packet, i)
                samples.append([hi*65536+lo, -y, x, z])
    a = np.array(samples, dtype=float)
    ticks = a[:, 0]
    dt = np.diff(ticks)
    if not np.isin(dt, [12, 13]).all():
        raise ValueError("IMU gaps or wrap")
    increments = (a[1:, 1:]+a[:-1, 1:])*.5*dt[:, None]*.00013335648/10000
    integral = np.vstack((np.zeros(3), np.cumsum(increments, axis=0)))
    start, end, observed = map(np.array, zip(*pairs))
    def at(t):
        return np.stack([np.interp(t, ticks, col) for col in integral.T], axis=1)
    def residual(offset):
        return observed - at(end+offset) + at(start+offset)
    errors = np.degrees(residual(0))
    best = min(range(-250, 251, 10), key=lambda k: np.median(np.linalg.norm(residual(k), axis=1)))
    print(label, len(start), "median/p95 deg",
          np.round(np.percentile(np.linalg.norm(errors, axis=1), [50, 95]), 4),
          "median signed residual deg/s", np.round(np.median(errors*10000/(end-start)[:,None], axis=0), 3),
          "best lag ms", best/10)
    return errors


def evaluate(live, finish, slots, take, physical=False):
    data = read(live)
    first = int(data[0]["id"])
    base = {}
    pairs = []
    reference = {}
    differences = []
    for path in [live, finish]:
        if not path:
            continue
        rows = read(path)
        if path != live and [(r["id"], r["tick"]) for r in rows] != list(base.items()):
            raise ValueError("trace frame mismatch")
        ok = np.zeros(slots, bool)
        usable = np.zeros(slots, bool)
        previous = -1
        last = None
        jumps = []
        differences_in_window = []
        for row in rows:
            idx = ((int(row["id"])-first) % 2**32)-35
            if idx <= previous and previous >= 0:
                raise ValueError("duplicate or reordered frame")
            previous = idx
            if path == live:
                base[row["id"]] = row["tick"]
            active = row.get("active") == "true" if path == live else row["status"] != "control"
            if active != (0 <= idx < slots):
                if not physical or path != live:
                    raise ValueError("expected a full take without preview trimming or pause")
                differences_in_window.append(idx)
            if not 0 <= idx < slots:
                continue
            usable[idx] = int(row["points"]) >= 4000
            if not active or not row["tx"]:
                continue
            if not usable[idx] or (path != live and row["status"] != "ok"):
                raise ValueError("pose without usable measurement")
            ok[idx] = True
            r, t = pose(row)
            point = r @ [60, 40, 320] + t
            if path == live:
                reference[idx] = point
            elif idx in reference:
                differences.append(np.linalg.norm(point-reference[idx]))
            tick = int(row["tick"])
            count = int(row.get("matches", 0))
            if last and idx == last[0]+1:
                _, a, b, s, n = last
                m = a.T @ r
                jumps.append(np.linalg.norm(m@[60, 40, 320]+a.T@(t-b)-[60, 40, 320]))
                if min(count, n) >= 5:
                    skew = (m-m.T)*.5
                    pairs.append((s, tick, skew[[2, 0, 1], [1, 2, 0]]))
            last = idx, r, t, tick, count
        if differences_in_window:
            print("live gate differs at scheduled indices", differences_in_window)
        longest = max((len(list(g)) for v, g in itertools.groupby(ok) if not v), default=0)
        print(path, f"{ok.sum()}/{slots} {ok.mean():.4%}", "usable", usable.sum(),
              "longest gap", longest, "p95/max scene step mm",
              np.round(np.percentile(jumps, [95, 100]), 3) if jumps else "none",
              "PASS" if ok.mean() >= .999 and longest <= 1 else "FAIL")
    if differences:
        print("shared poses", len(differences), "live vs Finish p95/max mm",
              np.round(np.percentile(differences, [95, 100]), 3))
    if take and pairs:
        gyro(take, pairs)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("slots", type=int, choices=[480, 1200])
    parser.add_argument("trace", type=Path)
    parser.add_argument("--physical", action="store_true", help="score a full unpaused USB trace against nominal slots, reporting live gate mismatches")
    parser.add_argument("--finish", type=Path)
    parser.add_argument("--take", type=Path)
    parser.add_argument("--run", type=Path, help="Studio executable for a fresh replay and Finish")
    args = parser.parse_args()
    if args.run:
        if not args.take or args.trace.exists():
            parser.error("--run requires --take and a fresh trace")
        subprocess.run([args.run, "--score", args.take, args.trace], check=True)
        out = args.trace.with_suffix(".ply")
        subprocess.run([args.run, "--mesh", args.take.with_suffix(".dlproj"), out], check=True)
        args.finish = out.with_suffix(".recovered.csv")
        if not args.finish.exists():
            args.finish = out.with_suffix(".poses.csv")
    evaluate(args.trace, args.finish, args.slots, args.take, args.physical)
