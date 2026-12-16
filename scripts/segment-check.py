"""Offline closure for a single measured span surrounded by empty boundary frames."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile

KEYS = "tx ty tz qx qy qz qw".split()


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def write(path, rows):
    with open(path, "x", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)


def check(exe, trace, finish, links, output, score):
    raw, full = read(trace), read(finish)
    if not raw or len(raw) != len(full):
        raise ValueError("missing frames")
    segment = []
    for i, (x, y) in enumerate(zip(full, raw)):
        if x["id"] != y["id"] or x["tick"] != y["tick"] or x["take"] != "1":
            raise ValueError("frame mismatch")
        if int(x["id"]) != i + int(full[0]["id"]) or (i and int(x["tick"]) <= int(full[i-1]["tick"])):
            raise ValueError("nonconsecutive trace")
        if x["status"] != "ok":
            if any(x[k] or y[k] for k in KEYS) or x["status"] not in ("control", "weak", "lost"):
                raise ValueError("unexpected pose")
            if y["active"] == "true" and (int(y["points"]) or int(x["points"])):
                raise ValueError("nonempty untracked frame")
            continue
        if not all(abs(float(x[k])-float(y[k])) < 1e-6 for k in KEYS):
            raise ValueError("Finish and replay disagree")
        segment.append(i)
    if not segment or segment[-1] - segment[0] + 1 != len(segment):
        raise ValueError("need one uninterrupted span")
    with tempfile.TemporaryDirectory(dir="local") as tmp:
        part, fit = Path(tmp)/"span.csv", Path(tmp)/"fit.csv"
        write(part, [raw[i] for i in segment])
        test = Path(__file__).with_name("crosscheck-loops.py")
        subprocess.run([sys.executable, test, exe, part, links, score], check=True)
        subprocess.run([exe, "--close-loops", part, links, fit], check=True)
        for i, z in zip(segment, read(fit), strict=True):
            x = full[i]
            if z["id"] != x["id"] or z["tick"] != x["tick"] or z["status"] != "ok":
                raise ValueError("changed pose support")
            for k in KEYS:
                x[k] = z[k]
            x["rms"] = x["support"] = ""
    write(output, full)


if __name__ == "__main__":
    check(*sys.argv[1:])
