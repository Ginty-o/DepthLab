"""Offline E83 comparison. Report pooled RMS from rounded CLI outputs."""
from pathlib import Path
from tempfile import TemporaryDirectory
import ast
import math
import subprocess
import sys

exe = Path("target/release/depthlab-calibration.exe")
seed = Path("local/e49/after/FAST")
session = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("local/e83d")
poses = [session / f"pose-{i:02}.csv" for i in range(1, 16)]
if "--original" not in sys.argv[2:] and (session / "candidate.json").is_file():
    for i in range(15):
        selected = session / f"selected-{i+1:02}.csv"
        if selected.is_file():
            poses[i] = selected
older = [Path("local") / path for path in (
    "e70a-final82.csv", "e70b-final82.csv", "e82c.csv", "e83b.csv", "e83c/pose-01.csv")]


def score(profile, files):
    cmd = "inspect" if profile == seed else "evaluate"
    lines = subprocess.check_output([exe, cmd, profile, *files], text=True).splitlines()
    values = [v for line in lines for v in ast.literal_eval(line.split("rms=")[1])]
    if len(values) != 3 * len(files) or not all(map(math.isfinite, values)):
        raise ValueError("Missing camera scores")
    return values


def report(name, values):
    rms = math.sqrt(sum(v*v for v in values) / len(values))
    print(f"{name:20} pooled {rms:.4f} worst image {max(values):.3f} px")


with TemporaryDirectory(dir="local") as folder:
    for mode in ("seed", "solve", "solve-limited"):
        pooled = []
        for i in range(6):
            # Each of five folds holds out three poses. The sixth fit uses all 15.
            test = poses[i::5] if i < 5 else older
            train = [p for p in poses if p not in test]
            profile = seed
            if mode != "seed":
                profile = Path(folder) / f"{mode}-{i}.json"
                subprocess.run([exe, mode, seed, profile, *train], check=True,
                               stdout=subprocess.DEVNULL)
            values = score(profile, test)
            if i < 5:
                pooled.extend(values)
            else:
                report(mode + " folds", pooled)
                report(mode + " older", values)
