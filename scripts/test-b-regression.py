"""Run after --mesh on the private Test B project. Requires numpy."""
import csv
import sys
from pathlib import Path
import numpy as np


def read(stem, suffix):
    with Path(str(stem) + suffix).open(encoding="utf8") as f:
        return list(csv.DictReader(f))


def evaluate(stem):
    geometry = read(stem, ".geometry.csv")
    poses = read(stem, ".poses.csv")
    trace = read(stem, ".poses.tracking.csv")
    marks = read(stem, ".poses.landmarks.csv")
    if len(poses) != 559 or len(geometry) != 559 or len(trace) != 480:
        raise ValueError("Expected Test B with 559 pairs and 480 mapping rows")
    active = []
    accepted = []
    for i, (g, p) in enumerate(zip(geometry, poses)):
        if any(g[key] != p[key] for key in ("id", "tick", "points")):
            raise ValueError(f"Frame mismatch at {i}")
        if g["status"] == "control":
            if p["status"] != "control":
                raise ValueError(f"Integrated a control frame at {i}")
            continue
        t = trace[len(active)]
        if t["tick"] != p["tick"]:
            raise ValueError("Trace misalignment")
        ok = p["status"] == "ok"
        if ok:
            if t["blocked"] == "true" or t["prediction_only"] == "true":
                raise ValueError(f"Used an unsupported pose at {i}")
            accepted.append(i)
        active.append([i, float(g["ty"]) if g["status"] == "ok" else None,
                       float(p["ty"]) if ok else None, int(t["dots"]),
                       int(t["inliers"]), int(t["map_size"])])
    with Path(str(stem) + ".ply").open() as f:
        for line in f:
            if line.startswith("element vertex "):
                count = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        x, y, z = np.loadtxt(f, max_rows=count).T
    panel = y[(x > 0) & (x < 110) & (z >= 310) & (z < 345)]
    low, high = np.percentile(panel, [1, 99])
    span = high - low
    gap = max(np.diff([active[0][0]-1] + accepted + [active[-1][0]+1])) - 1
    vertical = [p for i, _, p, *_ in active if 330 <= i <= 350 and p is not None]
    print(f"{len(accepted)} accepted, longest gap {gap}, {len(marks)} landmarks, "
          f"panel span {span:.2f}, vertical median {np.median(vertical):.2f}")
    # Regression bounds for this fixture only. They are not metrology tolerances.
    if not (len(accepted) >= 400 and gap <= 40 and len(marks) >= 9
            and len(panel) > 10000 and 170 <= span <= 200
            and len(vertical) >= 10 and 205 <= np.median(vertical) <= 245):
        raise ValueError("Test B tracking regression")
    return active


if __name__ == "__main__":
    evaluate(Path(sys.argv[1]))
