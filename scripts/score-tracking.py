"""Score one full 30 s D13.11 RapidFill run against all 1,200 expected camera slots."""
import csv
import itertools
import sys
from pathlib import Path


def load(stem, suffix):
    with open(str(stem) + suffix + ".csv", newline="") as source:
        return list(csv.DictReader(source))


def score(label, accepted):
    gaps = [list(group) for ok, group in itertools.groupby(
        enumerate(accepted), key=lambda item: item[1]) if not ok]
    longest = max(gaps, key=len, default=[])
    total = len(accepted)
    n = sum(accepted)
    print(f"{label:12} {n}/{total}  {100*n/total:.3f}%  {len(gaps)} gaps  "
          f"longest {len(longest)*25} ms  "
          f"start {longest[0][0]/40 if longest else '-'}  "
          f"{'PASS' if n*1000 >= total*999 else 'FAIL'}")


def evaluate(stem):
    trace = load(stem, "")
    raw = load(stem, ".geometry")
    baseline = load(stem, ".poses")
    file = Path(str(stem) + ".recovered.csv")
    final = load(stem, ".recovered") if file.exists() else baseline
    if not trace or "tx" not in trace[0]:
        raise ValueError("expected live trace with per-frame poses")
    columns = {name: [False]*1200 for name in ("received", "live", "geometry", "assisted", "finish")}
    first = int(trace[0]["id"])
    previous = -1
    for rows in zip(trace, raw, baseline, final, strict=True):
        if len({(r["id"], r["tick"]) for r in rows}) != 1:
            raise ValueError("mismatched frames")
        slot = ((int(rows[0]["id"])-first) % 2**32) - 35
        if rows[1]["status"] == "control":
            continue
        if slot <= previous or slot >= 1200:
            raise ValueError("requires full no-preview 30 s recording")
        previous = slot
        columns["received"][slot] = True
        columns["live"][slot] = bool(rows[0]["tx"])
        for key, row in zip(("geometry", "assisted", "finish"), rows[1:]):
            columns[key][slot] = row["status"] == "ok"
    if sum(columns["received"]) < 1199:
        raise ValueError("missing data or different mapping window")
    for name, accepted in columns.items():
        score(name, accepted)
    return columns


if __name__ == "__main__":
    evaluate(Path(sys.argv[1]))
