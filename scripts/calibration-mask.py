"""Exercise partial fits on a copy of the selected E86 observations."""
from pathlib import Path
import random
import sys


def mask(source, destination):
    output = []
    for i in range(1, 16):
        path = source / f"selected-{i:02}.csv"
        if not path.exists():
            path = source / f"pose-{i:02}.csv"
        lines = path.read_text(encoding="utf-8").splitlines()
        if len(lines) != 121 or any(line.endswith(",") for line in lines):
            raise ValueError(f"Expected a complete 120-site file at {path}")
        for k, n in enumerate((4, 6, 8)):
            pool = sorted(set(range(40)) - {11, 25, 27, 30})
            for j in random.Random(i * 3 + k).sample(pool, n):
                z = 1 + 40 * k + j
                lines[z] = ",".join(lines[z].split(",")[:4]) + ",,"
        output.append("\n".join(lines) + "\n")
    destination.mkdir()
    for i, text in enumerate(output, 1):
        (destination / f"pose-{i:02}.csv").write_text(text, encoding="utf-8")


if __name__ == "__main__":
    mask(Path(sys.argv[1]), Path(sys.argv[2]))
