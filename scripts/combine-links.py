"""Add SIFT training inliers to native RGB-D links. Leave test matches untouched."""
import csv
import json
from pathlib import Path
import sys


def combine(native, sift, out):
    with open(native, newline='') as src, open(out, 'x', newline='') as dst:
        writer = csv.writer(dst)
        writer.writerows(csv.reader(src))
        for e in json.loads(Path(sift).read_text()):
            if len(e['p']) >= 10:
                for p,q in zip(e['p'], e['q'], strict=True):
                    writer.writerow([e[k] for k in ('i','j','ti','tj')] + p + q + [0])


if __name__ == '__main__':
    combine(*sys.argv[1:])
