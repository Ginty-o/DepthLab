"""Compare an injected blackout with an unmodified replay of the same take."""
import argparse
from pathlib import Path
import runpy
import numpy as np

lib = runpy.run_path(str(Path(__file__).with_name('regress-tracking.py')))


def assess(reference, trial, start, end):
    a, b = (lib['read'](path) for path in (reference, trial))
    if not 0 < start < end < len(a):
        raise ValueError('invalid half-open interval')
    if [(r['id'], r['tick']) for r in a] != [(r['id'], r['tick']) for r in b]:
        raise ValueError('different inputs or dropped frames')
    if any(int(r['matches']) or r['visual'] != 'false' for r in a + b):
        raise ValueError('marker assistance detected')
    if any(int(r['points']) or r['tx'] or r['active'] != 'true' for r in b[start:end]):
        raise ValueError('blackout not applied or contains poses')
    if not b[start-1]['tx'] or not a[end]['tx']:
        raise ValueError('test needs tracked boundaries')
    first = next((i for i in range(end, len(b)) if b[i]['tx']), None)
    if first is None:
        raise ValueError('never recovered')
    elapsed = ((int(b[first]['tick'])-int(b[end]['tick'])) % 2**32)/10000
    diffs = []
    probes = np.array([[x,y,320] for x in (-60,60) for y in (-40,40)])
    for left, right in zip(a[first:], b[first:]):
        if not left['tx'] or not right['tx']:
            continue
        if int(right['points']) < 4000:
            raise ValueError('pose without depth')
        r, t = lib['pose'](left)
        q, u = lib['pose'](right)
        distances = np.linalg.norm(probes@(r-q).T+t-u, axis=1)
        angle = np.degrees(np.arccos(np.clip((np.trace(r.T@q)-1)*.5, -1, 1)))
        diffs.append([max(distances), angle])
    if not diffs:
        raise ValueError('no shared support')
    print(f'{trial} recovery {elapsed:.4f}s after {end-start} hidden pairs, '
          f'{len(diffs)} shared poses of {sum(bool(r["tx"]) for r in a[first:])} available')
    print('worst of four points (mm), angle (deg) first/median/p95/max')
    print(np.round([diffs[0], *np.percentile(diffs,[50,95,100],axis=0)],3))
    print('Timing only', 'PASS' if elapsed < .5 else 'FAIL')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('reference', type=Path)
    p.add_argument('trial', type=Path)
    p.add_argument('start', type=int)
    p.add_argument('end', type=int)
    args = p.parse_args()
    assess(args.reference, args.trial, args.start, args.end)
