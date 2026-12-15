"""Diagnostics on saved SIFT links. Use crosscheck-loops for held-out comparisons."""
import json
from pathlib import Path
import runpy
import sys

audit = runpy.run_path(str(Path(__file__).with_name('closure.py')))


def compare(links, *paths):
    data = json.loads(Path(links).read_text())
    ref = None
    for path in paths:
        _, ticks, poses = audit['g']['trajectory'](path)
        if ref is None:
            ref = ticks, poses.keys()
        if (ticks, poses.keys()) != ref:
            raise ValueError('frame set changed')
        for subset in ('', 't'):
            pairs = {}
            for e in data:
                i,j = e['i'],e['j']
                if ticks[i]!=e['ti'] or ticks[j]!=e['tj']:
                    raise ValueError('timestamp mismatch')
                if i in poses and j in poses and ticks[j]-ticks[i]>30000 and len(e['p'+subset]):
                    obs=list(zip(e['p'+subset], e['q'+subset], strict=True))
                    if subset:
                        used=set(tuple(p+q) for p,q in zip(e['p'],e['q'],strict=True))
                        obs=[(p,q) for p,q in obs if tuple(p+q) not in used]
                    if obs:
                        pairs[i,j]=obs
            if not pairs:
                raise ValueError('no check observations')
            print(path, 'extra' if subset else 'inliers',len(pairs), 'median p90 max mm',
                  audit['evaluate'](poses, pairs).round(4))


if __name__ == '__main__':
    compare(*sys.argv[1:])
