"""Summarize Studio active tracking in five-second windows. Poses are estimates."""
import csv
from pathlib import Path
import sys
import numpy as np


def trace(path):
    with path.open() as stream:
        rows = [r for r in csv.DictReader(stream) if r['active']=='true']
    if not rows:
        raise ValueError('no mapping window')
    ids = np.array([int(r['id']) for r in rows])
    t = ((ids-ids[0]) % 2**32)/40
    p = np.array([[float(r[key] or 'nan') for key in ('tx','ty','tz')] for r in rows])
    valid = np.isfinite(p).all(axis=1)
    print(path.name, valid.sum(), 'poses of',len(rows),'active samples')
    for i in range(0,30,5):
        seg=p[(t>=i)&(t<i+5)&valid]
        if len(seg):
            print(i,'to',i+5,'s',len(seg),'xyz span',np.ptp(seg,axis=0).round(1),'mm')
    if valid.any():
        print('estimated return offset',round(np.linalg.norm(p[valid][-1]-p[valid][0]),2),'mm')


if __name__=='__main__':
    for file in sys.argv[1:]:
        trace(Path(file))
