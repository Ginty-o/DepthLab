"""Audit marker-free Studio replay. Optional same-take marker poses are evaluation only."""
import argparse
from pathlib import Path
import runpy
import numpy as np

lib = runpy.run_path(str(Path(__file__).with_name("regress-tracking.py")))
read, pose = lib['read'], lib['pose']


def evaluate(path, reference=None):
    rows = read(path)
    if not rows or any(int(r["matches"]) or r["visual"] != "false" for r in rows):
        raise ValueError("expected markerless trace")
    active = [r for r in rows if r["active"] == "true"]
    if not active:
        raise ValueError("no active interval")
    steps = [(int(b['id'])-int(a['id'])) % 2**32 for a,b in zip(active,active[1:])]
    if any(not 0 < step < 2**31 for step in steps):
        raise ValueError("duplicate or reversed frame IDs")
    offsets = np.cumsum([0, *steps])
    scheduled = offsets[-1] + 1
    hits = [r for r in active if r["tx"]]
    if any(int(r["points"])<4000 for r in hits):
        raise ValueError("pose on a weak cloud")
    good = [i for i,r in zip(offsets,active) if r["tx"]]
    gap = max(np.diff([-1,*good,scheduled]))-1
    print(path, f'{len(hits)}/{scheduled} scheduled ({scheduled-len(active)} missing), {sum(int(r["points"])>=4000 for r in active)} usable, longest gap {gap}, '
          f'{sum(r["gyro"]=="true" for r in hits)} with bracketed gyro')
    if reference is None or not hits:
        return
    other = read(reference)
    def key(r):
        return r['id'],r['tick']
    if list(map(key,rows)) != list(map(key,other)):
        raise ValueError("reference frame mismatch")
    paired = [(pose(r), pose(t)) for r,t in zip(rows,other)
              if r['active']=='true' and r['tx'] and t['tx'] and t['status']=='ok']
    if not paired:
        raise ValueError("no common support")
    e = []
    for (r,t),(q,u) in paired:
        angle = np.degrees(np.arccos(np.clip((np.trace(r.T@q)-1)*.5,-1,1)))
        offsets = np.array([[60,40,320],[-60,40,320],[60,-40,320],[-60,-40,320]])@(r-q).T+t-u
        e.append([np.linalg.norm(offsets[0]),np.max(np.linalg.norm(offsets,axis=1)),angle])
    print("common",len(paired),"median/p95/max rows for scene point, worst of four (mm), angle (deg)")
    print(np.percentile(e,[50,95,100],axis=0).round(3))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace',type=Path)
    parser.add_argument('--reference',type=Path)
    args = parser.parse_args()
    evaluate(args.trace,args.reference)
