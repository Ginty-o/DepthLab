"""Offline candidates only. No scanner control or firmware interactions."""
import collections
import re
import sys
from pathlib import Path
import numpy as np


def inspect(root):
    for p in sorted((root/'after/laser').glob('*.bin')):
        raw=p.read_bytes()
        if len(raw)!=8896:
            raise ValueError('unrecognized file')
        print(p.name,'header',np.frombuffer(raw,'<u4',count=4),'identical groups',
              [d.name for d in (root/'after').iterdir() if (d/p.name).is_file() and (d/p.name).read_bytes()==raw])
        if not any(raw[64:]):
            print('no nonzero payload beyond header')
            continue
        a=np.frombuffer(raw,'<f8',count=100,offset=4064).reshape(25,4)
        before=np.fromfile(root/'before/laser'/p.name,'<f8',count=100,offset=4064).reshape(25,4)
        if not np.isfinite(a).all() or (np.linalg.norm(a[:,:3],axis=1)<.5).any():
            raise ValueError('candidate layout invalid')
        x=-(a[:,2]*300+a[:,3])/a[:,0]
        print('x at y0 z300 first middle last',x[[0,12,24]],'monotone',np.all(np.diff(x)>0),
              'changed doubles',np.sum(a!=before))
        # Test a common projector origin without assuming a valid coordinate convention.
        origin,_,rank,_=np.linalg.lstsq(a[:,:3],-a[:,3],rcond=None)
        residual=(a[:,:3]@origin+a[:,3])/np.linalg.norm(a[:,:3],axis=1)
        print('rank',rank,'common point residual rms',np.mean(residual**2)**.5)


def headers(file):
    groups=collections.defaultdict(list)
    with file.open(errors='ignore') as f:
        for line in f:
            m=re.search(r'pkt_type= (\d+) packet byte= (\d+) frame ID= (\d+) sensor info= (\d+)',line)
            if m:
                k,size,i,s=map(int,m.groups())
                groups[k,s].append((i,size))
    for key,g in sorted(groups.items()):
        ids,size=zip(*g)
        print(key,len(g),'common sizes',collections.Counter(size).most_common(3),
              'ID increments',collections.Counter(np.diff(ids).tolist()).most_common(4))


def synthetic():
    # Plane through [50,0,0] with known slope. Calibrated pinhole rays.
    rng=np.random.default_rng(27)
    z=rng.uniform(220,450,10000)
    y=rng.uniform(-40,40,len(z))
    x=50-.14*z+.03*y
    rays=np.c_[x/z,y/z,np.ones(len(z))]
    n=np.array([1.,-.03,.14])
    def solve(d):
        denom=d@n
        valid=denom>1e-6
        return np.divide(50.,denom,out=np.full(len(d),np.nan),where=valid)
    assert np.max(abs(solve(rays)-z))<1e-9
    assert np.isnan(solve(np.array([[0.,0.,0.],[-1.,0.,1.]]))).all()
    rays[:,:2]+=rng.normal(0,.05,(len(z),2))/1320
    err=abs(solve(rays)-z)
    assert np.percentile(err,95)<.3
    print('0.05 px noisy synthetic median/p95 mm',np.percentile(err,[50,95]))


if __name__=='__main__':
    synthetic()
    inspect(Path(sys.argv[1]))
    if len(sys.argv)>2:
        headers(Path(sys.argv[2]))
