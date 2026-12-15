"""End-to-end offline trajectory test with unseen landmarks between keyframes."""
import csv
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import numpy as np
from scipy.spatial.transform import Rotation

audit=runpy.run_path(str(Path(__file__).with_name('regress-tracking.py')))


def check(exe,root,noise):
    rng=np.random.default_rng(22)
    n=321
    keys=range(0,n,20)
    tick=lambda i: 1000+i*250
    ref=[]
    measured=[]
    origin=np.array([0,0,320])
    for i in range(n):
        u=i/(n-1)
        wave=np.sin(2*np.pi*u)
        r=Rotation.from_rotvec([.12*wave,.24*wave,.05*wave]).as_matrix()
        t=origin-r@origin+[30*wave,4*wave,12*wave]
        ref.append((r,t))
        dr=Rotation.from_rotvec(np.array([-.013,.012,.005])*u).as_matrix()
        measured.append((dr@r,dr@(t-origin)+origin+np.array([8,-3,2])*u))
    trace=root/'trace.csv'
    links=root/'links.csv'
    out=root/'result.csv'
    with trace.open('x',newline='') as f:
        w=csv.writer(f)
        w.writerow('id,tick,points,median_z,processing_ms,active,matches,conflict,short,gyro,tx,ty,tz,qx,qy,qz,qw,visual'.split(','))
        for i,(r,t) in enumerate(measured):
            w.writerow([i,tick(i),10000,320,10,'true',0,'false','false','true',*t,
                        *Rotation.from_matrix(r).as_quat(),'false'])
    with links.open('x',newline='') as f:
        w=csv.writer(f)
        w.writerow('i,j,ti,tj,px,py,pz,qx,qy,qz,rms'.split(','))
        for i in keys:
            for j in keys:
                if i>=j:
                    continue
                scene=origin+rng.uniform([-90,-70,-30],[90,70,30],(40,3))
                def camera(k):
                    r,t=ref[k]
                    return (scene-t)@r+rng.normal(0,noise,scene.shape)
                p,q=camera(j),camera(i)
                p[3]+=np.array([3,5,-7])
                for a,b in zip(p,q):
                    w.writerow([i,j,tick(i),tick(j),*a,*b,noise])
    args=[exe,'--close-loops',trace,links,out]
    subprocess.run(args,check=True)
    rows=audit['read'](out)
    assert len(rows)==n and all(len(r)==16 and r['status']=='ok' for r in rows)
    unseen=origin+rng.uniform(-80,80,(200,3))
    for poses in [measured,list(map(audit['pose'],rows))]:
        residual=[]
        for i,(r,t) in enumerate(poses):
            if i in keys:
                continue
            a,b=ref[i]
            residual.extend(np.linalg.norm((unseen-b)@a@r.T+t-unseen,axis=1))
        quantiles=np.percentile(residual,[50,95,100])
        print('sensor noise',noise,'unseen world points median/p95/max',quantiles.round(5))
    assert quantiles[1]<.05
    original=out.read_bytes()
    assert subprocess.run(args,capture_output=True).returncode and out.read_bytes()==original
    lines=trace.read_text().splitlines()
    trace.write_text('\n'.join(lines[:55]+lines[56:])+'\n')
    bad=root/'invalid.csv'
    assert subprocess.run(args[:-1]+[bad],capture_output=True).returncode and not bad.exists()


if __name__=='__main__':
    for noise in [0.,.01]:
        with tempfile.TemporaryDirectory(dir='local') as directory:
            check(sys.argv[1],Path(directory),noise)
