"""Fit color loops, validate with independently extracted Rust binary features."""
import json
from pathlib import Path
import runpy
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R

g = runpy.run_path(str(Path(__file__).with_name("visual-graph.py")))
apply, jac = g["apply"], g["jac"]


def fit(ids, edges, prior):
    idx = {k: np.arange(6)+6*i for i,k in enumerate(ids)}
    v = np.zeros((len(ids),6))
    for scale in [20., 3., 1.2, .7, .45]:
        h = .001*np.eye(v.size)
        h[:6,:6] *= 1e8
        b = -h@v.flatten()
        for i,j,p,q in edges:
            a,c = idx[i],idx[j]
            y,x = apply(v[a[0]//6],q),apply(v[c[0]//6],p)
            e = y-x
            weights = 1/np.sqrt(1+np.sum(e*e,axis=1)/scale**2)
            w = np.repeat(weights/len(x),3)
            design = np.hstack([-np.stack([jac(t) for t in y]).reshape(-1,6),
                                np.stack([jac(t) for t in x]).reshape(-1,6)])
            k = np.r_[a,c]
            h[np.ix_(k,k)] += (design.T*w)@design
            b[k] += (design.T*w)@e.flatten()
        for i,j,omega in prior:
            k = np.r_[idx[i],idx[j]]
            a = np.c_[-np.eye(6),np.eye(6)]
            w = np.diag([.08]*3+[.045]*3)
            h[np.ix_(k,k)] += a.T@w@a
            b[k] += a.T@w@(np.r_[omega*300,np.zeros(3)]-a@v.flatten()[k])
        step = np.linalg.solve(h,b).reshape(-1,6)
        dr = R.from_rotvec(step[:,:3]/300)
        v[:,:3] = (dr*R.from_rotvec(v[:,:3]/300)).as_rotvec()*300
        v[:,3:] = dr.apply(v[:,3:])+step[:,3:]
    return dict(zip(ids,v))


def world(poses,i,x):
    r,t = poses[i]
    return np.asarray(x)@r.T+t


def evaluate(poses, pairs):
    errors = []
    for (i,j),group in pairs.items():
        p,q = np.array(group).transpose(1,0,2)
        errors.append(np.median(np.linalg.norm(world(poses,j,p)-world(poses,i,q),axis=1)))
    return np.percentile(errors,[50,90,100])


def run(take,trace,links,independent,reference,out,*bias):
    rows,ticks,poses = g['trajectory'](trace)
    _,ref_ticks,ref = g['trajectory'](reference)
    if ticks!=ref_ticks or not ref.keys()<=poses.keys():
        raise ValueError("incomparable trajectories")
    edges = []
    for e in json.loads(Path(links).read_text()):
        i,j = e['i'],e['j']
        if ticks[i]!=e['ti'] or ticks[j]!=e['tj'] or j<=i:
            raise ValueError("frame mismatch")
        if i in poses and j in poses:
            p,q = world(poses,j,e['p']),world(poses,i,e['q'])
            if np.median(np.linalg.norm(p-q,axis=1))<30:
                edges.append((i,j,p,q))
    ids = sorted({k for i,j,*_ in edges for k in [i,j]})
    if not 4<=len(ids)<=128:
        raise ValueError("need 4–128 linked keys")
    adj = [(i,j) for i,j in zip(ids,ids[1:]) if j-i<=32 and all(k in poses for k in range(i,j))]
    prior = []
    if adj:
        rot = [(ticks[i],ticks[j],R.from_matrix(poses[i][0].T@poses[j][0]).as_rotvec()) for i,j in adj]
        err = g['audit']['gyro'](take,rot,"gyro before")
        if bias:
            correction=np.asarray(bias,float)
            if correction.shape!=(3,) or not np.isfinite(correction).all() or np.linalg.norm(correction)>1:
                raise ValueError("expected three bounded residual rates in deg/s")
            err -= np.array([(ticks[j]-ticks[i])/10000 for i,j in adj])[:,None]*correction
        prior = [(i,j,-poses[i][0]@np.radians(e)) for (i,j),e in zip(adj,err) if np.linalg.norm(e)<1]
    corr = fit(ids,edges,prior)
    candidate = dict(poses)
    for chunk in np.split(sorted(poses),np.where(np.diff(sorted(poses))!=1)[0]+1):
        keys = [k for k in chunk if k in corr]
        if not keys:
            continue
        for i in chunk:
            d = np.array([np.interp(i,keys,[corr[k][a] for k in keys]) for a in range(6)])
            r,t = poses[i]
            candidate[i] = R.from_rotvec(d[:3]/300).as_matrix()@r,apply(d,t)
    checks = {}
    for row in g['audit']['read'](independent):
        i,j = int(row['i']),int(row['j'])
        if ticks[i]!=int(row['ti']) or ticks[j]!=int(row['tj']):
            raise ValueError("mismatched check")
        if i in ref and j in ref and j-i>120:
            checks.setdefault((i,j),[]).append([[float(row[a+b]) for b in 'xyz'] for a in 'pq'])
    if len(checks)<4:
        raise ValueError("fewer than four revisit checks")
    before,base,after = [evaluate(p,checks) for p in (poses,ref,candidate)]
    print(len(checks),"Rust loop checks p50/p90/max mm raw, D20, candidate",before,base,after)
    steps = np.stack(list(corr.values()))
    if (np.linalg.norm(steps[:,3:],axis=1).max()<25 and np.linalg.norm(steps[:,:3],axis=1).max()<21
            and np.all(after[:2]<before[:2]) and after[0]<2 and after[1]<3
            and np.all(after[:2]<=base[:2]) and after[-1]<base[-1]+.5):
        g['export'](rows,poses,corr,out)
        print("saved",out)
    else:
        print("withheld")


if __name__=='__main__':
    run(*sys.argv[1:])
