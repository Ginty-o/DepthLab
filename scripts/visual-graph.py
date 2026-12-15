"""Offline bounded correction of measured trajectories. Never fills a lost frame."""
import csv
import json
from pathlib import Path
import runpy
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R

audit = runpy.run_path(str(Path(__file__).with_name("regress-tracking.py")))
origin = np.array([0., 0., 320.])


def jac(x):
    a, b, c = (x-origin)/300
    return np.c_[np.array([[0,c,-b],[-c,0,a],[b,-a,0]]), np.eye(3)]


def solve(ids, edges, motion, revisit=False):
    # Equal influence per edge. Linearized left increments about the working range.
    size = len(ids)*6
    h = np.eye(size)*(.002 if revisit else .14)
    h[:6,:6] *= 1e7
    rhs = np.zeros(size)
    index = {i: np.arange(6)+6*k for k,i in enumerate(ids)}
    for i,j,p,q in edges:
        sel = np.r_[index[i],index[j]]
        a = np.vstack([np.c_[-jac(y),jac(x)] for x,y in zip(p,q)])
        b = (q-p).flatten()
        s = 1/len(p) if revisit else 1/(len(p)*max(1,np.median(np.linalg.norm(p-q,axis=1))))
        h[np.ix_(sel,sel)] += a.T@a*s
        rhs[sel] += a.T@b*s
    for i,j,delta in motion:
        sel = np.r_[index[i],index[j]]
        a = np.c_[-np.eye(6),np.eye(6)]
        w = np.diag([.6]*3+[.35]*3)
        h[np.ix_(sel,sel)] += a.T@w@a
        rhs[sel] += a.T@w@np.r_[delta*300, [0.]*3]
    return np.linalg.solve(h,rhs).reshape(-1,6)


def apply(v,x):
    return R.from_rotvec(v[:3]/300).apply(x-origin)+origin+v[3:]


def run(take, csvin, links, out, mode=None):
    if mode not in (None,"--revisit"):
        raise ValueError("unknown graph mode")
    revisit = mode=="--revisit"
    rows, ticks, poses = trajectory(csvin)
    train, check, pairs, validation = [], [], [], {}
    for e in json.loads(Path(links).read_text()):
        i,j = e['i'],e['j']
        if not (i<j and ticks[i]==e['ti'] and ticks[j]==e['tj'] and e['ti']<e['tj']):
            raise ValueError("mismatched RGB link")
        if j-i<=32:
            pairs.append((ticks[i],ticks[j],R.from_matrix(e['r']).as_rotvec()))
        if i not in poses or j not in poses:
            continue
        def world(k,field):
            r,t = poses[k]
            return np.asarray(e[field])@r.T+t
        p,q = world(j,'p'),world(i,'q')
        if np.median(np.linalg.norm(p-q,axis=1))>(30 if revisit else 8):
            continue
        validation[i,j] = world(j,'pt'),world(i,'qt')
        if (i*31+j)%5==0:
            check.append((i,j,world(j,'pt'),world(i,'qt')))
        else:
            train.append((i,j,p,q))
    if pairs:
        audit['gyro'](take,pairs,"RGB-D vs gyro")
    ids = sorted({k for i,j,*_ in train for k in [i,j]})
    if len(ids)<4:
        raise ValueError("insufficient visual links")
    adj = [(i,j) for i,j in zip(ids,ids[1:]) if j-i<=32 and all(k in poses for k in range(i,j))]
    motion = []
    if adj:
        rot = [(ticks[i],ticks[j],R.from_matrix(poses[i][0].T@poses[j][0]).as_rotvec()) for i,j in adj]
        errors = audit['gyro'](take,rot,"tracked vs gyro")
        for (i,j),err in zip(adj,errors):
            if np.linalg.norm(err)<1.0:
                motion.append((i,j,-poses[i][0]@np.radians(err)))
    v = solve(ids,train,motion,revisit)
    edge_errors = []
    corrections = dict(zip(ids,v))
    before,after = [],[]
    for i,j,p,q in check:
        if i in corrections and j in corrections:
            edge_errors.append([i,j,np.median(np.linalg.norm(p-q,axis=1)),
                                np.median(np.linalg.norm(apply(corrections[j],p)-apply(corrections[i],q),axis=1))])
            before.extend(np.linalg.norm(p-q,axis=1))
            after.extend(np.linalg.norm(apply(corrections[j],p)-apply(corrections[i],q),axis=1))
    if len(before)<40:
        raise ValueError("insufficient check points")
    def score(x):
        return np.percentile(x,[50,75,90])
    peak = np.linalg.norm(v[:,3:],axis=1).max()
    angle = np.degrees(np.linalg.norm(v[:,:3],axis=1).max()/300)
    print("knots/train/long/train IMU/check points",len(ids),len(train),sum(j-i>120 for i,j,*_ in train),
          len(motion),len(before),"p50/75/90 mm",score(before),score(after),"max mm/deg",peak,angle)
    if revisit:
        # Refit without each fold of long links, and test excluded observations.
        cv = []
        for fold in range(5):
            use = [e for e in train if e[1]-e[0]<=120 or (e[0]+3*e[1])%5!=fold]
            active = {k for i,j,*_ in use for k in (i,j)}
            fitted = dict(zip(ids,solve(ids,use,motion,True)))
            for i,j,*_ in train:
                if j-i<=120 or (i+3*j)%5!=fold or not {i,j}<=active:
                    continue
                p,q = validation[i,j]
                cv.append([np.median(np.linalg.norm(p-q,axis=1)),
                           np.median(np.linalg.norm(apply(fitted[j],p)-apply(fitted[i],q),axis=1))])
        if len(cv)<4:
            raise ValueError("too few independent revisit checks")
        cv = np.percentile(cv,[50,90],axis=0)
        print("revisit edge median and p90 before / after",cv)
        safe = (peak<25 and angle<4. and cv[0,1]<2.5 and np.all(cv[:,1]<cv[:,0])
                and max(e[3] for e in edge_errors)<3
                and np.mean(np.array(after)<2.5)>np.mean(np.array(before)<2.5)
                and score(after)[0]<score(before)[0] and score(after)[1]<score(before)[1])
    else:
        safe = peak<3 and angle<.7 and np.all(score(after)[:2]<score(before)[:2]) and score(after)[2]<=score(before)[2]+.1
    if not safe:
        print("withheld")
        return
    export(rows,poses,corrections,out)


def trajectory(csvin):
    rows = audit["read"](csvin)
    if "active" in rows[0]:
        converted = []
        for r in rows:
            status = "control" if r["active"]!="true" else ("ok" if r["tx"] else "lost")
            if r["tx"] and (status!="ok" or int(r["points"])<4000):
                raise ValueError("invalid trace")
            if converted and int(r["id"])!=int(converted[-1]["id"])+1:
                raise ValueError("complete trace required")
            new = dict(id=r["id"],tick=r["tick"],points=r["points"],status=status,support="",rms="")
            new.update({k:r[k] for k in "tx ty tz qx qy qz qw".split()})
            new.update(imu_before="",imu_after="",take="1")
            converted.append(new)
        rows = converted
    ticks = {int(r['id']):int(r['tick']) for r in rows}
    poses = {int(r['id']):audit["pose"](r) for r in rows if r['status']=='ok'}
    if len(ticks)!=len(rows) or len({r['take'] for r in rows})!=1:
        raise ValueError("single-take pose table required")
    return rows,ticks,poses


def export(rows,poses,corrections,out):
    poses = dict(poses)
    # Constant end corrections per continuous segment. Never blend across loss.
    for chunk in np.split(sorted(poses),np.where(np.diff(sorted(poses))!=1)[0]+1):
        knots = [k for k in chunk if k in corrections]
        if not knots:
            continue
        steps = np.stack([np.interp(chunk,knots,[corrections[k][d] for k in knots]) for d in range(6)],1)
        for k,u in zip(chunk,steps):
            r,t = poses[k]
            poses[k] = R.from_rotvec(u[:3]/300).as_matrix()@r,apply(u,t)
    with open(out,'x',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        for row in rows:
            if row['status']=='ok':
                r,t = poses[int(row['id'])]
                row.update(zip('tx ty tz qx qy qz qw'.split(),np.r_[t,R.from_matrix(r).as_quat()]))
            writer.writerow(row)


if __name__=='__main__':
    run(*sys.argv[1:])
