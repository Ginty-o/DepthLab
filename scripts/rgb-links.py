"""Independent RGB landmark tracks projected onto calibrated stereo, without pose seeds."""
import csv
from pathlib import Path
import sys
import cv2
import numpy as np
from scipy.spatial import cKDTree


def rigid(p,q):
    a,b=p.mean(0),q.mean(0)
    u,s,v=np.linalg.svd((p-a).T@(q-b))
    if s[1]<len(p)*25:
        return None
    r=v.T@np.diag([1,1,np.linalg.det(v.T@u.T)])@u.T
    return r,b-r@a

def fit(p,q):
    # Every fourth match reserved for validation, including all outliers.
    train=np.arange(len(p))%4!=1
    if train.sum()<12:
        return None
    rng=np.random.default_rng(20)
    idx=rng.choice(np.where(train)[0],(192,3))
    a,b=p[idx],q[idx]
    u,s,v=np.linalg.svd((a-a.mean(1,keepdims=True)).transpose(0,2,1)@(b-b.mean(1,keepdims=True)))
    r=v.transpose(0,2,1)@u.transpose(0,2,1)
    v[:,2,:]*=np.linalg.det(r)[:,None]
    r=v.transpose(0,2,1)@u.transpose(0,2,1)
    t=b.mean(1)-np.einsum("ijk,ik->ij",r,a.mean(1))
    d=np.linalg.norm(p@r.transpose(0,2,1)+t[:,None,:]-q,axis=2)
    mask=(d<2.5)&train
    ok=mask[mask.sum(1).argmax()]
    for tol in [2.5,2.,1.7]:
        if ok.sum()<10 or ok.sum()<.35*train.sum():
            return None
        pose=rigid(p[ok],q[ok])
        if pose is None:
            return None
        r,t=pose
        e=np.linalg.norm(p@r.T+t-q,axis=1)
        ok=train&(e<tol)
    test=~train
    if (e[test]<2.5).sum()<max(4,.55*test.sum()):
        return None
    return r,t,p[ok],q[ok],p[test],q[test]

def features(root,frame):
    img=np.fromfile(root/f'{frame}.nv12',np.uint8,count=1920*1200).reshape(1200,1920)
    cloud=np.fromfile(root/f'{frame}.xyz','<f4').reshape(-1,6)
    cloud=cloud[(cloud[:,5]>.65)&(cloud[:,4]<600)]
    if len(cloud)<1000:
        return None
    kp,desc=cv2.SIFT_create(nfeatures=3000,contrastThreshold=.025).detectAndCompute(img,None)
    if len(kp)<20:
        return None
    xy=np.array([k.pt for k in kp])
    dist,ii=cKDTree(cloud[:,:2]).query(xy,k=5)
    group=cloud[ii,2:5]
    ok=(dist[:,0]<3)&(dist[:,-1]<7)&(np.ptp(group[:,:,2],axis=1)<4)
    w=1/(.5+dist**2)
    xyz=np.sum(group*w[:,:,None],axis=1)/w.sum(1)[:,None]
    if ok.sum()<20:
        return None
    return desc[ok],xyz[ok],xy[ok]

def edges(root):
    cv2.setNumThreads(4)
    rows=list(csv.DictReader((root/'frames.csv').open()))
    print('RGB links',len(rows),'signed offset ticks',np.unique([int(r['dt']) for r in rows],return_counts=True))
    views=[features(root,r["color"]) for r in rows]
    result=[]
    bf=cv2.BFMatcher()
    for j,b in enumerate(views):
        if b is None:continue
        for i in range(j):
            a=views[i]
            if a is None:continue
            # Bound long-range search with sparse keyframes.
            if j-i>3 and i%4: continue
            m=[(h.queryIdx,h.trainIdx) for h,k in bf.knnMatch(b[0],a[0],k=2) if h.distance<.75*k.distance]
            if len(m)<16:continue
            ib,ia=np.array(m).T
            rev=bf.match(a[0],b[0])
            both=np.array([rev[k].trainIdx==h for h,k in m])
            pose=fit(b[1][ib[both]],a[1][ia[both]])
            if pose is None:continue
            r,t,p,q,pt,qt=pose
            result.append(dict(i=int(rows[i]['id']),j=int(rows[j]['id']),
                          ti=int(rows[i]['tick']),tj=int(rows[j]['tick']),r=r.tolist(),t=t.tolist(),
                          p=p.tolist(),q=q.tolist(),pt=pt.tolist(),qt=qt.tolist()))
    print('verified',len(result),'long',sum(h['j']-h['i']>120 for h in result))
    return result


if __name__=='__main__':
    import json
    links=edges(Path(sys.argv[1]))
    with open(sys.argv[2],"x") as f:
        json.dump(links,f,allow_nan=False)
