"""Residual image motion after reprojection. Includes parallax and lighting effects."""
import cv2
import numpy as np
from fit29 import grid,raster
from sweep25 import sample,load


def flow(a,b):
    pts=cv2.goodFeaturesToTrack(a,300,.01,10)
    target,ok,_=cv2.calcOpticalFlowPyrLK(a,b,pts,None)
    back,rev,_=cv2.calcOpticalFlowPyrLK(b,a,target,None)
    keep=(ok*rev).ravel().astype(bool)&(np.linalg.norm((back-pts)[:,0],axis=1)<.5)
    delta=np.linalg.norm((target-pts)[keep,0],axis=1)*.1
    return len(delta),np.percentile(delta,[50,90]).round(3) if len(delta) else None


def report(tag):
    data,clouds=grid(tag)
    b,d=load('local/'+tag+'29.rays')
    t=np.load('local/'+tag+'29fit.npz')['T']
    h=np.stack([raster(c) for c in clouds[:18]])
    m=np.isfinite(h).all(0)
    print(tag,'start common/std',m.mean(),np.percentile(np.std(h[:,m],0),[50,90]))
    print('quality p10/50/90',np.percentile(data['stats'],[10,50,90],axis=0))
    y,x=np.mgrid[-36:36:.1,-36:36:.1].astype('f')
    def view(ids,correct):
        def project(i):
            p=data['P'][i]
            if correct:
                p=p@np.linalg.inv(t[i])
            return sample(dict(P=p,img=d[i]['img']),b,x,y,x*0)
        v=np.median(np.stack([project(i) for i in ids]),axis=(0,1))
        return np.clip((np.log1p(v)-2)*75,0,255).astype('u1')
    # Same detector pixels across the opening hold. Motion and projected
    # pattern changes make this a repeatability proxy, not read noise.
    p=data['P'][0]
    u,v,w=[a*x+c*y+e for a,c,_,e in p]
    for eye in range(2):
        col=np.rint((u-eye*b)*1320/w+768).astype(int)
        row=np.rint(v*1320/w+632).astype(int)
        k=(col>=0)&(col<1536)&(row>=0)&(row<1264)
        idx=np.unique(row[k]*1536+col[k])
        values=np.stack([f['img'][eye].ravel()[idx] for f in d[:18]])
        keep=((values>2)&(values<248)).all(0)
        print('eye/pixels/intensity std',eye,keep.sum(),np.percentile(values[:,keep].std(0),[50,90]))
    for correct in [False,True]:
        print('corrected',correct,flow(view(range(8),correct),view(range(len(d)-8,len(d)),correct)))


if __name__=='__main__':
    for tag in 'ab':
        report(tag)
