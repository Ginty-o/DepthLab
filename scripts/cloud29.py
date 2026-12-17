"""Offline stereo samples near a planar patch, independent of temporal fusion."""
from concurrent.futures import ThreadPoolExecutor
import cv2
import numpy as np
from sweep25 import load, sample


def basis(x,y,z,a,b):
    n=np.array([-a,-b,1.])
    n/=np.linalg.norm(n)
    u=np.array([1.,0,a])/np.hypot(1,a)
    t=np.eye(4)
    t[:3]=np.column_stack((u,np.cross(n,u),n,[x,y,z+a*x+b*y]))
    return t


frames=[basis(46,-24,191,-.064,.069),basis(35,-24,187,-.03,.079)]
display=basis(18,-32,314.4,-.01,.16)


def stereo(f,b,t, *, narrow=False):
    p=f['P']@t
    y,x=np.mgrid[-36:36:.25,-36:36:.25].astype('f')
    q=sample(dict(P=p,img=f['img']),b,x,y,x*0)
    v=np.log1p(q.astype('f'))
    stats=[(q>=248).mean(),(q>2).all(0).mean(),np.mean([cv2.Laplacian(a,5).std() for a in v]),
           np.mean([(a-cv2.blur(a,(7,7))).std() for a in v])]
    empty=(np.empty((0,3),'f'),stats)
    if p[2,2]<.55 or stats[1]<.45:
        return empty
    corners=np.array(list(np.ndindex(2,2,2)))*[80,80,13]-[40,40,9]
    u,v,z=(corners@p[:,:3].T+p[:,3]).T
    if z.min()<80:
        return empty
    x0,x1=np.clip([min(u*1320/z)+756,max(u*1320/z)+780],0,1536).astype(int)
    y0,y1=np.clip([min(v*1320/z)+620,max(v*1320/z)+644],0,1264).astype(int)
    lo=int(b*1320/max(z))-4
    size=int(np.ceil((b*1320/min(z)-lo+4)/16))*16
    start=max(lo,x0-size-8)
    if x1-start<=size+8 or y1-y0<10:
        return empty
    left,right=f['img'][:,y0:y1]
    l=left[:,start:x1]
    r=right[:,start-lo:x1-lo]
    s=cv2.StereoSGBM_create(0,size,5,P1=160,P2=800,uniquenessRatio=10,
                            disp12MaxDiff=1,speckleWindowSize=35,speckleRange=1)
    if narrow:
        # A narrower support window trades noise for edge response. Require
        # the corresponding unsaturated right pixel to agree in reverse.
        s=cv2.StereoSGBM_create(0,size,3,P1=54,P2=240,uniquenessRatio=12,
                                disp12MaxDiff=1,speckleWindowSize=16,speckleRange=1)
    d=s.compute(l,r).astype('f')/16
    j,i=np.where((d>0)&(l>3)&(l<248))
    if narrow:
        rev=s.compute(r[:,::-1],l[:,::-1])[:,::-1].astype('f')/16
        cols=np.rint(i-d[j,i]).astype(int)
        keep=(cols>=0)&(abs(rev[j,cols]-d[j,i])<=.75)&(r[j,cols]>3)&(r[j,cols]<248)
        j,i=j[keep],i[keep]
    depth=b*1320/(lo+d[j,i])
    a=np.c_[(i+start-768)/1320,(j+y0-632)/1320,np.ones(len(j))]
    xyz=(a*depth[:,None]-p[:,3])@p[:,:3]
    mask=(abs(xyz[:,:2])<39).all(1)&(xyz[:,2]>-7)&(xyz[:,2]<2)
    return xyz[mask].astype('f'),stats


def build(tag,t,out):
    b,d=load('local/'+tag+'29.rays')
    cv2.setNumThreads(1)
    with ThreadPoolExecutor(5) as pool:
        results=list(pool.map(lambda f:stereo(f,b,t),d))
    clouds,stats=zip(*results)
    print(tag,np.percentile(list(map(len,clouds)),[0,25,50,90]),np.median(stats,0),flush=True)
    with open(out,'xb') as file:
        np.savez(file,stats=stats,P=d['P']@t,**{str(i):c for i,c in enumerate(clouds)})


if __name__=='__main__':
    for tag,t in zip('ab',frames):
        build(tag,t,'local/'+tag+'29cloud.npz')
