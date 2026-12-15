"""Offline local registration and depth resampling. No CAD or color fitting."""
import argparse
import struct
import runpy
from pathlib import Path
import cv2
import numpy as np

tiles=runpy.run_path(str(Path(__file__).with_name('relief-tiles.py')))

def load(file):
    with open(file,'rb') as f:
        if f.read(8)!=b'DLPOINT1':
            raise ValueError('expected sample file')
        baseline=struct.unpack('<d',f.read(8))[0]
        while head:=f.read(20):
            i,t,n,z,s=struct.unpack('<IIIff',head)
            if n>1536*1264:
                raise ValueError('bad count')
            data=np.fromfile(f,dtype='<f4',count=n*4).reshape(n,4)
            yield i,t,z,s,data


def fit(x,y,residual):
    # Robust small-angle point-to-plane fit on the dominant sheet.
    A=np.column_stack((x,y,np.ones(len(x))))
    beta=np.array([0.,0.,np.median(residual)])
    for width in (1.,.65,.45,.4):
        w=np.maximum(0,1-((residual-A@beta)/width)**2)**2
        if (w>.2).sum()<180:
            return None
        beta=np.linalg.lstsq(A*w[:,None],residual*w,rcond=None)[0]
    if np.linalg.norm(beta[:2])>.05 or abs(beta[2])>1.8:
        return None
    return beta


def correct(p,b):
    R=cv2.Rodrigues(np.array([-b[1],b[0],0.]))[0]
    q=p[:,:3]@R.T
    q[:,2]-=b[2]
    return q


def prepare(v,plane):
    q=-(v[:,:3]-plane[:3])@tiles['basis'](plane)
    x,y=np.rint(q[:,:2]*20+[650,750]).astype(int).T
    a=np.full((1501,1301),np.nan,np.float32)
    a[y,x]=q[:,2]
    if np.isfinite(a).sum()!=len(v):
        raise ValueError('expected native shallow relief')
    return a,x,y


def refine_view(cloud,prior,q):
    # Local tangent registration on measured relief. Keep a checkerboard of independent test patches.
    h,w=prior.shape
    xyz=q.copy()
    total=np.zeros(3)
    for _ in range(4):
        u,v=np.rint(xyz[:,:2]*20+[650,750]).astype(int).T
        valid=(u>=4)&(u<w-4)&(v>=4)&(v<h-4)&(cloud[:,3]>.55)
        u=np.clip(u,4,w-5)
        v=np.clip(v,4,h-5)
        x,y,z=xyz.T
        obs=prior[v,u]
        gx=(prior[v,u+4]-prior[v,u-4])/.4
        gy=(prior[v+4,u]-prior[v-4,u])/.4
        err=z-obs
        ok=valid&(abs(err)<.55)&(gx**2+gy**2<2.)
        test=ok&((np.floor(cloud[:,0]/4)+np.floor(cloud[:,1]/4))%2!=0)
        train=ok&~test
        if train.sum()<500 or test.sum()<150:
            return q
        design=np.column_stack([gx,gy,(x*gy-y*gx)/25.])
        a=design[train]
        weight=cloud[train,3]**2/(1+(err[train]/.18)**2)
        delta=np.linalg.solve((a.T*weight)@a+np.eye(3)*10,(a.T*weight)@err[train])
        total+=delta
        if np.linalg.norm(total)>.6:
            return q
        xyz[:,:2]=q[:,:2]@cv2.Rodrigues(np.array([0.,0.,total[2]/25]))[0][:2,:2].T+total[:2]
    idx=np.flatnonzero(test)
    def residual(p):
        i,j=np.rint(p[idx,:2]*20+[650,750]).astype(int).T
        return abs(p[idx,2]-prior[np.clip(j,0,h-1),np.clip(i,0,w-1)])
    before,after=residual(q),residual(xyz)
    shared=np.isfinite(before)&np.isfinite(after)
    if shared.sum()<.95*len(idx):
        return q
    if np.all(np.percentile(after[shared],[50,90])<np.percentile(before[shared],[50,90])):
        return xyz
    return q


def integrate(file,prior,validated=False):
    stats=[]
    # 0.05 mm lattice. Keep separate interleaved folds for precision checks.
    H,W=prior.shape
    layers=np.zeros((3,3,H,W),np.float64)
    for i,t,depth,sigma,v in load(file):
        x,y,z,c=v.T
        u,w=np.rint(v[:,:2]*20+[650,750]).astype(int).T
        ref=prior[w,u]
        ok=(np.abs(ref)<.4)&(np.abs(z)<2)&(c>.45)
        train=ok&((np.floor(x/4)+np.floor(y/4))%2==0)
        test=ok&~train
        if train.sum()<500 or test.sum()<100:
            continue
        b=fit(x[train],y[train],z[train]-ref[train])
        if b is None:
            continue
        q=correct(v,b)
        if validated:
            if np.median(abs(q[test,2]-ref[test]))>np.median(abs(z[test]-ref[test]))+.01:
                continue
            q=refine_view(v,prior,q)
        stats.append([i,depth,sigma,*b,np.median(abs(z[test]-ref[test])),np.median(abs(q[test,2]-ref[test]))])
        for j,xyz in [(0,v[:,:3]),(1+i%2,q)]:
            xx,yy,zz=xyz.T
            u,w=np.rint(xyz[:,:2]*20+[650,750]).astype(int).T
            valid=(u>=0)&(u<W)&(w>=0)&(w<H)
            u,w,zz=u[valid],w[valid],zz[valid]
            # Use original crossing only to reject incompatible layers.
            dz=zz-prior[w,u]
            weight=np.nan_to_num(c[valid]**2/(1+(dz/.45)**4))
            if validated:
                weight*=np.clip((.09/max(.03,sigma))**2,.35,2.)
            for layer,val in zip(layers[j],(weight,weight*zz,weight*zz*zz)):
                np.add.at(layer,(w,u),val)
    return layers,np.array(stats)


def estimate(a):
    w,s,ss=[cv2.GaussianBlur(x,(11,11),1.6) for x in a]
    z=s/np.maximum(w,.0001)
    var=np.maximum(0,ss/np.maximum(w,.0001)-z*z)
    return np.where((w>.25)&(var<.15),z,np.nan)


def edge_consensus(even, odd, aligned, prior):
    # Require both observation sets to see the same jump and direction.
    # Preserve the native crossing at disagreement or missing support.
    edge = np.zeros_like(prior, dtype=bool)
    for axis in (0,1):
        for delta in (2,5):
            a,b = [v[delta:]-v[:-delta] for v in (even.swapaxes(0,axis),odd.swapaxes(0,axis))]
            agree = (a*b>0) & (np.minimum(abs(a),abs(b))>.08)
            dest = edge.swapaxes(0,axis)
            dest[:-delta] |= agree
            dest[delta:] |= agree
    good = np.isfinite(prior) & (abs(even-odd)<.10) & np.isfinite(aligned)
    return np.where(good,aligned,prior), edge & np.isfinite(prior)


def stabilize(z, edge):
    # Average only across low-scatter patches away from two-fold edge responses.
    valid=np.isfinite(z)
    x=np.where(valid,z,0.).astype(float)
    result=z.copy()
    guard=cv2.dilate(edge.astype('uint8'),np.ones((5,5),np.uint8))>0
    for width in (11,31,65,121):
        def blur(a):
            return cv2.blur(a.astype(float),(width,width),borderType=cv2.BORDER_CONSTANT)
        count=blur(valid)
        mean=blur(x)/np.maximum(count,1e-6)
        spread=blur(x*x)/np.maximum(count,1e-6)-mean*mean
        ok=valid & ~guard & (count>.85) & (spread<.12**2) & (abs(x-mean)<.16)
        result[ok]=x[ok]+.7*(mean[ok]-x[ok])
    return result


def main():
    p=argparse.ArgumentParser()
    p.add_argument('file')
    p.add_argument('original',type=Path)
    p.add_argument('dest')
    p.add_argument('plane',type=float,nargs=6)
    p.add_argument('--validated',action='store_true')
    p.add_argument('--edge-aware',action='store_true')
    p.add_argument('--planar',action='store_true')
    a=p.parse_args()
    if a.planar and not a.edge_aware:
        p.error('planar requires --edge-aware')
    if a.edge_aware and not a.validated:
        p.error('edge-aware requires --validated')
    header,v,f=tiles['read'](a.original)
    prior,x,y=prepare(v,a.plane)
    if Path(a.dest+'.npz').exists() or Path(a.dest+'.photo.ply').exists():
        raise FileExistsError('use a new output stem')
    layers,stats=integrate(a.file,prior,a.validated)
    if len(stats)<10:
        raise ValueError('insufficient registered views')
    raw,even,odd,aligned=[estimate(b) for b in (*layers,layers[1]+layers[2])]
    print('registered',len(stats),'depth sigma tilt XY dz before after')
    print(np.percentile(stats[:,1:],[5,50,95],axis=0).round(5))
    np.savez_compressed(a.dest+'.npz',raw=raw,even=even,odd=odd,aligned=aligned,prior=prior,stats=stats)
    # Restrict to the measured mesh. Keep original vertices on disagreement.
    reliable=np.isfinite(aligned)
    if a.validated:
        reliable &= abs(even-odd)<.10
        print("two-fold supported",reliable.sum())
    z=np.where(reliable,aligned,prior)
    finish=runpy.run_path(str(Path(__file__).with_name('relief-finish.py')))['finish']
    pred=finish(np.where(np.isfinite(prior),z,np.nan))
    if a.edge_aware:
        keep,edge=edge_consensus(even,odd,aligned,prior)
        pred[edge]=keep[edge]
        if a.planar:
            pred=stabilize(pred,edge)
        print('protected edge sites',edge.sum())
    dz=np.clip(pred[y,x]-prior[y,x],-.2,.2)
    # Split each edge's available clearance between its two incident vertices.
    limit=np.full(len(v),.2)
    base=prior[y,x].astype(float)
    for j in range(3):
        a1,b1=f[:,j],f[:,(j+1)%3]
        slack=np.maximum(0,.18-np.abs(base[a1]-base[b1]))/2
        np.minimum.at(limit,a1,slack)
        np.minimum.at(limit,b1,slack)
    dz=np.clip(dz,-limit,limit)
    if np.max(np.ptp((base+dz)[f],axis=1))>.18005:
        raise ValueError('original edge limit exceeded')
    print('updated',np.count_nonzero(dz),'of',len(v),'p95',np.percentile(abs(dz),95))
    v[:,:3]-=dz[:,None]*tiles['basis'](a.plane)[:,2]
    with open(a.dest+'.photo.ply','x') as out:
        out.writelines(header)
        np.savetxt(out,v,fmt='%.10f %.10f %.10f %d %d %d')
        np.savetxt(out,f,fmt='3 %d %d %d')


if __name__=='__main__':
    main()
