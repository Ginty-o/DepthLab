"""Fit PCB silhouette in the color image and intersect with an estimated stereo plane.
ROI and edge seeds are specific to E130. No dimensional prior."""
from pathlib import Path
import sys
import cv2
import numpy as np


def edges(img, threshold, initial, chroma=False):
    lines=[]
    for a,b in zip(initial,np.roll(initial,-1,axis=0)):
        n=(b-a)/np.linalg.norm(b-a)
        normal=np.array([-n[1],n[0]])
        centers=a+np.arange(.06,.94,.004)[:,None]*(b-a)
        d=np.linspace(-6,6,121)
        coords=centers[:,None]+d[None,:,None]*normal
        profile=cv2.remap(img,coords.astype('f'),None,cv2.INTER_LINEAR).astype(float)
        diff=profile[:,10:]-profile[:,:-10]
        strength=np.linalg.norm(diff,axis=2)
        # The printed backdrop touches the first edge. Compare chroma and
        # intensity fits to expose background sensitivity.
        if chroma and not lines:
            strength=np.maximum(0,diff[:,:,0]-diff[:,:,2])
        mag=strength.max(axis=1)
        w=np.maximum(0,strength-mag[:,None]*threshold)
        delta=w@d[5:-5]/(w.sum(axis=1)+1e-9)
        use=mag>30
        t=centers@n
        for _ in range(4):
            if use.sum()<60 or np.ptp(t[use])<150:
                raise ValueError('weak edge')
            line=np.polyfit(t[use],delta[use],1)
            use=(mag>30)&(abs(delta-np.polyval(line,t))<1.25)
        if use.sum()<60 or np.ptp(t[use])<150:
            raise ValueError('weak edge')
        lines.append([*(normal-line[0]*n),-a@normal-line[1]])
    c=np.cross(np.roll(lines,1,axis=0),lines)
    return c[:,:2]/c[:,2:]


def basis(uv):
    u,v=((uv-[1070,500])/250).T
    return np.array([u*0+1,u,v,u*u,u*v,v*v,u**3,v**3,u*u*v,u*v*v]).T


def measure(f,initial,threshold=.5,tol=.55,save=False,chroma=False):
    img=cv2.cvtColor(np.fromfile(f,'u1').reshape(-1,1920),cv2.COLOR_YUV2BGR_NV12)[240:930,810:1330].copy()
    corners=edges(img,threshold,initial+60,chroma)
    p=np.fromfile(f.with_suffix('.xyz'),'<f4').reshape(-1,6).astype(float)
    x,y,X,Y,Z,c=p.T
    # Recover the local calibrated ray mapping from texture projections.
    roi=(abs(x-1070)<300)&(abs(y-500)<400)&(Z>200)&(Z<650)
    if roi.sum()<100:
        raise ValueError('insufficient texture projections')
    b=basis(p[roi,:2])
    design=np.c_[b,b*Z[roi,None]]
    coeff=np.linalg.lstsq(design[::2],p[roi,2:4][::2],rcond=None)[0]
    reproj=np.percentile(np.linalg.norm((design@coeff-p[roi,2:4])[1::2],axis=1),95)
    polygon=np.zeros(img.shape[:2],np.uint8)
    cv2.fillConvexPoly(polygon,corners.round().astype('i'),1)
    inner=cv2.erode(polygon,np.ones((23,23),np.uint8))
    inside=inner[np.clip(y.astype(int)-240,0,len(img)-1),np.clip(x.astype(int)-810,0,519)]>0
    mask=inside&(Z>270)&(Z<390)&(c>.75)
    a=np.c_[X[mask],Y[mask],np.ones(mask.sum())]
    z=Z[mask]
    if len(a)<60:
        raise ValueError('insufficient stereo support')
    rng=np.random.default_rng(130)
    idx=rng.integers(len(a),size=(500,3))
    ok=abs(np.linalg.det(a[idx]))>250
    if not ok.any():
        raise ValueError('degenerate stereo support')
    cand=np.linalg.solve(a[idx[ok]],z[idx[ok],None])[...,0]
    best=cand[(abs(a@cand.T-z[:,None])<tol).sum(axis=0).argmax()]
    for _ in range(6):
        good=abs(a@best-z)<tol
        if good.sum()<60:
            raise ValueError('weak plane')
        best=np.linalg.lstsq(a[good],z[good],rcond=None)[0]
    uv=basis(corners+[810,240])
    origin=uv@coeff[:10]
    ray=uv@coeff[10:]
    depth=(origin@best[:2]+best[2])/(1-ray@best[:2])
    xyz=np.c_[origin+depth[:,None]*ray,depth]
    lengths=np.linalg.norm(np.roll(xyz,-1,axis=0)-xyz,axis=1)
    if save:
        support=(p[mask,:2][good]-[810,240]).round().astype(int)
        img[support[:,1],support[:,0]]=[50,225,80]
        cv2.polylines(img,[corners.round().astype('i')],True,(0,165,255),1,cv2.LINE_AA)
        cv2.imwrite(str(f.with_suffix('.edges.png')),img)
    print(f.stem,good.sum(),round(reproj,5),lengths.round(3),depth.round(1))
    return lengths.reshape(2,2).mean(axis=0)


if __name__=='__main__':
    initial=np.array(list(map(float,sys.argv[2:])) or [41,41,357,46,348,360,39,361]).reshape(4,2)
    files=sorted(Path(sys.argv[1]).glob('*.nv12'))
    if len(files)<3:
        raise ValueError('need three or more synchronized exposures')
    alt=np.array([measure(f,initial,chroma=True) for f in files])
    print('alternate top chroma boundary median',np.median(alt,axis=0))
    for s,t in [(.5,.55),(.3,.35),(.7,.8)]:
        dims=np.array([measure(f,initial,s,t,s==.5) for f in files])
        print('settings',s,t,'median',np.median(dims,axis=0),'range',np.ptp(dims,axis=0))
