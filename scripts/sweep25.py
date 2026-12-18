"""Rectified stereo plane sweep diagnostic for E133. No hardware operations."""
import sys
from pathlib import Path
import numpy as np
import cv2

def load(file, *, compact=False):
    with open(file, "rb") as source:
        magic = source.read(8)
        if magic == b"DLRAYS01":
            pixels = ("img", "u1", (2, 1264, 1536))
        elif compact and magic == b"DLPYRA01":
            pixels = ("left", "u1", (632, 768))
        else:
            raise ValueError("Expected rectified stereo images or an allowed luma archive")
        raw = source.read(4)
        if len(raw) != 4:
            raise ValueError("Missing stereo baseline")
        baseline = float(np.frombuffer(raw, "<f4")[0])
    layout = [("id", "<u4"), ("tick", "<u4"), ("P", "<f4", (3, 4)), pixels]
    return baseline, np.memmap(file, mode="r", offset=12, dtype=layout)

def sample(frame,b,x,y,z):
    p=frame['P']
    u,v,w=[a*x+c*y+d*z+e for a,c,d,e in p]
    return np.array([cv2.remap(img,((u-eye*b)*1320/w+768).astype('f'),
        (v*1320/w+632).astype('f'),cv2.INTER_LINEAR) for eye,img in enumerate(frame['img'])])

def probe(data,b):
    y,x=np.mgrid[-63:3:.2,-17:54:.2].astype('f')
    z=314.4-.01*x+.16*y
    images=np.stack([sample(f,b,x,y,z) for f in data])
    for name,cx,cy in [('shield',12,-24),('IC',39,-44),('block',23,-43),('board',8,-39)]:
        mask=(abs(x-cx)<2)&(abs(y-cy)<2)
        for i in range(2):
            a=images[:,i,mask].astype(float)
            ok=np.mean(a>0,axis=1)>.95
            a=a[ok]
            if len(a):
                print(name,i,len(a),'p10/50/90',np.percentile(a,[10,50,90]),'clip%',round(100*np.mean(a>=250),2),'median std',round(np.median(a.std(1)),2))
    # Edge spread proxy from strong monotone transitions on raw rectified rows.
    for eye in range(2):
        slopes=[]
        for f in data:
            a=f['img'][eye].astype('f')
            d=np.diff(a,axis=1)
            span=a[:,5:]-a[:,:-5]
            mid=d[:,2:-2]
            ok=(abs(span)>70)&(a[:,5:]>2)&(a[:,:-5]>2)&(abs(mid)>abs(d[:,1:-3]))&(abs(mid)>=abs(d[:,3:-1]))&(mid*span>0)&(abs(mid)<=abs(span))
            if ok.sum()>50: slopes.append(np.median(span[ok]/mid[ok]))
        print('eye',eye,'strong transition width proxy px',len(slopes),np.median(slopes) if slopes else 'insufficient')
    return images


def score(pair):
    # Prefer short support at high contrast. Dim points need a broader window.
    a,b=pair.astype('f')
    valid=((a>2)&(a<248)&(b>2)&(b<248)).astype('f')
    values=cv2.merge([valid,a*valid,b*valid,a*a*valid,b*b*valid,a*b*valid])
    def window(n):
        w,x,y,xx,yy,xy=cv2.split(cv2.blur(values,(n,n)))
        va,vb=np.maximum(xx*w-x*x,0),np.maximum(yy*w-y*y,0)
        corr=np.clip((xy*w-x*y)/np.sqrt((va+1.5)*(vb+1.5)),-1,1)
        weight=np.minimum(va,vb)
        return corr,(w>.80)*np.minimum(weight/36,1)
    small,ws=window(5)
    big,wb=window(9)
    use=ws>.7
    # A disagreement is evidence against using wide support at an edge.
    return np.where(use,small,big),np.where(use,ws,wb*np.where(abs(small-big)>.35,.25,.7))


def register(views):
    # Subpixel optical translation on a local crop. The projected pattern moves,
    # so use low-frequency log intensity, evaluate disjoint tiles, and abstain.
    def low(p):
        return cv2.GaussianBlur(np.log1p(p.astype('f')),(0,0),2.)
    ims=np.stack([low(p) for p in views])
    ref=np.median(ims,axis=0)
    y,x=np.indices(ref.shape)
    fit=((x//32+y//32)%2==0).astype('u1')
    shifts=[]
    for a in ims:
        try:
            _,warp=cv2.findTransformECC(ref,a,np.eye(2,3,dtype='f'),cv2.MOTION_TRANSLATION,
                (3,20,.001),fit,3)
        except cv2.error:
            shifts.append((0.,0.))
            continue
        valid=(fit==0)&(x>8)&(y>8)&(x<ref.shape[1]-8)&(y<ref.shape[0]-8)
        def agreement(i):
            return np.corrcoef(i[valid],ref[valid])[0,1]
        moved=cv2.warpAffine(a,warp,ref.shape[::-1],flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP)
        accept=np.linalg.norm(warp[:,2])<5 and agreement(moved)>max(.35,agreement(a)+.01)
        shifts.append(warp[:,2] if accept else (0.,0.))
    return np.array(shifts)


def solve(volume):
    s,w=volume
    c=s/np.maximum(w,1)
    c=np.where(w>=3,c,-1)
    k=c.argmax(0)
    y,x=np.indices(k.shape)
    mid=c[k,y,x]
    l=c[np.maximum(0,k-1),y,x]
    r=c[np.minimum(len(c)-1,k+1),y,x]
    peak=2*mid-l-r
    delta=.5*(r-l)/np.maximum(.0001,peak)
    height=(k+delta.clip(-.5,.5))*.2-1.4
    other=np.max(np.where(abs(np.arange(len(c))[:,None,None]-k)>3,c,-1),axis=0)
    good=(k>0)&(k<len(c)-1)&(l>0)&(r>0)&(mid>.55)&(mid-other>.05)&(peak>.002)
    return np.where(good,height,np.nan),w[k,y,x],mid-other


def sweep(data,b,step,align):
    y,x=np.mgrid[-62:-6:step,-10:47:step].astype('f')
    z=314.4-.01*x+.16*y
    shifts=register([sample(f,b,x,y,z)[0] for f in data]) if align else np.zeros((len(data),2))
    print('registrations',np.sum(np.linalg.norm(shifts,axis=1)>0))
    sums=np.zeros((2,2,39,*x.shape),'f')
    def plane(j):
        for i,(frame,(dx,dy)) in enumerate(zip(data,shifts)):
            pair=sample(frame,b,x+dx*step,y+dy*step,z+1.4-.2*j)
            c,w=score(pair)
            sums[i%2,0,j]+=c*w
            sums[i%2,1,j]+=w
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(plane,range(39)))
    a,both=[solve(vol)[0] for vol in sums]
    h,count,margin=solve(sums.sum(0))
    uncertainty=abs(a-both)/np.sqrt(2)
    valid=np.isfinite(uncertainty)&np.isfinite(h)
    if not valid.any():
        raise ValueError('no independent support')
    print('grid',step,'support',np.isfinite(h).mean(),'split coverage',valid.mean(),
        'split disagreement',np.nanpercentile(abs(a-both)[valid],[50,90]))
    for tag,cx,cy in [('shield',12,-24),('chip',39,-44),('tall',23,-43),('flat',8,-39)]:
        m=(abs(x-cx)<1.7)&(abs(y-cy)<1.7)&valid
        print(tag,m.sum(),np.percentile(h[m],[10,50,90]) if m.any() else 'no support')
    return dict(x=x,y=y,z=z-h,height=h,uncertainty=uncertainty,weight=count,margin=margin,shifts=shifts)


if __name__=='__main__':
    cv2.setNumThreads(1)
    b,data=load(sys.argv[1])
    out=Path(sys.argv[2])
    if out.exists():
        raise ValueError('need new output')
    if out.suffix=='.png':
        imgs=probe(data,b)
        im=np.vstack([np.hstack(imgs[i]) for i in (0,6,12)])
        if not cv2.imwrite(str(out),cv2.convertScaleAbs(im,alpha=1.8)):
            raise ValueError('cannot write')
    else:
        step=float(sys.argv[3])
        if not .1<=step<=.25 or out.suffix!='.npz':
            raise ValueError('need .npz and grid .1 to .25 mm')
        np.savez_compressed(out,**sweep(data,b,step,'--align' in sys.argv))
