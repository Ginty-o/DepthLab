"""Refine patch geometry, retain measured support and mark inferred gaps."""
from pathlib import Path
import sys
import numpy as np
import cv2
import patch28
import phase25


def bridge(z,limit):
    # Only interpolate between opposed measured endpoints. Never chain fills.
    h,w=z.shape
    pad=np.pad(z,limit,constant_values=np.nan)
    total=np.zeros_like(z)
    n=np.zeros_like(z)
    for dx,dy in [(1,0),(0,1),(1,1),(1,-1)]:
        def offset(i):
            y,x=limit+dy*i,limit+dx*i
            return pad[y:y+h,x:x+w]
        missing=~np.isfinite(z)
        for span in range(2,limit+1):
            for k in range(1,span):
                a,b=offset(-k),offset(span-k)
                ok=missing&(abs(a-b)<.22)
                total[ok]+=((span-k)*a[ok]+k*b[ok])/span
                n[ok]+=1
                missing[ok]=False
    return np.where(n>=2,total/np.maximum(1,n),z)


def blur(scores,width):
    return np.stack([cv2.GaussianBlur(a,(0,0),width) for a in
                     scores.reshape(-1,*scores.shape[-2:])]).reshape(scores.shape)


def surface(data,width,threshold,strength,limit):
    x,y,base,levels,scores=[data[k] for k in ('x','y','base','heights','scores')]
    train=blur(scores[:2].sum(0),width)
    held=blur(scores[2],width)
    h,c=patch28.peak(train,levels,strength,threshold)
    check,_=patch28.peak(held,levels,0)
    valid=np.isfinite(h)
    # Penalize isolated points without flattening sharp transitions.
    valid &= cv2.blur(valid.astype('f'),(3,3))>.43
    z=patch28.refine(h,valid,x[0,1]-x[0,0])
    for _ in range(2):
        z=patch28.refine(z,valid,x[0,1]-x[0,0])
    z=bridge(z,limit)
    err=abs(z-check)
    print('direct, bridged, test overlap, disagreement median/p90',
          valid.mean(),np.isfinite(z).mean()-valid.mean(),np.isfinite(err).mean(),np.nanpercentile(err,[50,90]))
    return dict(x=x,y=y,z=base-z,measured=valid,confidence=c,disagreement=err)


if __name__=='__main__':
    out=Path(sys.argv[2])
    cfg=list(map(float,sys.argv[3:6]))
    result=surface(np.load(sys.argv[1]),*cfg,int(sys.argv[6]))
    with out.with_suffix('.npz').open('xb') as f:
        np.savez_compressed(f,**result)
    phase25.mesh(result,np.isfinite(result['z']),out,label='D28 local stereo with bounded bridges mm')
