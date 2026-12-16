"""Cross-session stereo evidence in one local rigid frame."""
from pathlib import Path
import sys
import numpy as np
import cv2
from cloud29 import display
from finish28 import blur,bridge
from patch28 import peak,refine
from phase25 import mesh


def project(old,x,y,levels):
    # Convert signed normal offsets to the earlier axial depth samples.
    scores=old['scores'].sum(0)
    h=old['heights']
    result=np.zeros((2,len(levels),*x.shape),'f')
    for j,level in enumerate(levels):
        u,v,z=(a*x+b*y-c*level+d for a,b,c,d in display[:3].astype("f"))
        row=(v+68)*5
        col=(u+18)*5
        k=(314.4-.01*u+.16*v-z-h[0])/(h[1]-h[0])
        for m in range(max(0,int(k.min())),min(len(h),int(k.max())+2)):
            for eye in range(2):
                result[eye,j]+=cv2.remap(scores[eye,m],col,row,cv2.INTER_LINEAR)*np.maximum(0,1-abs(k-m))
    return result


def pool(path,weight):
    new=np.load('local/raw29.npz')
    x,y,h=[new[k] for k in ('x','y','levels')]
    old=project(np.load('local/t28.npz'),x,y,h)
    score=old+weight*new['scores'].sum(0)
    height,c=peak(blur(score,1.35),h,.74,.18)
    valid=np.isfinite(height)
    for _ in range(4):
        height=refine(height,valid,.2)
    z=bridge(-height,7)
    print('direct, total',valid.mean(),np.isfinite(z).mean())
    v=np.stack([x,y,z],-1)@display[:3,:3].T+display[:3,3]
    mesh(dict(zip('xyz',v.transpose(2,0,1))),np.isfinite(z),path,label='E139 pooled with local bridges mm')
    with path.with_suffix('.npz').open('xb') as file:
        np.savez(file,z=z,direct=valid,confidence=c)


if __name__=='__main__':
    pool(Path(sys.argv[1]),float(sys.argv[2]))
