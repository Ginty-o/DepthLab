"""Phase-aware accumulation on the supported D25 surface. No inpainting."""
from pathlib import Path
import sys
import numpy as np
import cv2
import sweep25


def accumulate(data,surface):
    x,y,z=[surface[k] for k in ('x','y','z')]
    valid=np.isfinite(z)&(surface['uncertainty']<.2)
    sums=np.zeros_like(z)
    weights=np.zeros_like(z)
    bits=np.zeros(z.shape,np.uint16)
    pitch=x[0,1]-x[0,0]
    for frame,(dx,dy) in zip(data,surface['shifts']):
        p=frame['P']
        u,v,w=[a*(x+pitch*dx)+c*(y+pitch*dy)+d*z+e for a,c,d,e in p]
        a=np.where(valid,u*1320/w+768,-10.)
        b=np.where(valid,v*1320/w+632,-10.)
        i,j=np.rint(a).astype(int),np.rint(b).astype(int)
        inside=valid&(i>=0)&(i<1536)&(j>=0)&(j<1264)&(w>1)
        # Depth test only within the available patch.
        pix=frame['img'][0]
        near=np.full(pix.shape,np.inf)
        np.minimum.at(near,(j[inside],i[inside]),w[inside])
        i,j=i.clip(0,1535),j.clip(0,1263)
        intensity=pix[j,i].astype(float)
        visible=inside&(intensity>2)&(intensity<248)&(w<near[j,i]+.35)
        # Fractional shifts of the rectified left camera, not raw sensor phases.
        bins=((a-i+.5)*4).astype(int).clip(0,3)+4*((b-j+.5)*4).astype(int).clip(0,3)
        bits[visible]|=(1<<bins[visible]).astype('uint16')
        weight=visible*np.exp(-((a-i)**2+(b-j)**2)/.14)
        weights+=weight
        sums+=np.log1p(intensity)*weight
    diversity=np.unpackbits(bits.view(np.uint8).reshape(*bits.shape,2),axis=-1).sum(2)
    ok=(weights>3)&(diversity>=6)
    if not ok.any():
        raise ValueError('insufficient phase coverage')
    print('phase supported',ok.mean(),'median bins',np.median(diversity[ok]))
    return ok,np.where(ok,sums/np.maximum(weights,.001),0)


def mesh(surface,ok,path, *, max_step=.4, label="D25 split supported mm"):
    v=np.stack([surface[k] for k in ('x','y','z')],axis=2)[ok]
    ids=np.full(ok.shape,-1)
    ids[ok]=np.arange(len(v))
    a,b,c,d=[i.ravel() for i in (ids[:-1,:-1],ids[:-1,1:],ids[1:,:-1],ids[1:,1:])]
    f=np.vstack([np.c_[a,c,b],np.c_[b,c,d],np.c_[a,c,d][b<0],np.c_[a,d,b][c<0]])
    f=f[f.min(1)>=0]
    f=f[np.ptp(v[f,2],axis=1)<max_step]
    used,index=np.unique(f.ravel(),return_inverse=True)
    if not len(used):
        raise ValueError('no surface')
    with path.open('x') as file:
        print(f'ply\nformat ascii 1.0\ncomment {label}\nelement vertex',len(used),file=file)
        print('property float x\nproperty float y\nproperty float z\nelement face',len(f),file=file)
        print('property list uchar int vertex_indices\nend_header',file=file)
        np.savetxt(file,v[used],fmt='%.5f')
        np.savetxt(file,index.reshape(-1,3),fmt='3 %d %d %d')


if __name__=='__main__':
    rays,sweep,out=map(Path,sys.argv[1:])
    if out.exists() or out.with_suffix('.png').exists() or out.suffix!='.ply':
        raise ValueError('need a fresh PLY')
    _,data=sweep25.load(rays)
    surface=np.load(sweep)
    if len(data)!=len(surface['shifts']):
        raise ValueError('view count mismatch')
    ok,image=accumulate(data,surface)
    mesh(surface,ok,out)
    if not cv2.imwrite(str(out.with_suffix('.png')),np.clip(image[::-1,::-1]*66,0,255).astype('u1')):
        raise ValueError('PNG write failed')
