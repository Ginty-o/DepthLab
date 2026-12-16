"""Reproject synchronized stereo directly into a shared board coordinate system."""
import sys
import numpy as np
import cv2
from pathlib import Path
from sweep25 import load
from fuse29 import select
from temporal28 import collect
from finish28 import blur,bridge
from patch28 import peak,refine
from cloud29 import display,frames
from phase25 import mesh


def inputs():
    views=[]
    for tag,t in zip('ab',frames):
        b,d=load('local/'+tag+'29.rays')
        f=np.load('local/'+tag+'29fit.npz')
        for i in select(f['rows']):
            p=(d[i]['P']@t@np.linalg.inv(f['align']@f['T'][i])).astype('f')
            views.append(dict(P=p,img=d[i]['img'],tag=tag,fold=i//12%3))
    return b,views


def sweep(path):
    b,d=inputs()
    y,x=np.mgrid[-36:36:.2,-36:36:.2].astype('f')
    levels=np.arange(-2,7.01,.15,dtype='f')
    scores=collect(d,b,x,y,x*0,levels,folds=[f['fold'] for f in d])
    with path.open('xb') as f:
        np.savez(f,scores=scores,levels=levels,x=x,y=y)


def finish(path,out):
    d=np.load(path)
    scores=d['scores']
    def height(s,threshold,strength):
        return peak(blur(s,1.35),d['levels'],strength,threshold)[0]
    a=height(scores[:2].sum(0),.2,.6)
    b=height(scores[2],.32,0)
    err=abs(a-b)
    print('test',np.isfinite(err).mean(),np.nanpercentile(err,[50,90]))
    h=height(scores.sum(0),.18,.65)
    valid=np.isfinite(h)
    for _ in range(3):
        h=refine(h,valid,.2)
    z=bridge(-h,6)
    print('direct, final',valid.mean(),np.isfinite(z).mean())
    v=np.stack([d['x'],d['y'],z],-1)@display[:3,:3].T+display[:3,3]
    mesh(dict(zip('xyz',v.transpose(2,0,1))),np.isfinite(z),out,label='D29 stereo sweep with bridges mm')
    with out.with_suffix('.npz').open('xb') as f:
        np.savez(f,z=z,direct=valid)


if __name__=='__main__':
    cv2.setNumThreads(1)
    path=Path(sys.argv[1])
    out=Path(sys.argv[2])
    if out.exists() or out.with_suffix(".npz").exists() or path.resolve()==out.with_suffix(".npz").resolve():
        raise ValueError("choose separate score and output names with a fresh output stem")
    if not path.exists():
        sweep(path)
    finish(path,out)
