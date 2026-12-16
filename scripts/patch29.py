"""D29.1 per-take patch, origin and plane fitted to that take's coarse mesh."""
from pathlib import Path
import sys
import numpy as np
import cv2
from sweep25 import load
from temporal28 import collect
from finish28 import surface
from phase25 import mesh

if __name__ == '__main__':
    cv2.setNumThreads(1)
    b,frames=load(sys.argv[1])
    out=Path(sys.argv[2])
    x0,y0,z0,a,c=map(float,sys.argv[3:8])
    y,x=np.mgrid[:360,:360].astype('f')*.2
    x+=x0
    y+=y0
    base=z0+a*x+c*y
    levels=np.arange(-2,7.1,.2,dtype='f')
    scores=collect(frames,b,x,y,base,levels)
    d=dict(x=x,y=y,base=base,heights=levels,scores=scores)
    with out.with_suffix('.npz').open('xb') as f:
        np.savez(f,**d)
    result=surface(d,1.2,.2,.7,0)
    mesh(result,result['measured'],out,label='D29 temporal patch mm')
