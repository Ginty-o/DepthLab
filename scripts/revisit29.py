"""Endpoint appearance check at an approximate substrate plane. No correction."""
import sys
import numpy as np
import cv2
from sweep25 import sample,load


def compare(path,x0,y0,z0,a,c):
    b,d=load(path)
    y,x=np.mgrid[:360,:360].astype('f')*.2
    x+=x0
    y+=y0
    z=z0+a*x+c*y
    frames=np.stack([sample(f,b,x,y,z) for f in d])
    print('fraction >=248',np.mean(frames>=248,axis=(0,2,3)))
    print('both eyes >1 by window',np.mean((frames>1).all(1).reshape(6,-1),axis=1))
    def median(frames):
        q=np.median(np.log1p(frames.astype('f')),axis=(0,1))
        return np.clip((q-2)*70,0,255).astype('u1')
    start,end=median(frames[:8]),median(frames[-8:])
    pts=cv2.goodFeaturesToTrack(start,250,.01,9)
    target,ok,_=cv2.calcOpticalFlowPyrLK(start,end,pts,None)
    back,rev,_=cv2.calcOpticalFlowPyrLK(end,start,target,None)
    valid=(ok*rev).ravel().astype(bool)&(np.linalg.norm((back-pts)[:,0],axis=1)<.5)
    delta=(target-pts)[valid,0]*.2
    print('round trip checked',len(delta),'of',len(pts),'median vector',np.median(delta,axis=0),
          'norm p50/90',np.percentile(np.linalg.norm(delta,axis=1),[50,90]))


if __name__=='__main__':
    compare(sys.argv[1],*map(float,sys.argv[2:]))
