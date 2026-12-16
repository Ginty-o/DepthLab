"""Orthographic, depth-tested mesh view. Only covered triangles are shown."""
from pathlib import Path
import sys

import cv2
import numpy as np


def render(file, label):
    with file.open() as f:
        for line in f:
            if line.startswith('element vertex '):
                n = int(line.split()[-1])
            if line.startswith('element face '):
                k = int(line.split()[-1])
            if line.strip() == 'end_header':
                break
        v = np.loadtxt(f,max_rows=n)
        faces = np.loadtxt(f,dtype=int,max_rows=k)[:,1:]
    p = v[:,:3].copy()
    p[:,:2] = ([18,-32]-p[:,:2])*10+360
    z = np.full((720,720),np.inf)
    # Interpolate area-weighted vertex normals for a shared light direction.
    a,b,c = v[faces,:3].transpose(1,0,2)
    area = np.cross(b-a,c-a)
    normal = np.zeros_like(p)
    for i in faces.T:
        np.add.at(normal,i,area)
    normal /= np.maximum(1e-10,np.linalg.norm(normal,axis=1,keepdims=True))
    normal *= np.where(normal[:,2:] > 0,-1,1)
    intensity = np.clip(.24 + .75*(normal @ [-.62,-.43,-.65]),.15,1)
    rgb = v[:,3:] if v.shape[1]==6 else intensity[:,None]*[95,182,242]
    output = np.full((720,720,3),[15,24,33],dtype=np.uint8)
    for start in range(0,k,5000):
        tri = faces[start:start+5000]
        a,b,c = p[tri].transpose(1,0,2)
        low = np.maximum(0,np.ceil(np.minimum(np.minimum(a,b),c)[:,:2])).astype(int)
        high = np.minimum(719,np.floor(np.maximum(np.maximum(a,b),c)[:,:2])).astype(int)
        u,w = b-a,c-a
        det = u[:,0]*w[:,1]-u[:,1]*w[:,0]
        count = np.maximum(0,high-low+1)
        size = count.prod(axis=1)*(abs(det)>1e-8)
        j = np.repeat(np.arange(len(a)),size)
        offset = np.arange(len(j))-np.repeat(np.cumsum(size)-size,size)
        x,y = (low[j]+np.c_[offset%count[j,0],offset//count[j,0]]).T
        dx,dy = x-a[j,0],y-a[j,1]
        s = (dx*w[j,1]-dy*w[j,0])/det[j]
        t = (dy*u[j,0]-dx*u[j,1])/det[j]
        d = a[j,2]+s*u[j,2]+t*w[j,2]
        valid = (d>=292)&(d<=325)&(s>=-1e-7)&(t>=-1e-7)&(s+t<=1.0000001)
        np.minimum.at(z,(y[valid],x[valid]),d[valid])
        ok = valid & (d==z[y,x])
        values = np.c_[1-s-t,s,t][ok]
        output[y[ok],x[ok]] = (values[:,:,None]*rgb[tri[j[ok]]]).sum(1).clip(0,255)
    image = np.pad(output[:,:,::-1],((60,0),(0,0),(0,0)))
    image[:60] = [33,24,15]
    cv2.putText(image,label,(22,38),0,.82,(244,242,234),1,cv2.LINE_AA)
    print(file,'triangle area in projection',round(100*np.isfinite(z).mean(),2))
    return image


if __name__ == '__main__':
    raw, optimized, photo, out = map(Path,sys.argv[1:5])
    labels = sys.argv[5:] or ['Standard finish','HQ   /   Geometry','HQ   /   Single color exposure']
    panels = [render(file,label) for file,label in zip([raw,optimized,photo],labels,strict=True)]
    if out.exists() or out.suffix != '.png' or not cv2.imwrite(str(out),np.hstack(panels)):
        raise ValueError('choose a fresh PNG')
