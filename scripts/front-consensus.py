"""Experimental front-surface consensus from DLPOINT1. One vote per view per cell."""
from pathlib import Path
import runpy
import sys
import warnings
import numpy as np

load = runpy.run_path(str(Path(__file__).with_name("precision.py")))["load"]


def surface(views):
    # 0.25 mm sampling. Keep the strongest measured return per view.
    shape = (288, 256)
    layers = []
    for _, _, _, _, p in views:
        layer = np.full(shape, np.nan, np.float32)
        p = p[np.isfinite(p).all(axis=1) & (p[:,3] >= .25)]
        x, y = np.floor(p[:,:2]*4 + [128,144]).astype(int).T
        if ((x<0)|(x>=256)|(y<0)|(y>=288)).any():
            raise ValueError("unexpected sample extent")
        order = np.argsort(-p[:,3],kind="stable")
        _, i = np.unique((y*256+x)[order], return_index=True)
        keep = order[i]
        layer[y[keep], x[keep]] = p[keep,2]
        layers.append(layer)
    if not 4 <= len(layers) <= 600:
        raise ValueError("expected 4 to 600 views")
    a = np.stack(layers)
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", "All-NaN slice encountered")
        z = np.nanmedian(a,axis=0)
    good = np.abs(a-z)<.35
    count = good.sum(axis=0)
    valid = (count>=4) & (count*2>np.isfinite(a).sum(axis=0))
    z = np.where(good,a,0).sum(axis=0)/np.maximum(count,1)
    y,x = np.nonzero(valid)
    v = np.c_[(x+.5)/4-32,(y+.5)/4-36,z[valid]]
    ids = np.full(shape,-1,int)
    ids[valid] = np.arange(len(v))
    a,b,c,d = [i.ravel() for i in (ids[:-1,:-1],ids[:-1,1:],ids[1:,:-1],ids[1:,1:])]
    f = np.vstack([np.c_[a,b,c],np.c_[b,d,c],np.c_[a,b,d][c<0],np.c_[a,d,c][b<0]])
    f = f[f.min(axis=1)>=0]
    if len(f):
        f = f[np.ptp(v[f,2],axis=1)<.45]
    if not len(f):
        raise ValueError("no connected measurements")
    used, index = np.unique(f.ravel(),return_inverse=True)
    print(len(v),"supported cells",len(used),"connected",len(f),"triangles")
    return v[used], index.reshape(-1,3)


def export(src, out, plane):
    center = plane[:3]
    n = plane[3:]
    n = n/np.linalg.norm(n)
    u = np.cross([0,1,0] if abs(n[1])<.98 else [1,0,0],n)
    u /= np.linalg.norm(u)
    basis = np.array([u,np.cross(n,u),n])
    if not np.isfinite(basis).all() or not np.isfinite(center).all():
        raise ValueError("invalid plane")
    v,f = surface(load(src))
    with open(out,"x") as file:
        print("ply\nformat ascii 1.0\ncomment DepthLab front surface in mm\nelement vertex",len(v),file=file)
        print("property float x\nproperty float y\nproperty float z\nelement face",len(f),file=file)
        print("property list uchar int vertex_indices\nend_header",file=file)
        np.savetxt(file,center-v@basis,fmt="%.6f")
        np.savetxt(file,f[:,::-1],fmt="3 %d %d %d")


if __name__=="__main__":
    export(sys.argv[1],sys.argv[2],np.array(sys.argv[3:],float).reshape(6))
