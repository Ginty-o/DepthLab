"""Edge-limited multiscale finishing of a tiled 0.05 mm relief. No CAD input."""
import argparse
from pathlib import Path
import runpy
import numpy as np
import cv2

tiles = runpy.run_path(str(Path(__file__).with_name('relief-tiles.py')))


def finish(grid, broad=False):
    # Blend a local mean only on well supported, low variance patches.
    # Limit the range by local extrema too, to protect small raised features.
    valid = np.isfinite(grid)
    a = np.where(valid, grid, 0.).astype(np.float64)
    z = a.copy()
    k = np.ones((5,5),np.uint8)
    high = cv2.dilate(np.where(valid,a,-1e6),k)
    low = cv2.erode(np.where(valid,a,1e6),k)
    # Long coherent edges can be lower than the point noise. Test both axes.
    protected = np.zeros_like(valid)
    for shape in ((1,13),(13,1)):
        if broad:
            break
        # Require a consistent step across at least 11 of 13 parallel profiles.
        axis = 1 if shape[0]==1 else 0
        for offset in (-4,4):
            other = np.roll(a,offset,axis)
            both = valid & np.roll(valid,offset,axis)
            if offset>0:
                both.swapaxes(axis,0)[:offset] = False
            else:
                both.swapaxes(axis,0)[offset:] = False
            edge = np.where(both & (np.abs(a-other)>.035),np.sign(a-other),0.)
            protected |= abs(cv2.blur(edge,shape)) > .80
    for n in (7, 17, 33, 65, 129):
        def box(x):
            return cv2.blur(x.astype(np.float64), (n,n), borderType=cv2.BORDER_CONSTANT)
        w = box(valid)
        mean = box(a)/np.maximum(w, 1e-8)
        std = np.sqrt(np.maximum(0.,box(a*a)/np.maximum(w, 1e-8)-mean**2))
        ok = (w > .89) & (std < .115) & (abs(a-mean) < .14)
        # Keep sharp local transitions and narrow ridges in their original positions.
        window = np.ones((n,n),np.uint8)
        span = cv2.dilate(np.where(valid,a,-1e6),window)-cv2.erode(np.where(valid,a,1e6),window)
        ok &= (high-low < .14) & ~protected & (span < .55)
        z[ok] = mean[ok]
    return np.where(valid,a+np.clip(z-a,-.10,.10),np.nan)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("plane",type=float,nargs=6)
    p.add_argument("--broad",action="store_true",help="Stronger smoothing for broad surfaces, can erase small ridges")
    args = p.parse_args()
    h,v,f = tiles["read"](args.source)
    basis = tiles["basis"](args.plane)
    pts = (v[:,:3]-args.plane[:3]) @ basis
    xy = (pts[:,:2]-pts[:,:2].min(0))/.05
    x,y = np.rint(xy).astype(int).T
    if np.max(abs(xy-np.rint(xy))) > .005 or max(x.max(),y.max()) > 4096:
        raise ValueError("expected small oriented .05 mm grid")
    g = np.full((y.max()+1,x.max()+1), np.nan)
    g[y,x] = pts[:,2]
    if np.isfinite(g).sum()!=len(v):
        raise ValueError("duplicate or invalid surface")
    delta = finish(g,args.broad)[y,x]-pts[:,2]
    # Bound the new step at every existing edge. Back out both ends if needed.
    for _ in range(12):
        z = pts[:,2]+delta
        bad = np.ptp(z[f],axis=1) > .18005
        if not bad.any():
            break
        delta[f[bad]]=0
    else:
        raise ValueError("edge limit failed")
    v[:,:3] += delta[:,None]*basis[:,2]
    print("motion mm p50/95/max", np.percentile(abs(delta),[50,95,100]))
    with args.output.open("x") as out:
        out.writelines(h)
        np.savetxt(out,v,fmt="%.10f %.10f %.10f %d %d %d")
        np.savetxt(out,f,fmt="3 %d %d %d")


if __name__=="__main__":
    main()
