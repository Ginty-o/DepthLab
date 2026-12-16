"""Offline front-surface experiment. Coordinates in native mm, never changes poses."""
from pathlib import Path
import argparse
import runpy
import warnings
import numpy as np

HERE = Path(__file__).parent
read = runpy.run_path(str(HERE / "observation-history.py"))["observations"]
PITCH = .25
SIZE = 288


def layers(a, center, slope):
    ids = a["frame"]
    if np.any(ids[1:] < ids[:-1]):
        raise ValueError("expected ordered frame IDs")
    edges = np.r_[0, np.flatnonzero(ids[1:] != ids[:-1])+1, len(ids)]
    frames = ids[edges[:-1]]
    if not 12 <= len(frames) <= 250:
        raise ValueError("expected 12 to 250 view IDs")
    h = np.full((len(frames), SIZE*SIZE), np.nan, np.float32)
    for i, (lo,hi) in enumerate(zip(edges,edges[1:])):
        p = a[lo:hi]
        x, y, z = [p[k]-v for k,v in zip("xyz", center)]
        ok = (abs(x)<36) & (abs(y)<36) & (abs(z-x*slope[0]-y*slope[1])<8)
        cells = (np.floor(y[ok]/PITCH+SIZE/2).astype(int)*SIZE
                 + np.floor(x[ok]/PITCH+SIZE/2).astype(int))
        # One vote per camera pair. Prefer reliable local support.
        score = p["confidence"][ok]*(.65+.35*p["normal_valid"][ok])
        order = np.argsort(-score, kind="stable")
        keep = order[np.unique(cells[order], return_index=True)[1]]
        h[i,cells[keep]] = z[ok][keep]
    return h.reshape(-1,SIZE,SIZE)


def median(a):
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", "All-NaN slice encountered")
        return np.nanmedian(a, axis=0)


def align(h):
    # Anchor on a fixed early subset. Fit only a depth offset, with
    # spatially separate validation and an untouched third set of tiles.
    anchor = median(h[:12])
    anchor[np.isfinite(h[:12]).sum(0)<3] = np.nan
    y,x = np.indices(anchor.shape)
    tile = (x//12 + 2*(y//12)) % 3
    out = h.copy()
    applied = 0
    for view in out[12:]:
        residual = view-anchor
        fit, check = [residual[(tile==k) & np.isfinite(residual)] for k in (0,1)]
        if min(len(fit),len(check))<400:
            continue
        dz = np.median(fit)
        if abs(dz)>.6:
            continue
        before, after = [np.percentile(abs(check-d),[50,90]) for d in (0,dz)]
        if after[0]+.01 < before[0] and after[1]<=before[1]:
            view -= dz
            applied += 1
    for a in (h,out):
        err = abs(a[12:,tile==2]-anchor[tile==2])
        print("audit tiles p50/p90",np.nanpercentile(err,[50,90]))
    print("offsets accepted",applied)
    return out


def fuse(a):
    mid = median(a)
    delta = abs(a-mid)
    good = delta < .35
    count = good.sum(0)
    # Require a majority and repeatability across distinct frames.
    keep = (count>=4) & (count*2>np.isfinite(a).sum(0))
    weight = np.where(good, (1-(delta/.35)**2)**2, 0.)
    height = (np.where(good,a,0)*weight).sum(0)/np.maximum(weight.sum(0),1e-6)
    return np.where(keep,height,np.nan)


def triangulate(h):
    valid = np.isfinite(h)
    y,x = np.nonzero(valid)
    v = np.c_[(x+.5-SIZE/2)*PITCH,(y+.5-SIZE/2)*PITCH,h[valid]]
    ids = np.full(valid.shape,-1,int)
    ids[valid] = np.arange(len(v))
    a,b,c,d = [i.ravel() for i in (ids[:-1,:-1],ids[:-1,1:],ids[1:,:-1],ids[1:,1:])]
    f = np.vstack([np.c_[a,b,c],np.c_[b,d,c],np.c_[a,b,d][c<0],np.c_[a,d,c][b<0]])
    f = f[f.min(axis=1)>=0]
    f = f[np.ptp(v[f,2],axis=1)<.45]
    if not len(f):
        raise ValueError("insufficient connected measurements")
    used, index = np.unique(f.ravel(),return_inverse=True)
    return v[used], index.reshape(-1,3)[:,::-1]


def finish(h):
    # Exclude every fifth frame before fitting, including from the anchor.
    test = np.arange(len(h))%5==4
    train = h[~test]
    sparse, base, adjusted = fuse(train[::2]), fuse(train), fuse(align(train))
    truth = median(h[test])
    both = np.isfinite(sparse+base+adjusted+truth) & (np.isfinite(h[test]).sum(0)>=3)
    if not both.any():
        raise ValueError("no validation overlap")
    for surface in (sparse,base,adjusted):
        print("training cells",np.isfinite(surface).sum(),"common",both.sum(),
              "held-out p50/p90",np.percentile(abs(surface[both]-truth[both]),[50,90]))
    # Diagnostic offsets stay out of the export. Preserve native measurements.
    return triangulate(fuse(h))


def export(out, v, faces):
    with out.open("x") as f:
        print("ply\nformat ascii 1.0\ncomment DepthLab measured patch mm\nelement vertex",len(v),file=f)
        print("property float x\nproperty float y\nproperty float z\nelement face",len(faces),file=f)
        print("property list uchar int vertex_indices\nend_header",file=f)
        np.savetxt(f,v,fmt="%.6f")
        np.savetxt(f,faces,fmt="3 %d %d %d")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("archive",type=Path)
    cli.add_argument("output",type=Path)
    cli.add_argument("center",type=float,nargs=3)
    cli.add_argument("slope",type=float,nargs=2)
    args = cli.parse_args()
    if args.output.exists() or args.output.suffix != ".ply":
        cli.error("choose a fresh .ply path")
    v,f = finish(layers(read(args.archive),args.center,args.slope))
    print(len(v),"vertices",len(f),"faces")
    export(args.output,v+args.center,f)
