"""Stratify per-view depth errors and pose motion. No CAD geometry needed."""
import csv
import sys
import numpy as np


def main():
    d=np.load(sys.argv[1])
    st=d['stats']
    with open(sys.argv[2]) as f:
        rows={int(r["id"]):r for r in csv.DictReader(f) if r["status"]=="ok"}
    q=np.array([[float(rows[int(i)][k]) for k in
                 ("qx","qy","qz","qw","rms","tick")] for i in st[:,0]])
    quat=q[:,:4]/np.linalg.norm(q[:,:4],axis=1,keepdims=True)
    angle=np.abs(np.sum(quat[1:]*quat[:-1],axis=1)).clip(0,1)
    speed=np.degrees(2*np.arccos(angle))*10000/np.diff(q[:,5])
    print("by bin, n and median absolute residual before/after (mm)")
    for name,v,bounds in [("z",st[:,1],[0,320,365,1e5]),
                          ("degrees/s",np.r_[np.nan,speed],[0,10,30,1e5]),
                          ("match RMS",q[:,4],np.quantile(q[:,4],[0,.33,.67,1])+[0,0,0,1e-8])]:
        for lo,hi in zip(bounds[:-1],bounds[1:]):
            sel=(v>=lo)&(v<hi)
            if sel.any():
                print(name,round(lo,3),round(hi,3),sel.sum(),np.median(st[sel,-2:],axis=0).round(5))
    for k in ['raw','aligned']:
        a=d[k]
        print(k,"supported",np.isfinite(a).sum(),"median change from prior",np.nanmedian(abs(a-d["prior"])))
    print("interleaved halves (mm)",np.nanpercentile(abs(d["even"]-d["odd"]),[50,95]))


if __name__=="__main__":
    main()
