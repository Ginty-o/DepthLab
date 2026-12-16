"""Local height reconstruction with capped four-direction matching costs."""
import sys
from pathlib import Path
import numpy as np
import cv2
import phase25


def aggregate(cost, strength):
    if not strength:
        return cost
    out = cost.copy()
    for axis in (1, 2):
        for direction in (1, -1):
            rows = cost.swapaxes(0, axis)[::direction]
            target = out.swapaxes(0, axis)[::direction]
            prev = rows[0].T if axis == 2 else rows[0]
            for r, dest in zip(rows[1:], target[1:]):
                if axis == 2:
                    r, dest = r.T, dest.T
                delta = prev - prev.min(axis=0)
                m = np.minimum(delta, strength)
                m[1:] = np.minimum(m[1:], delta[:-1]+strength*.16)
                m[:-1] = np.minimum(m[:-1], delta[1:]+strength*.16)
                dest += m*.25
                prev = r + m
    return out


def peak(sums, heights, strength, threshold=.32):
    s, w = sums
    c = np.where(w >= 2, s/np.maximum(w,1), -1)
    v = -aggregate(-c, strength)
    k = v.argmax(0)
    y, x = np.indices(k.shape)
    j = k.clip(1,len(v)-2)
    a,b,d = (c[j+i,y,x] for i in (-1,0,1))
    sub = (.5*(d-a)/np.maximum(.001,2*b-a-d)).clip(-.5,.5)
    h = heights[j]+sub*(heights[1]-heights[0])
    ok = (j==k)&(b>threshold)&(w[j,y,x]>=3)&(a>0)&(d>0)
    return np.where(ok,h,np.nan), b


def refine(h, valid, scale):
    # An invalid sample never becomes a seed. Refuse to cross height steps.
    z = np.where(valid,h,0.)
    for _ in range(3):
        sums = np.zeros_like(h)
        count = np.zeros_like(h)
        n = max(1,round(.25/scale))
        pad = np.pad(z,n,constant_values=np.nan)
        good = np.pad(valid,n)
        for i,j in np.ndindex(2*n+1,2*n+1):
            sec = np.s_[i:i+len(z),j:j+z.shape[1]]
            diff = np.nan_to_num(pad[sec]-z)
            w = good[sec]*np.maximum(0,1-(diff/.30)**2)**2
            sums += w*diff
            count += w
        z += np.clip(sums/np.maximum(1,count),-.04,.04)
    return np.where(valid,z,np.nan)


def build(src, strength):
    x,y,base,levels,scores = [src[k] for k in ('x','y','base','heights','scores')]
    train = scores[:2].sum(0)
    h, c = peak(train,levels,strength)
    test,_ = peak(scores[2],levels,0)
    ok = np.isfinite(h)&(c>.43)
    z = refine(h,ok,x[0,1]-x[0,0])
    overlap = np.isfinite(test)&ok
    err = abs(test-z)
    print('train, held-out overlap, median/p90, >.5 mm',ok.mean(),overlap.mean(),
          np.nanpercentile(err,[50,90]), np.mean(err[overlap]>.5))
    return dict(x=x,y=y,z=base-z),ok,err


if __name__=='__main__':
    data = np.load(sys.argv[1])
    surf,ok,err = build(data,float(sys.argv[3]))
    if sys.argv[2]!='-':
        phase25.mesh(surf,ok,Path(sys.argv[2]),label='D28 local stereo mm')
