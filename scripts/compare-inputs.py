"""Shared-site height evaluation of two intermediate reconstructions with an existing frozen alignment."""
import sys
import numpy as np
import cv2
from precision import load

def zones(cad):
    ids=cad["ids"]
    h=cad["z"]
    z=np.zeros_like(ids,dtype=np.int32)
    targets={}
    for k in [97,23,8,1,61]:
        top=h[ids==k].max()
        mask=cv2.erode(((ids==k)&(h>top-.08)).astype(np.uint8),np.ones((9,9),np.uint8))>0
        z[mask]=k
        targets[k]=top-h[ids==97].max()
    return z,targets


def lookup(xy,d,areas):
    local=(xy-d['center'])@d['r'].T
    i,j=np.rint(local*20+[600,700]).astype(int).T
    outside=(i<0)|(i>=1201)|(j<0)|(j>=1401)
    mask=areas[j.clip(0,1400),i.clip(0,1200)]
    mask[outside]=0
    return mask,local@d['beta'][:2]+d['beta'][2]


if __name__=='__main__':
    _,cad,datum,src,stack=sys.argv
    d=np.load(datum)
    areas,targets=zones(np.load(cad))
    s=np.load(stack)
    raw,aligned=s['raw'],s['aligned']
    y,x=np.where(np.isfinite(raw)&np.isfinite(aligned)&np.isfinite(s['prior']))
    mask,plane=lookup(np.column_stack([x-650,y-750])*.05,d,areas)
    for k,h in targets.items():
        use=mask==k
        print(k,use.sum(),"median/p95 abs height error raw and aligned",*[np.percentile(abs((g[y,x]-plane-h)[use]),[50,95]).round(4) for g in [raw,aligned]])
    values=[]
    for i,t,z,sig,v in load(src):
        if len(v)<1000:
            continue
        m,b=lookup(v[:,:2],d,areas)
        delta=v[:,2]-b
        if (m==97).sum()<400:
            continue
        med=np.median(delta[m==97])
        values.append([np.median(delta[m==k])-med if (m==k).sum()>=20 else np.nan for k in targets])
    print("individual frame medians relative to substrate, views per region",np.isfinite(values).sum(axis=0))
    print(np.nanpercentile(values,[10,50,90],axis=0).round(3))
