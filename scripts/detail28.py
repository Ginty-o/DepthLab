"""Compare local geometric relief and discontinuities in a rigidly aligned patch."""
from pathlib import Path
import sys
import cv2
import numpy as np


def grid(path):
    with path.open() as f:
        header=[next(f) for _ in range(10)]
        v=np.loadtxt(f,max_rows=int(header[3].split()[-1]))[:,:3]
    x,y,z=v.T
    h=314.4-.01*x+.16*y-z
    i,j=np.floor((54-x)*2).astype(int),np.floor((4-y)*2).astype(int)
    keep=(i>=0)&(j>=0)&(i<144)&(j<144)&(h>-2)&(h<7)
    key=i[keep]+144*j[keep]
    ids,first,num=np.unique(np.sort(key),return_index=True,return_counts=True)
    a=np.full(144*144,np.nan,'f')
    a[ids]=h[keep][np.lexsort((h[keep],key))[first+num//2]]
    return a.reshape(144,144)


def relief(g):
    ok=np.isfinite(g)
    def blur(a):
        return cv2.GaussianBlur(a,(0,0),3)
    avg=blur(np.nan_to_num(g))/np.maximum(.001,blur(ok.astype('f')))
    return np.clip(g-avg,-1,1)


def compare(reference,g,common):
    a,b=relief(reference),relief(g)
    m=common & np.isfinite(a+b)
    feature=m&(abs(a)>.25)
    print('common cells, height diff p50/90, local relief correlation, feature recall on common cells',
          m.sum(),np.percentile(abs(reference[m]-g[m]),[50,90]).round(3),
          round(np.corrcoef(a[m],b[m])[0,1],3),round(np.mean((b[feature]*np.sign(a[feature]))>.15),3))


if __name__=='__main__':
    ref=grid(Path(sys.argv[1]))
    grids=[grid(Path(name)) for name in sys.argv[2:]]
    common=np.isfinite([ref,*grids]).all(0)
    for name,g in zip(sys.argv[2:],grids):
        print(name)
        compare(ref,g,common)
