"""Compare roughness on shared spatial cells. Requires same scale and pose origin."""
import runpy
import sys
from pathlib import Path
import numpy as np
read = runpy.run_path(str(Path(__file__).with_name('surface-check.py')))['read']


def cells(path):
    v,f = read(path)
    a,b,c = v[f].transpose(1,0,2)
    area = np.linalg.norm(np.cross(b-a,c-a),axis=1).sum()/2
    xyz = np.floor(v/6).astype(np.int64)
    if np.max(abs(xyz))>=32768:
        raise ValueError("out of range")
    key = xyz@np.array([1,65536,4294967296])
    keys,inv,n = np.unique(key,return_inverse=True,return_counts=True)
    local = v-np.column_stack([np.bincount(inv,x)/n for x in v.T])[inv]
    cov = np.stack([np.bincount(inv,x*y)/n for x in local.T for y in local.T],axis=1)
    valid = n>=20
    vals = np.linalg.eigvalsh(cov[valid].reshape(-1,3,3))
    print(path.name, "area mm2",round(area),"occupied",len(keys),"supported",valid.sum())
    return keys[valid],np.sqrt(vals[:,0].clip(0))


if __name__=="__main__":
    runs=[cells(Path(p)) for p in sys.argv[1:]]
    common=runs[0][0]
    for keys,_ in runs[1:]:
        common=np.intersect1d(keys,common)
    print(len(common),"common 6 mm cells with 20+ vertices, local plane RMS median/p95 (mm)")
    for keys,err in runs:
        print(np.percentile(err[np.searchsorted(keys,common)],[50,95]).round(4))
