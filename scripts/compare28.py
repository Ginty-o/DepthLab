"""Compare PCB regions of two different takes with rigid alignment only."""
from pathlib import Path
import runpy
import sys
import numpy as np
from scipy.spatial import cKDTree


def align(ref, fixed):
    v = ref['v']*[-1,-1,1]+[18,-32,308.5]
    tree = cKDTree(fixed)
    for i in range(45):
        dist, idx = tree.query(v, distance_upper_bound=max(.55,3-i*.08))
        ok = np.isfinite(dist)
        a,b = v[ok],fixed[idx[ok]]
        u,_,vt = np.linalg.svd((a-a.mean(0)).T@(b-b.mean(0)))
        rot = u@vt
        assert np.linalg.det(rot)>0
        v = (v-a.mean(0))@rot+b.mean(0)
    print('rigid fit',len(a),np.percentile(dist[ok],[50,90]))
    return v


def save(path,v,f):
    with path.open('x') as out:
        print('ply\nformat ascii 1.0\ncomment E137 mm\nelement vertex',len(v),file=out)
        print('property float x\nproperty float y\nproperty float z\nelement face',len(f),file=out)
        print('property list uchar int vertex_indices\nend_header',file=out)
        np.savetxt(out,v,fmt='%.5f')
        np.savetxt(out,f,fmt='3 %d %d %d')


if __name__=='__main__':
    ref=np.load(sys.argv[1])
    read=runpy.run_path(str(Path(__file__).with_name('hq-pcb.py')))['read']
    v=align(ref,read(Path(sys.argv[2])))
    save(Path(sys.argv[3]),v,ref['f'])
