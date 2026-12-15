"""D21 synthetic loop and local-surface regressions plus optional IMU bias transfer check."""
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R
from closure import fit, apply, g
from precision import refine_view


def synthetic():
    rng=np.random.default_rng(21)
    ids=list(range(8))
    pts=rng.uniform([-70,-60,225],[80,75,370],(150,3))
    poses=[R.from_rotvec(np.array([0.,.002*i,.001*i])).apply(pts)+[i,0.,0.] for i in ids]
    edges=[]
    for j in ids:
        for i in ids[:j]:
            other=poses[j].copy()
            other[::9]+=rng.normal(0,10,(len(other[::9]),3))
            edges.append((i,j,other,poses[i]))
    c=fit(ids,edges,[])
    e=np.concatenate([np.linalg.norm(apply(c[k],poses[k])-pts,axis=1) for k in ids])
    print("synthetic rigid loop error mm",np.percentile(e,[50,95,100]))
    assert np.percentile(e,95)<.10
    y,x=np.ogrid[-750:751,-650:651]
    a=(np.sin(x/40)+np.cos(y/55)).astype(float)
    x,y=rng.integers(-450,450,(2,8000))
    t=np.c_[x*.05,y*.05,a[y+750,x+650]]
    shifted=t+[.15,-.1,0.]
    result=refine_view(np.c_[shifted,np.ones(len(t))],a,shifted)
    assert np.median(np.linalg.norm(result-t,axis=1))<.05
    assert np.array_equal(refine_view(np.c_[shifted,np.ones(len(t))],a*np.nan,shifted),shifted)
    print("native tangent registration passed")


def transfer(root,ids):
    data=[]
    for k in ids:
        pairs=[(a['ti'],a['tj'],R.from_matrix(a['r']).as_rotvec())
               for a in json.loads((root/f'checkedlinks{k}.json').read_text())
               if 0<a['tj']-a['ti']<8000]
        err=g['audit']['gyro'](root/f'preview-{k}.dlfr',pairs,k)
        dt=np.array([(b-a)/10000 for a,b,_ in pairs])[:,None]
        data.append((err,dt))
    for k,(err,dt) in enumerate(data):
        bias=np.median(np.vstack([e/t for i,(e,t) in enumerate(data) if i!=k]),axis=0)
        score=lambda x:np.percentile(np.linalg.norm(x,axis=1),[50,95])
        print(ids[k],"trained offset deg/s",bias.round(4),"held-out degrees",score(err),score(err-dt*bias))


if __name__=="__main__":
    synthetic()
    if len(sys.argv)>3:
        transfer(Path(sys.argv[1]),sys.argv[2:])
