"""Leave one three-distance group out. Uses all 40 surveyed sites in each camera."""
from pathlib import Path
import sys
import cv2
import numpy as np


def camera(file):
    a = np.fromfile(file,"<f8")
    if len(a)!=23:
        raise ValueError("expected full-frame CCF")
    k = np.array([[a[0],0,a[2]],[0,a[1],a[3]],[0,0,1.]])
    return k,a[5:10],a[13:22].reshape(3,3),a[10:13]


def measure(pair,uv,truth):
    rays = []
    matrices = []
    for (k,d,r,t),img in zip(pair,uv):
        rays.append(cv2.undistortPoints(img.astype(float),k,d,criteria=(3,40,1e-10)).reshape(-1,2).T)
        matrices.append(np.c_[r,t])
    h = cv2.triangulatePoints(*matrices,*rays)
    p = (h[:3]/h[3]).T
    i,j = np.triu_indices(len(p),1)
    expected = np.linalg.norm(truth[i]-truth[j],axis=1)
    keep = np.isclose(expected,32)
    delta = np.linalg.norm(p[i]-p[j],axis=1)-expected
    _,_,vt = np.linalg.svd(p-p.mean(0),full_matrices=False)
    return delta[keep],(p-p.mean(0))@vt[-1],delta[expected>150]


def run(folder,rig):
    cams = [camera(Path(rig)/(k+"CCF_bin.txt")) for k in ("Left","Right","Tex")]
    frames = []
    for f in sorted(Path(folder).glob('pose-*.csv')):
        data = np.loadtxt(f,delimiter=',',skiprows=1).reshape(3,40,6)
        if not (np.isfinite(data).all() and (data[:,:,1]==np.arange(40)).all()
                and (data[:,:,0]==np.arange(3)[:,None]).all() and (data[:,:,2:4]==data[0,:,2:4]).all()):
            raise ValueError("require complete, ordered views")
        truth = np.c_[data[0,:,2:4]*32,np.zeros(40)].astype(np.float32)
        if frames and not np.array_equal(truth,model):
            raise ValueError("board changed")
        model = truth
        frames.append(data[:,:,4:].astype(np.float32))
    if len(frames)!=15:
        raise ValueError("expected five groups of three poses")
    for c in (1,2):
        stats = [[],[]]
        for first in range(0,15,3):
            train = frames[:first]+frames[first+3:]
            a,b = cams[0],cams[c]
            _,k,d,l,e,r,t,*_ = cv2.stereoCalibrate([model]*len(train),
                [v[0] for v in train],[v[c] for v in train],a[0].copy(),a[1].copy(),
                b[0].copy(),b[1].copy(),(1536,1263),flags=cv2.CALIB_FIX_INTRINSIC)
            candidate = [(k,d,np.eye(3),np.zeros(3)),(l,e,r,t.ravel())]
            for view in frames[first:first+3]:
                for group,pair in zip(stats,([a,b],candidate)):
                    group.append(measure(pair,view[[0,c]],model))
        for name,values in zip(("FAST","refit"),stats):
            print("pair 0",c,name,"32 mm pitch / plane / spans >150 mm absolute p50 p95")
            for x in zip(*values):
                print(np.percentile(abs(np.concatenate(x)),[50,95]).round(5))


if __name__=="__main__":
    run(*sys.argv[1:])
