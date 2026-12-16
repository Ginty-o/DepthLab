"""Validate geometric correspondences with independent color boundary tracks.
Adjacent synchronized exposures in the saved Rust --rgbd archive only.
"""
import csv
from pathlib import Path
import sys
import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def views(folder):
    with (folder/'frames.csv').open() as source:
        for row in csv.DictReader(source):
            if abs(int(row['dt'])) > 25:
                raise ValueError("unsynchronized exposure")
            stem = folder/row['color']
            gray = np.fromfile(stem.with_suffix('.nv12'),'u1',count=1200*1920).reshape(1200,1920)
            cloud = np.fromfile(stem.with_suffix('.xyz'),'<f4').reshape(-1,6)
            cloud = cloud[(cloud[:,5]>.65)&(cloud[:,4]<600)]
            yield int(row['id']),int(row['tick']),gray,cloud


def poses(file):
    result = {}
    with file.open() as source:
        for row in csv.DictReader(source):
            if row['status']=='ok':
                p = [float(row[k]) for k in 'tx ty tz qx qy qz qw'.split()]
                result[int(row['id']),int(row['tick'])] = (Rotation.from_quat(p[3:]),np.array(p[:3]))
    return result


def audit(folder, raw, trial):
    previous = None
    checks = []
    for view in views(folder):
        prev,previous = previous,view
        if prev is None or len(view[3])<100 or len(prev[3])<100:
            continue
        if any(r[:2] not in raw or r[:2] not in trial for r in (prev,view)):
            continue
        # Attach actual stereo samples to color boundaries. Never backfill missing depth.
        edge = cv2.Canny(prev[2],50,140)
        x,y = np.rint(prev[3][:,:2]).astype(int).T
        ok = (x>10)&(x<1910)&(y>10)&(y<1190)
        src = prev[3][ok][edge[y[ok],x[ok]]>0]
        if len(src)<10:
            continue
        uv = src[:,:2].copy()
        dst,one,_ = cv2.calcOpticalFlowPyrLK(prev[2],view[2],uv,None)
        back,two,_ = cv2.calcOpticalFlowPyrLK(view[2],prev[2],dst,None)
        dist,idx = cKDTree(view[3][:,:2]).query(dst)
        gate = (one.ravel()==1)&(two.ravel()==1)&(np.linalg.norm(back-uv,axis=1)<.5)&(dist<1.5)
        residual = []
        for table in (raw,trial):
            a,b = table[prev[:2]]
            c,d = table[view[:2]]
            error = a.apply(src[:,2:5])+b-c.apply(view[3][idx,2:5])-d
            residual.append(np.linalg.norm(error,axis=1))
        checks.append(np.c_[gate,*residual])
    a = np.vstack(checks)
    print(len(checks),'pairs',len(a),'boundary proposals')
    valid = a[:,0]>0
    print(valid.sum(),'color round trips with stereo support')
    print('3D median/p90 original and trial mm',np.percentile(a[valid,1:],[50,90],axis=0))
    print('within 1 mm',np.mean(a[valid,1:]<1,axis=0))


if __name__=='__main__':
    folder,raw,trial = map(Path,sys.argv[1:])
    audit(folder,poses(raw),poses(trial))
