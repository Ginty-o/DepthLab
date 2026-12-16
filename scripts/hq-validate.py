"""Score Finish poses on independent RGB-D correspondences. No fitting."""
import csv
import sys
import numpy as np
from scipy.spatial.transform import Rotation


def evaluate(path, links):
    with open(path, newline='') as f:
        rows = {int(r['id']):r for r in csv.DictReader(f)}
    def world(i, tick, points):
        r = rows[i]
        if int(r['tick']) != tick or r['status'] != 'ok':
            raise ValueError('link outside accepted trajectory')
        q = [float(r['q'+axis]) for axis in 'xyzw']
        t = [float(r['t'+axis]) for axis in 'xyz']
        return Rotation.from_quat(q).apply(points)+t
    groups = {}
    with open(links, newline='') as f:
        for row in list(csv.reader(f))[1:]:
            i,j,t,u = map(int,row[:4])
            if u-t > 30000:
                groups.setdefault((i,j,t,u),set()).add(tuple(map(float,row[4:10])))
    scores = []
    for (i,j,t,u),pairs in sorted(groups.items()):
        p = np.asarray(sorted(pairs))
        err = world(j,u,p[:,:3])-world(i,t,p[:,3:])
        scores.append(np.median(np.linalg.norm(err,axis=1)))
    return np.asarray(scores)


if __name__ == "__main__":
    raw, trial, links = sys.argv[1:]
    a,b = [evaluate(p,links) for p in (raw,trial)]
    print(len(a),'revisits, improved',sum(b<a))
    print('median/p90/max raw and optimized',np.percentile(np.c_[a,b],[50,90,100],axis=0))
