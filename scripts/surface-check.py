"""Compare a smoothed native DepthLab mesh to its original. Requires NumPy."""
import argparse
from pathlib import Path
import numpy as np


def read(path):
    with path.open() as f:
        header = [next(f) for _ in range(10)]
        n = int(header[3].split()[-1])
        points = np.loadtxt(f, max_rows=n)
        faces = np.loadtxt(f, dtype=int, usecols=(1, 2, 3))
    return points, faces


def compare(base, copy, pitch):
    p, faces = read(base)
    q, new = read(copy)
    if not np.array_equal(faces, new) or p.shape != q.shape:
        raise ValueError("mesh topology changed")
    motion = np.linalg.norm(p-q, axis=1)
    if not np.isfinite(motion).all() or motion.max() > .25*pitch + .0001:
        raise ValueError("vertex motion exceeds limit")
    edges = np.sort(faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1,2))
    key = edges[:,0]*np.int64(len(p))+edges[:,1]
    order = np.argsort(key)
    keys, first, count = np.unique(key[order], return_index=True, return_counts=True)
    rim = edges[order[first[count != 2]]].ravel()
    if np.any(motion[rim] > 1e-5):
        raise ValueError("boundary or non-manifold edge moved")
    adjacent = order[first[count == 2,None] + np.array([0,1])]//3
    print(base, len(faces), "faces, motion median/p95/max", np.percentile(motion,[50,95,100]).round(5))
    previous = None
    for vertices in (p,q):
        a,b,c = vertices[faces].transpose(1,0,2)
        normals = np.cross(b-a,c-a)
        if previous is not None and np.any((previous*normals).sum(axis=1)<-1e-9):
            raise ValueError("face flipped")
        previous = normals
        unit = normals/np.maximum(1e-12,np.linalg.norm(normals,axis=1))[:,None]
        cosine = (unit[adjacent[:,0]]*unit[adjacent[:,1]]).sum(axis=1)
        angles = np.degrees(np.arccos(np.clip(cosine,-1,1)))
        print('adjacent face angles median/p90/p95 degrees', np.percentile(angles,[50,90,95]).round(3))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base',type=Path)
    parser.add_argument('copy',type=Path)
    parser.add_argument('pitch',type=float)
    args = parser.parse_args()
    compare(args.base,args.copy,args.pitch)
