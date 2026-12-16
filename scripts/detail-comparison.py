"""E131 only. Compare approximate front views, no fitted scale or texture."""
from pathlib import Path
import sys
import cv2
import numpy as np
from scipy.spatial import cKDTree


def reference(path):
    n, flag = np.fromfile(path, '<u4', count=2)
    if (n, flag) != (407863, 1):
        raise ValueError('expected E131 reference cache')
    p, normals, color = np.fromfile(path, '<f4', offset=8).reshape(3, int(n), 3)
    if not np.allclose(np.linalg.norm(normals, axis=1), 1, atol=.001):
        raise ValueError('unexpected normal block')
    if not ((color >= 0) & (color <= 1)).all():
        raise ValueError('unexpected colors')
    def rotate(x, y):
        return np.array([[x,y],[-y,x]]) / np.hypot(x,y)
    q = p.astype(float)
    q[:, [0,2]] = q[:, [0,2]] @ rotate(.287,.958).T
    q -= [263,-28,0]
    q[:, :2] = q[:, :2] @ rotate(.916,.401).T
    return q[:, [1,2,0]] - [-2,51,5]


def mesh(path):
    with path.open() as f:
        lines = [next(f) for _ in range(10)]
        if lines[9].strip() != 'end_header':
            raise ValueError('expected DepthLab ASCII mesh')
        return np.loadtxt(f, max_rows=int(lines[3].split()[-1])) - [56,-23,312]


def panel(points, title, sx, sy):
    x,y,z = points.T
    mask = (abs(x)<30) & (abs(y)<30) & (abs(z-sx*x-sy*y)<8)
    p = points[mask]
    s = cKDTree(p).query(p, k=2)[0][:,1]
    # Projected support only. Each pixel requires a sample within the given radius.
    xy = np.mgrid[-240:240,-240:240][::-1].transpose(1,2,0)/8
    dist, idx = cKDTree(p[:,:2]).query(xy)
    print(title, len(p), 'NN median', np.median(s).round(3),
          'support at .35/.6/1 mm', [round(100*np.mean(dist<=r),2) for r in (.35,.6,1.)])
    valid = dist<=.85
    def blur(a):
        return cv2.GaussianBlur(a, (0,0), 2.4)
    # Same display kernel for every source. Never add vertices to the files.
    height = blur(p[idx,2]*valid)/np.maximum(blur(valid.astype(float)),1e-8)
    dy, dx = np.gradient(height, .125)
    shade = np.clip(.23+.74*(.67+dx*.64+dy*.36)/np.sqrt(1+dx*dx+dy*dy),.18,1)
    img = np.full((572,480,3), (29,22,16), dtype='u1')
    img[68:548][valid] = shade[valid,None]*[242,182,97]
    cv2.putText(img,title,(18,30),0,.74,(245,241,237),1,cv2.LINE_AA)
    cv2.putText(img,f'{len(p):,} samples    {100*valid.mean():.1f}% within 0.85 mm',(18,54),0,.5,(211,195,163),1,cv2.LINE_AA)
    if title.startswith('DepthLab'):
        img[68:548] = img[68:548][::-1,::-1].copy()
    return img


if __name__ == '__main__':
    hub, old, fine, mid, out = map(Path, sys.argv[1:])
    panels = [panel(reference(hub),'EXStar saved cloud',.023,-.159),
              panel(mesh(old),'DepthLab quality',-.04,.14),
              panel(mesh(fine),'DepthLab native 0.20 mm',-.04,.14),
              panel(mesh(mid),'DepthLab front consensus',-.04,.14)]
    if out.exists() or not cv2.imwrite(str(out),np.vstack([np.hstack(panels[:2]),np.hstack(panels[2:])])):
        raise ValueError('choose a new output path')
