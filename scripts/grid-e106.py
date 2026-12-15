import numpy as np
from pathlib import Path
import sys


def rays(name, uv, folder):
    p = np.fromfile(folder / (name+'CCF_bin.txt'), dtype='<f8')
    assert len(p)==23
    r = p[13:22].reshape(3,3)
    c = -r.T @ p[10:13]
    a,b = ((uv-p[2:4])/p[:2]).T
    k,h,u,v,j = p[5:10]
    x,y = a,b
    for _ in range(16):
        q = x*x+y*y
        s = 1+q*(k+q*(h+q*j))
        x,y = (a-2*u*x*y-v*(q+2*x*x))/s, (b-2*v*x*y-u*(q+2*y*y))/s
    d = np.column_stack([x,y,np.ones(len(x))]) @ r
    return c, d/np.linalg.norm(d,axis=1)[:,None], r


def triangulate(cams, use):
    xyz = []
    for i in range(len(cams[0][1])):
        A = np.zeros((3,3))
        b = np.zeros(3)
        for k in use:
            c,d,_ = cams[k]
            if np.isfinite(d[i]).all():
                H = np.eye(3)-np.outer(d[i],d[i])
                A += H
                b += H@c
        xyz.append(np.linalg.solve(A,b) if np.linalg.matrix_rank(A)==3 else [np.nan]*3)
    return (np.array(xyz)-cams[0][0]) @ cams[0][2].T


def measure(v, folder):
    # Approximate corner locations of this specific stationary 5 by 10 sheet.
    corners = [[[753,426],[954,420],[775,831],[952,825]],
               [[487,443],[682,431],[545,841],[722,842]],
               [[748,397],[976,384],[805,858],[1010,858]]]
    cams = []
    for k,name in enumerate(['Left','Right','Tex']):
        a,b,c,d = np.array(corners[k])
        p = v[(v[:,0]==k)&(v[:,3]>29)&(v[:,3]<49)]
        sel = []
        for t in np.linspace(0,1,10):
            y=t*(1+0.11*(1-t))
            for x in np.linspace(0,1,5):
                pred=(1-y)*(a*(1-x)+b*x)+y*(c*(1-x)+d*x)
                close = p[np.linalg.norm(p[:,1:3]-pred,axis=1)<13.]
                sel.append(close[np.argmax(close[:,4]),1:3] if len(close) else [np.nan]*2)
        print(name, np.isfinite(np.array(sel)[:,0]).sum())
        cams.append(rays(name,np.array(sel),folder))
    for use in [[0,1],[1,2],[0,1,2]]:
        pts = triangulate(cams,use).reshape(10,5,3)
        dist = lambda x: np.linalg.norm(x,axis=-1)
        print(use,'points',np.isfinite(pts[:,:,0]).sum(),'pitch x/y',
              np.nanmedian(dist(np.diff(pts,axis=1))),np.nanmedian(dist(np.diff(pts,axis=0))),
              '9 intervals',dist(pts[0]-pts[-1]),'depth',np.nanmedian(pts[:,:,2]))


def board(v, folder):
    assert v.shape == (120,6) and np.all(v[:,1]==np.tile(np.arange(40),3))
    cams = [rays(name,v[v[:,0]==k,4:],folder) for k,name in enumerate(['Left','Right','Tex'])]
    p = triangulate(cams,[0,1])
    xy = v[:40,2:4]
    h = np.linalg.norm(xy[:,None]-xy[None,:],axis=-1)
    d = np.linalg.norm(p[:,None]-p[None,:],axis=-1)
    for n in [1,4,6]:
        a=d[np.triu(np.isclose(h,n),1)]
        print(n,len(a),a.mean(),np.median(a),a.min(),a.max())
    q=p-p.mean(0)
    print('plane rms',np.linalg.svd(q,compute_uv=False)[-1]/np.sqrt(len(q)), 'depth',np.median(p[:,2]))
    print('scale',np.sum(h*d)/np.sum(h*h))


if __name__=='__main__':
    v = np.loadtxt(sys.argv[1],delimiter=',',skiprows=1)
    (board if v.shape[1]==6 else measure)(v,Path(sys.argv[2]))
