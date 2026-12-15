"""Rasterize the PCB assembly from above at fixed pitch, with no backface assumptions."""
import sys
import numpy as np


def raster(tri, ids, shape):
    h,w = shape
    depth = np.full(shape, -np.inf)
    owner = np.full(shape, -1, int)
    u,v = tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]
    det = u[:,0]*v[:,1]-u[:,1]*v[:,0]
    low,high = np.ceil(tri[:,:,:2].min(1)).astype(int),np.floor(tri[:,:,:2].max(1)).astype(int)
    for i in np.flatnonzero((abs(det)>1e-9)&(low<=high).all(1)):
        x,y = np.maximum(low[i],0)
        a,b = np.minimum(high[i],[w-1,h-1])
        if a<x or b<y:
            continue
        dy,dx = np.ogrid[y:b+1,x:a+1]
        dx,dy = dx-tri[i,0,0],dy-tri[i,0,1]
        l = (dx*v[i,1]-dy*v[i,0])/det[i]
        m = (dy*u[i,0]-dx*u[i,1])/det[i]
        z = tri[i,0,2]+l*u[i,2]+m*v[i,2]
        r = np.s_[y:b+1,x:a+1]
        ok = (l>=-1e-7)&(m>=-1e-7)&(l+m<=1.0000001)&(z>depth[r])
        depth[r][ok] = z[ok]
        owner[r][ok] = ids[i]
    return depth,owner


if __name__ == '__main__':
    data = np.load(sys.argv[1])
    t = data['tri']
    # KiCad X points up, Y points left. Origin at center of mounting hole pattern.
    xyz = np.stack([600-20*(t[:,:,1]+110.45),700-20*(t[:,:,0]-131.675),t[:,:,2]-1.519],axis=2)
    z,ids = raster(xyz,data['ids'],(1401,1201))
    np.savez_compressed(sys.argv[2],z=z,ids=ids)
    print('visible solids',len(np.unique(ids[ids>=0])))
