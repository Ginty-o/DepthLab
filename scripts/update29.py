"""Conservative updates at D28 vertices, and separate illustrative transitions."""
from pathlib import Path
import numpy as np
import cv2
from cloud29 import display
from phase25 import mesh
from finish28 import bridge
from update28 import display as smooth


def axial(data,x,y):
    # Fixed-point inverse of inclined orthographic projection.
    z=314.4-.01*x+.16*y
    t=np.linalg.inv(display).astype('f')
    def query(z):
        u,v=(a*x+b*y+c*z+d for a,b,c,d in t[:2])
        return cv2.remap(np.where(data['direct'],data['z'],np.nan),
                         u*5+180,v*5+180,cv2.INTER_NEAREST,borderValue=float('nan'))
    for _ in range(4):
        z=(query(z)-t[2,0]*x-t[2,1]*y-t[2,3])/t[2,2]
    return np.where(abs(query(z)-(t[2,0]*x+t[2,1]*y+t[2,2]*z+t[2,3]))<.1,z,np.nan)


def update(old,new,pooled):
    x,y=old['x'],old['y']
    z=np.where(old['measured'],old['z'],np.nan)
    a,b=[axial(d,x,y) for d in (new,pooled)]
    agree=abs(a-b)<.2
    support=cv2.blur(agree.astype('f'),(5,5))
    trusted=agree&(support>.55)
    modify=trusted&(abs(z-a)<.25)
    add=trusted&~np.isfinite(z)
    out=np.where(modify,.5*z+.5*a,np.where(add,a,z))
    print('modify/add',modify.sum(),add.sum())
    return dict(x=x,y=y,z=out,modified=modify,added=add)


if __name__=='__main__':
    data=update(*(np.load('local/'+name+'.npz') for name in ('update28','sweep29','pool29_4')))
    path=Path('local/revise29.ply')
    with path.with_suffix('.npz').open('xb') as f:
        np.savez(f,**data)
    mesh(data,np.isfinite(data['z']),path,label='E139 measured support mm')
    data['z']=smooth(bridge(data['z'],6))
    mesh(data,np.isfinite(data['z']),path.with_suffix('.display.ply'),
         max_step=1.8,label='E139 inferred transitions for display only mm')
