"""Update a conservative patch with separated angle votes. Export derivatives separately."""
import sys
from pathlib import Path
import numpy as np
import cv2
from finish28 import bridge, blur
from patch28 import peak
from phase25 import mesh


def update(direct,aligned,voted,held):
    # Keep the unshifted result as an anchor. Update relief only when both
    # registered estimators agree. New surfaces need local angular support.
    z,a,v=[d['z'] for d in (direct,aligned,voted)]
    for key in ('x','y'):
        assert all(np.array_equal(direct[key],d[key]) for d in (aligned,voted))
    agree=abs(a-v)<.25
    close=agree&(abs(z-a)<.3)
    support=cv2.blur(agree.astype('f'),(5,5))
    patch=np.where(close,.4*z+.6*a,z)
    change=agree&(support>.52)&(aligned['confidence']>.32)&(voted['confidence']>.42)
    patch=np.where(change,.65*a+.35*v,patch)
    add=~np.isfinite(patch)&(voted['confidence']>.37)
    # Measure votes with spatially coherent depth before admitting a new point.
    count=np.zeros_like(z)
    pad=np.pad(v,1,constant_values=np.nan)
    for i,j in np.ndindex(3,3):
        count+=abs(pad[i:i+len(z),j:j+z.shape[1]]-v)<.25
    add&=count>=5
    patch=np.where(add,v,patch)
    measured=np.where(add,voted['measured'],np.where(change|close,
        aligned['measured']&voted['measured'],direct['measured']))
    patch=bridge(patch,6)
    check,_=peak(blur(held['scores'][2],1.2),held['heights'],0)
    err=abs(patch-(held['base']-check))
    print('replaced, added, interpolated, overlap, disagreement median/p90',
          change.sum(),add.sum(),(np.isfinite(patch)&~measured).sum(),np.isfinite(err).mean(),
          np.nanpercentile(err,[50,90]))
    return dict(x=direct['x'],y=direct['y'],z=patch,measured=measured,added=add,disagreement=err)


def display(z):
    # Cosmetic only. Limit rounding at discontinuities to the immediate vicinity.
    valid=np.isfinite(z)
    def blur2(a):
        return cv2.GaussianBlur(a,(5,5),.85)
    sm=blur2(np.nan_to_num(z))/np.maximum(.01,blur2(valid.astype('f')))
    return np.where(valid,sm,np.nan)


if __name__=='__main__':
    result=update(*(dict(np.load(p)) for p in sys.argv[1:5]))
    path=Path(sys.argv[5])
    with path.with_suffix('.npz').open('xb') as out:
        np.savez_compressed(out,**result)
    mesh(result,result['measured']&np.isfinite(result['z']),path,label='D28 unbridged local stereo mm')
    result['z']=display(result['z'])
    mesh(result,np.isfinite(result['z']),path.with_suffix('.display.ply'),
         max_step=1.8,label='D28 inferred transitions for display only mm')
