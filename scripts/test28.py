"""Hardware-free D28 regression checks."""
import cv2
import numpy as np
from patch28 import peak, refine
from finish28 import bridge
from temporal28 import collect, zbuffer

cv2.setNumThreads(1)
rng=np.random.default_rng(28)
y,x=np.mgrid[-4:4:.2,-4:4:.2].astype('f')
levels=np.arange(-2,4,.2,dtype='f')
frames=[]
for i in range(6):
    left=np.zeros((1264,1536),'u1')
    left[570:690,690:840]=cv2.GaussianBlur(rng.integers(10,180,(120,150),dtype='u1'),(5,5),1)
    frames.append(dict(P=np.eye(3,4,dtype='f'),img=(left,np.roll(left,-396,1))))
s=collect(frames,96,x,y,np.full_like(x,321.25),levels)
h,_=peak(s.sum(0),levels,.7)
print('known 1.25 mm',np.nanmedian(h),np.nanpercentile(abs(h-1.25),90))
assert np.isfinite(h).mean()>.75 and np.nanpercentile(abs(h-1.25),90)<.12
assert np.isnan(peak(np.zeros_like(s[0]),levels,.7)[0]).all()
assert np.isnan(peak(np.ones_like(s[0])*10,levels,.7)[0]).all()
a=np.zeros((32,32),'f')
a[:,16:]=1.4
a[5,5]=np.nan
a[9:21,9:21]=np.nan
r=bridge(a,5)
assert r[5,5]==0 and np.isnan(r[15,15])
assert np.allclose(refine(r,np.isfinite(r),.2),r,equal_nan=True)
u=np.array([23.,23.,26.])
assert zbuffer(u,u,np.array([315.,310.,319.]))[23,23]==310
print('PASS blank, ambiguous, step preservation, gap limits and visibility')
