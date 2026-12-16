"""Synthetic binocular plane with moving texture, plus weak-support controls."""
import numpy as np
import cv2
from sweep25 import score,solve,sample

rng=np.random.default_rng(25)
baseline=96.
z=320.
d=1320*baseline/z
assert d==396
y,x=np.mgrid[-4:4:.1,-4:4:.1].astype('f')
sums=np.zeros((2,39,*x.shape),'f')
for i in range(10):
    left=np.zeros((1264,1536),np.uint8)
    left[570:690,680:850]=cv2.GaussianBlur(rng.integers(18,210,(120,170),dtype='u1'),(5,5),1)
    right=np.roll(left,-int(d),1)
    frame=dict(P=np.eye(3,4),img=(left,right))
    for j in range(39):
        c,w=score(sample(frame,baseline,x,y,z+1.4-.2*j+1.25))
        sums[0,j]+=w*c
        sums[1,j]+=w
height,_,_=solve(sums)
print('synthetic relief median/p90 error',np.nanmedian(height),np.nanpercentile(abs(height-1.25),90))
assert np.isfinite(height).mean()>.85
assert np.nanpercentile(abs(height-1.25),90)<.1
for level in (0,78,255):
    assert not score(np.full((2,32,32),level))[1].any()
assert np.isnan(solve(np.zeros_like(sums))[0]).all()
assert np.isnan(solve(np.ones_like(sums)*10)[0]).all()
print('PASS flat, clipped and ambiguous patches')
