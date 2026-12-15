"""Deterministic independent tests for local rigid correction and image datums."""
import runpy
from pathlib import Path
import cv2
import numpy as np
from precision import fit,correct,estimate

rng=np.random.default_rng(19)
x,y=rng.uniform(-22,22,(2,10000))
z=.005*x-.009*y+.56+rng.normal(0,.025,len(x))
z[::4]+=1.5
v=np.column_stack([x,y,z])
b=fit(x[::3],y[::3],z[::3])
q=correct(v,b)
keep=(np.arange(len(x))%3!=0)
assert np.percentile(abs(q[keep&(np.arange(len(x))%4!=0),2]),95)<.051
assert np.median(q[::4,2])>1.48
assert np.allclose(np.linalg.norm(v[1:]-v[:-1],axis=1),np.linalg.norm(q[1:]-q[:-1],axis=1))
assert fit(x,y,z+4) is None
assert np.isnan(estimate(np.zeros((3,80,80)))).all()
register=runpy.run_path(str(Path(__file__).with_name('photo-datum.py')))['register']
a=np.zeros((800,820,3),np.uint8)
assert register(a) is None
for i in [-1,1]:
    for j in [-1,1]:
        cv2.circle(a,(420+i*195,395+j*243),21,(220,220,220),-1)
c,r,e,_=register(a)
assert np.linalg.norm(c-[1,-.5])<.01 and e.max()<.06
print("rigid fit, step, limits, empty support and four photo landmarks passed")
