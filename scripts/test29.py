"""Hardware-free registration, stereo, ambiguity, metrology and update regressions."""
import numpy as np
import cv2
from fit29 import apply,fit,pyramid,raster
from cloud29 import stereo
from fuse29 import modes,select
from frame29 import lines
from update29 import update

rng=np.random.default_rng(29)
y,x=np.mgrid[-40:40:.2,-40:40:.2]
z=np.zeros_like(x)
for dx,dy in rng.uniform(-28,28,(35,2)):
    z-=np.exp(-((x-dx)**2+(y-dy)**2)/4)
v=np.stack([x,y,z],-1).reshape(-1,3)
t=np.eye(4)
t[:3,:3]=cv2.Rodrigues(np.array([.005,-.007,.011]))[0]
t[:3,3]=[.63,-.52,.24]
moved=apply(t,v[::9])
est=fit(list(pyramid(raster(v))),moved)
err=np.linalg.norm(apply(est,moved)-v[::9],axis=1)
print('synthetic rigid p90',np.percentile(err,90))
assert np.percentile(err,90)<.04 and abs(np.linalg.det(est[:3,:3])-1)<1e-6
left=rng.integers(10,180,(1264,1536),dtype='u1')
p=np.eye(3,4)
p[2,3]=320
c,_=stereo(dict(P=p,img=np.stack([left,np.roll(left,-396,1)])),96,np.eye(4))
assert len(c)>50000 and np.median(abs(c[:,2]))<.01
blank=np.zeros((2,1264,1536),'u1')
assert len(stereo(dict(P=p,img=blank),96,np.eye(4))[0])==0
a=np.zeros((8,8),'f')
assert np.isnan(modes([a]*3+[a+1]*3)[0]).all()
assert np.allclose(modes([a]*4+[a+1]*3)[0],0)
assert np.isnan(modes([a]*2)[0]).all()
rows=np.zeros((8,16))
rows[:,[3,9,12]]=1
rows[4:,11]=2
assert list(select(rows))==[0]
img=np.zeros((860,860),'f')
img[70:790,72:788]=1
assert np.allclose(lines(img)[:,0],[71.6,72],atol=.03)
old=dict(x=a,y=a,z=a+314.4,measured=np.ones_like(a,bool))
new=dict(z=np.zeros((360,360),'f')-3,direct=np.ones((360,360),bool))
assert np.array_equal(update(old,new,new)['z'],old['z'])
print('PASS rigid, disparity, blank, competing modes, gating, frame, disagreement')
